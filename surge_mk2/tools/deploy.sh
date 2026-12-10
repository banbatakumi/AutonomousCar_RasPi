#!/usr/bin/env bash
# ★ PC（Mac）側で実行する。作業ツリーを Pi(既定 `~/surge_mk2`、`SURGE_DEST` で変更) に反映する。
#
#   tools/deploy.sh                  # GUI をビルドして rsync（これが既定・いちばん安全）
#   tools/deploy.sh --no-gui         # Python だけ直したとき（npm を回さない）
#   tools/deploy.sh --test           # 反映後に Pi 上でユニットテストを回す
#   tools/deploy.sh --no-prune       # Mac に無い物を Pi から消さない（既定は消す。消える物は先に一覧を出す）
#   tools/deploy.sh --no-check       # 反映前の生成物の照合（tools/check.sh --fast）を飛ばす
#   tools/deploy.sh --force          # ARM 中でも再起動する・消す数の上限を無視する
#   tools/deploy.sh --services       # ★ systemd unit を入れ直す（--max-speed 等を変えたとき）
#   tools/deploy.sh --restart        # io 以外のノードを再起動する（E-Stop には影響しない。対象は下の表）
#   tools/deploy.sh --restart-io     # ★★ surge-io を再起動する（E-Stop がラッチする）。[control] が STM32 に入ったかも確かめる
#
# ## 何を再起動すべきかは「何を直したか」で決まる
#
# | 直したもの | 必要な操作 |
# |---|---|
# | `gui/` | **rsync だけ。** telemetry_node は毎リクエストでファイルを読む |
# | `raspi/` のうち io_node 以外（`raspi/nodes/*_node.py`・`raspi/auto/`・`raspi/nav/`・`raspi/core/`）・`slam2d/`・`ml_*/` の推論の前処理 | `--restart`（`RESTART_UNITS` の再起動。unit の無い機械では飛ばす。E-Stop は無関係） |
# | `raspi/setup/install_services.sh` の引数（`--max-speed` 等） | `--services` ＋ `--restart-io` |
# | `raspi/nodes/io_node.py` | `--restart-io` |
#
# **`--services` は unit ファイルを書き換えるだけで、走っている io_node は
# 古い引数のまま動き続ける。** 反映には `--restart-io` が要る。
#
# ## ★★ `--restart-io` は E-Stop をラッチさせる
#
# io_node は GPIO6 に 100Hz のハートビートを出している（安全第1層）。
# **止めた瞬間に STM32 が E-Stop をラッチし、車両のボタン2を物理的に押すまで戻らない。**
# 車体に手が届く状態でだけ使うこと。仕様どおりの動作であり、故障ではない。
set -u

cd "$(dirname "$0")/.." || exit 1
ROOT=$(pwd)

HOST=${SURGE_HOST:-surge-mk2}
KEY=${SURGE_KEY:-$HOME/.ssh/id_surge_mk2}
DEST=${SURGE_DEST:-'~/surge_mk2/'}

BUILD_GUI=1
RUN_TEST=0
DO_SERVICES=0
DO_RESTART_IO=0
DO_RESTART=0
#: `--restart-io` の後の制御パラメータの確かめの終了コード（0=ok 1=STM32 が受け付けない 2=決まらない）。最後にこれで終わる
PARAMS_RC=0
PRUNE=1
PRECHECK=1
FORCE=0
#: `--restart` で再起動する unit（io 以外。`raspi/setup/install_services.sh` の UNITS から io・mdns を除いたもの）
RESTART_UNITS="surge-telemetry surge-camera surge-planning surge-cam-track surge-cam-e2e surge-e2e-fusion surge-line-perception surge-stereo surge-stereo-e2e surge-arrow-signal"
#: 一度に消してよい物の数の上限（環境変数で変える）。超えたら消さずに止める
PRUNE_MAX=${SURGE_PRUNE_MAX:-30}

while [ $# -gt 0 ]; do
  case "$1" in
    --no-gui)     BUILD_GUI=0 ;;
    --test)       RUN_TEST=1 ;;
    --services)   DO_SERVICES=1 ;;
    --restart-io) DO_RESTART_IO=1 ;;
    --restart)    DO_RESTART=1 ;;
    --no-prune)   PRUNE=0 ;;
    --no-check)   PRECHECK=0 ;;
    --force)      FORCE=1 ;;
    -h|--help)    sed -n '2,30p' "$0"; exit 0 ;;
    *) echo "知らない引数: $1（--help）" >&2; exit 2 ;;
  esac
  shift
done

# 鍵を明示する（~/.ssh/config が古い鍵を指していても通るように。record.sh と同じ）
# 空の配列は `${A[@]+"${A[@]}"}` で展開する（macOS の bash 3.2 は `set -u` のもとで空の
# `"${A[@]}"` を未定義変数として止まる）
SSH_OPTS=()
[ -f "$KEY" ] && SSH_OPTS=(-i "$KEY" -o IdentitiesOnly=yes)
ssh_pi() { ssh ${SSH_OPTS[@]+"${SSH_OPTS[@]}"} "$HOST" "$@"; }
#: GUI の案内に出す宛先。名前が引けず IP で繋いだときは IP にする
GUI_HOST=surge-mk2.local

# ── 0. 生成物の照合 ──
# vehicle.toml・protocol.toml・msgs/types.py を直して生成を忘れると、Pi の Python と GUI の TS が食い違ったまま
# 配られる（`--no-gui` だと GUI の古い vehicle.ts を実行時に検出する手段も無い。2026-12-08 のレビュー C-6）
if [ "$PRECHECK" = 1 ]; then
  echo "# 生成物の照合（tools/check.sh --only gen）"
  ./tools/check.sh --only gen >/dev/null || { echo "!! 生成物が正と食い違っている（tools/check.sh --only gen で確認。飛ばすなら --no-check）" >&2; exit 1; }
fi

# ── 0. 疎通 ──
echo "# $HOST へ接続を確認"
if ! ssh_pi -o ConnectTimeout=8 -o BatchMode=yes true; then
  # Wi-Fi の Mac は surge-mk2.local が引けなくなることがある（mDNSResponder が固まる。
  # `tools/find_pi.py`）。既定の宛先のときだけ、IP を直接引いて繋ぎ直す。
  # ホスト鍵は名前で登録済みなので HostKeyAlias で同じ鍵を照合させる
  IP=""
  if [ "$HOST" = surge-mk2 ] && [ -x .venv/bin/python ]; then
    IP=$(.venv/bin/python -m tools.find_pi 2>/dev/null)
  fi
  if [ -n "$IP" ] && SSH_OPTS+=(-o "HostName=$IP" -o HostKeyAlias=surge-mk2.local) \
      && ssh_pi -o ConnectTimeout=8 -o BatchMode=yes true; then
    echo "# 名前が引けないので IP で繋いだ: $IP"
    GUI_HOST=$IP
  else
    echo "!! $HOST に繋がらない。" >&2
    echo "   直結の生死は IF を明示して見る: ping -b <en1x> 169.254.55.2" >&2
    echo "   mDNS が Wi-Fi 側しか返さないときは: ssh $HOST 'sudo systemctl restart avahi-daemon'" >&2
    exit 1
  fi
fi
# rsync の -e は空白で分けて読むので、鍵のパスに空白があっても壊れないよう各引数を単引用符で囲む
# （疎通の後で組む。IP に切り替えたときの -o HostName を rsync にも渡すため）
RSYNC_SSH="ssh"
for _o in ${SSH_OPTS[@]+"${SSH_OPTS[@]}"}; do RSYNC_SSH+=" '${_o}'"; done

# ── 1. GUI をビルド ──
if [ "$BUILD_GUI" = 1 ]; then
  echo "# GUI をビルド"
  ( cd gui && npm run build ) || exit 1
else
  echo "# GUI のビルドは省略（--no-gui）"
fi

# ── 2. rsync ──
# **`.venv` と `node_modules` は絶対に運ばない。** Pi の venv は
# `--system-site-packages` で作られていて中身が Mac と別物。上書きすると壊れる。
# `docs/setup_credentials.md` は機密なので運ばない（Pi 側には要らない）。
# **機械ごとの状態も運ばない**（パラメータ・プリセット・カメラ設定・選んだモデル・総走行距離・保存した地図）。
# 運ぶと Mac の値（シムで触った値）で Pi の値を上書きしてしまう。地図の受け渡しは GUI の DL/UL。
# 先頭の `/` は転送元の直下に固定する（無いと別の階層の同名ファイルまで外れる）
# **`--info=stats1` は使わない。** macOS の rsync は 2.6.9 系（openrsync）で
# `--info` を知らない。GNU rsync 前提のオプションを書かないこと
# 学習の途中経過（`runs/`・`checkpoints/`）は Mac だけのもの（合わせて約2GB）。Pi が読むモデルは
# 書き出した先の `models/` にある
# 除外は tools/deploy_exclude.txt にだけ書く（.gitignore との突き合わせは tools/tests/test_deploy_excludes.py）。
#
# ## Mac に無い物は Pi から消す（`--delete`。`--no-prune` で消さない）
#
# 以前は `.py` だけを消していたので、古いディレクトリ（ml/・ml_cam/・site/）・旧文書・誤って作られた
# ファイルが Pi に溜まっていた（2026-12-08 のレビュー C-4）。除外した物（記録・機械ごとの状態・地図・venv）は
# rsync が保護するので消えない。`models/` は Mac から運びつつ、Pi にだけあるモデルも残す（P フィルタ）。
# GUI をビルドしないときは Pi の `gui/dist` も保護する（Mac に無ければ丸ごと消えるため）。
# 先に dry-run で消える物を数え、`PRUNE_MAX` を超えたら別ブランチ・空の作業ツリーから反映した事故を疑って止める。
RSYNC_FILTERS=(--exclude-from="$ROOT/tools/deploy_exclude.txt" --filter='P /models/***')
[ -d gui/dist ] || RSYNC_FILTERS+=(--filter='P /gui/dist/***')
if [ "$PRUNE" = 1 ]; then
  DELS=$(rsync -an --delete --itemize-changes "${RSYNC_FILTERS[@]}" -e "$RSYNC_SSH" "$ROOT/" "$HOST:$DEST" \
    | sed -n 's/^\*deleting  *//p')
  if [ -n "$DELS" ]; then
    N_DEL=$(printf '%s\n' "$DELS" | wc -l | tr -d ' ')
    echo "# Mac に無い物を Pi から消す（${N_DEL} 個）"
    printf '%s\n' "$DELS" | head -40 | sed 's/^/     /'
    [ "$N_DEL" -gt 40 ] && echo "     …ほか $((N_DEL - 40)) 個"
    if [ "$N_DEL" -gt "$PRUNE_MAX" ] && [ "$FORCE" != 1 ]; then
      echo "!! 消す物が ${N_DEL} 個（上限 ${PRUNE_MAX}）。別のブランチ・古い作業ツリーから反映していないか確かめること。" >&2
      echo "   本当に不要なら --force か SURGE_PRUNE_MAX を上げて再実行。消さずに運ぶだけなら --no-prune" >&2
      exit 1
    fi
  fi
  RSYNC_FILTERS+=(--delete)
fi

echo "# rsync → $HOST:$DEST"
rsync -az --stats "${RSYNC_FILTERS[@]}" -e "$RSYNC_SSH" "$ROOT/" "$HOST:$DEST" || exit 1

# 配ったコードの版を Pi に残す（記録の provenance と GUI の status が読む。raspi/core/deploy_version.py）。
# 未コミットの変更があれば、その差分の短いハッシュを付ける（同じ差分なら同じ値）
COMMIT=$(git rev-parse --short=12 HEAD 2>/dev/null || echo unknown)
DIRTY=""
if [ -n "$(git status --porcelain --untracked-files=no 2>/dev/null)" ]; then
  DIRTY=$(git diff HEAD 2>/dev/null | shasum -a 256 | cut -c1-12)
  echo "  ※ 未コミットの変更を含めて配った（版 ${COMMIT}+${DIRTY}）"
fi
printf '{"commit": "%s", "dirty": "%s", "deployed_at": "%s"}\n' "$COMMIT" "$DIRTY" "$(date +%Y-%m-%dT%H:%M:%S%z)" \
  | ssh_pi "cat > ${DEST%/}/DEPLOYED_VERSION.json" || echo "!! 版のファイルを書けなかった" >&2

# 経路の計算・SLAM のレイの行進・ステレオの後処理の C 版（`raspi/nav/_native.c`・`slam2d/core/_native.c`・
# `raspi/core/stereo_native.c`）を組んでおく。組まないと各ノードの最初の import で組む（Pi で約1秒）。
# 組めなくても Python/numpy 版で走る（同じ結果で遅い）ので、止めずに知らせるだけ
if ssh_pi "cd $DEST && .venv/bin/python -c 'import sys; from raspi.nav import native; from slam2d.core import native as s; from raspi.core.stereo_native import load; sys.exit(native.lib is None or s.lib is None or load() is None)'"; then
  echo "# C 版（経路の計算・SLAM のレイ・ステレオの後処理）: OK"
else
  echo "!! C 版を組めなかった（Python 版で走る。経路の生成が数倍〜十数倍、走行中の plan()・ステレオの照合も遅い）" >&2
fi

# `gui/dist` だけは --delete する。ビルドごとにファイル名のハッシュが変わるので、
# そうしないと古い `index-*.js` が Pi に溜まり続ける
if [ "$BUILD_GUI" = 1 ] && [ -d gui/dist ]; then
  rsync -az --delete -e "$RSYNC_SSH" "$ROOT/gui/dist/" "$HOST:$DEST/gui/dist/" || exit 1
fi

# ── 3. テスト ──
if [ "$RUN_TEST" = 1 ]; then
  echo
  echo "# Pi 上でユニットテスト"
  # `| tail` の終了コードで失敗を隠さないよう、テストの終了コードを持ち帰る。
  # pytest があればそれで回す。`unittest discover` はクラスに入っていない `def test_*`（ステレオ系など
  # 約 50 件）を拾わないので、Pi では一度も走らないテストが出る（2026-12-08 のレビュー C-6）。
  # Pi の venv に pytest が無ければ unittest に落とし、その旨を出す（入れるには `.venv/bin/pip install pytest`）
  ssh_pi "cd $DEST && if .venv/bin/python -c 'import pytest' 2>/dev/null; then \
out=\$(.venv/bin/python -m pytest raspi/tests -q -p no:cacheprovider 2>&1); rc=\$?; else \
echo '  ※ Pi に pytest が無いので unittest で回す（関数形式のテストは走らない。.venv/bin/pip install pytest）'; \
out=\$(.venv/bin/python -m unittest discover -s raspi/tests -t . 2>&1); rc=\$?; fi; \
printf '%s\n' \"\$out\" | tail -5; exit \$rc" || { echo "!! Pi 上のテストが失敗した" >&2; exit 1; }
fi

# ── 4. systemd unit の入れ直し ──
if [ "$DO_SERVICES" = 1 ]; then
  echo
  echo "# systemd unit を入れ直す"
  ssh_pi "sudo bash $DEST/raspi/setup/install_services.sh" || exit 1
  echo
  echo "  ※ unit を書き換えただけ。**走っている io_node は古い引数のまま。**"
  echo "     反映するには --restart-io（E-Stop がラッチする）"
fi

# ── 5. 再起動 ──
# ARM 中（走っている）に再起動すると、telemetry のデッドマンで急停止し、slam2d の確定前の地図も消える。
# `--force` が無ければ止める（2026-12-08 のレビュー C-6）
if { [ "$DO_RESTART" = 1 ] || [ "$DO_RESTART_IO" = 1 ]; } && [ "$FORCE" != 1 ]; then
  ssh_pi "cd $DEST && .venv/bin/python -m raspi.tools.armed_check" >/dev/null
  if [ $? = 3 ]; then
    echo "!! 車が ARM 中なので再起動しない（反映だけした）。止めてから再実行するか --force" >&2
    exit 1
  fi
fi
if [ "$DO_RESTART" = 1 ]; then
  echo
  echo "# io 以外のノードを再起動（E-Stop には影響しない）: $RESTART_UNITS"
  # 推論・知覚のノード: auto/ctrl は telemetry_node が「現在の意思」を繰り返し流す設計（AutoCtrl の docstring
  # 参照）なので、再起動しても GUI 側の再選択なしに数秒で復帰する。途絶は stale_ms（500ms）超過で自然に
  # ブレーキへ倒れる（安全側）
  #
  # surge-planning: `raspi/auto/registry.py` の PLANNERS はプロセス起動時に固定されるので、`raspi/auto/` を
  # 直しても再起動しないと反映されない。io_node とは無関係な別プロセスなので E-Stop はラッチしない。
  # ★ raceline/slam2d_raceline（SLAM地図生成モード）の EXPLORE/BUILD 中に再起動すると、まだ確定（freeze）
  # していない地図はメモリ上にしか無いため失われる
  #
  # unit が無い機械（--services の前・一部のノードを入れていない）では飛ばして続ける。1つ欠けただけで
  # 残りの再起動と状態の表示を止めない
  # shellcheck disable=SC2016
  ssh_pi "for u in $RESTART_UNITS; do
    if systemctl cat \$u >/dev/null 2>&1; then sudo systemctl restart \$u || echo \"  !! \$u の再起動に失敗\";
    else echo \"  \$u の unit が無い（tools/deploy.sh --services で作る）\"; fi
  done" || exit 1
fi

if [ "$DO_RESTART_IO" = 1 ]; then
  echo
  echo "★★ surge-io を再起動する。**STM32 が E-Stop をラッチする。**"
  echo "   解除には車両のボタン2を物理的に押す必要がある。"
  ssh_pi 'sudo systemctl restart surge-io' || exit 1
  sleep 2
  ssh_pi 'systemctl show surge-io -p ExecStart --value | tr " " "\n" | grep -A1 -- "--max-speed" | tr "\n" " "; echo'
  # `[control]`（校正値）は io_node が接続のたびに STM32 へ送る。入ったかをここで確かめる
  # （GUI の「制御パラメータ: 適用済み ✓」と同じ値。校正 GUI の「実機へ反映」もこの終了コードを見る）
  echo
  echo "# 制御パラメータ（vehicle.toml の [control]）が STM32 に入ったか"
  ssh_pi "cd $DEST && .venv/bin/python -m raspi.tools.control_params_check"
  PARAMS_RC=$?
fi

# ── 6. 状態 ──
echo
echo "=== $HOST の状態 ==="
ssh_pi 'systemctl is-active surge-io surge-camera surge-telemetry | paste -d" " - - - | sed "s/^/  io camera telemetry = /"'
echo
echo "  GUI  : http://$GUI_HOST:8000/"
echo "         （Wi-Fi で名前が引けないときは launcher の「実機 GUI を開く」か tools/find_pi.py --open）"
echo "  ログ : ssh $HOST 'tail -F ${DEST%/}/logs/surge-io.out'"
exit $PARAMS_RC
