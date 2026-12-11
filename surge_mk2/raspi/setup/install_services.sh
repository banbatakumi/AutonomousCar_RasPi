#!/usr/bin/env bash
# Pi 起動時に Phase 0 のノード一式を自動で上げる systemd unit を入れる。
#
#   sudo ./raspi/setup/install_services.sh                       # ★ arm 有効（バンビの選択）
#   sudo ./raspi/setup/install_services.sh --safe                #    arm 封印（DISARM 固定）
#   sudo ./raspi/setup/install_services.sh --with-logger         #    MCAP も SD に録る
#   sudo ./raspi/setup/install_services.sh --remove
#
# ⚠ **フラグは1つしか同時に渡せない**（`$1` しか見ていない既知の穴。
#   `docs/development.md` §11）。`--safe --with-logger` のように併用したいときは
#   このスクリプトを一度読んでから手で `systemctl enable --now` すること。
#
# ## ★ 記録は GUI の「ログ」タブから操作する
#
# `.sfl`（UART生ログ）・`.mcap`（画像込み）とも、既定では**何も自動記録しない**。
# 走行中に GUI の「ログ」タブで開始/停止する:
#
# - `.sfl` は `io_node` が実時間ループの中で直接 Pi の SD に書く
#   （`log/ctrl` というバスのメッセージで開始/停止を伝えるだけ。ネットワーク越しには
#   流さない — Wi-Fi が切れても Pi 単体で記録が続くのがこの形式の価値なので）。
#   GUI の「ログ」タブから一覧・ダウンロード・削除できる
# - `.mcap` は `logger_node -o -` の標準出力を WebSocket でそのまま中継し、
#   **Pi の SD には一切書かない**。ブラウザが受け取ったバイト列を直接 PC へ
#   ダウンロードする（`tools/record.sh` が ssh パイプでやっていることを
#   GUI から起動できるようにしただけ）
#
# `surge-logger`（`--with-logger`）は「GUI を開けない・ヘッドレスで長時間
# 録りたい」ときの代替として残してある。既定では入れない
# （実測で `.mcap` は 10.3MB/分・1日 15GB と大きく、SD の書き換え寿命に効くため）。
#
#     tools/record.sh                 # Mac で実行。ssh 越しに MCAP を PC へ流す
#                                      # （GUI を開けないときの代替経路）
#
# ## `surge-cam-track`（`follow_object` 用）は既定で入れる
#
# **GUIでROIを選択する（`track/roi`の
# `select_seq`が増える）までNanoTrackの推論を一切回さない**
# （`raspi/nodes/cam_track_node.py`の`process_cycle()`——`IDLE`状態はフレームの
# 共有メモリ読み取りだけで、推論コストは`TRACKING`中だけ発生する）。
# 待機中のコストは前方カメラのフレームをもう1プロセスが読むぶんだけで、
# `planning_node`が「常時上げてよい」のと同じ理由。
#
# ## ★★ 既定で `--allow-arm` が入る
#
# **電源を入れた状態で GUI から ARM を押せばモータが回る。**
# 車輪を浮かせるか、周囲を確認してから電源を入れること。
#
# ただし電源投入だけでは動かない。`cmd` が届いていない間 io_node は DISARM を送るので、
# **誰かが GUI で明示的に ARM を押すまでモータは励磁されない。**
# （走行中に `cmd` が 150ms 途絶したときは、最大制動で止めてから DISARM に落とす）
#
# 封印したいときは `--safe` で入れ直すか、`sudo systemctl stop surge-io` して手で起動する。
# **`--safe` で入れ直しても、動いている surge-io は古い引数のまま**（unit を書き換えるだけで
# 再起動はしない。再起動すると E-Stop がラッチするため）。このスクリプトは最後にそれを警告する。
# 反映するには `sudo systemctl restart surge-io`（または `tools/deploy.sh --restart-io`）。
#
# ## GPIO6 ハートビートについて
#
# unit は**ハートビートを出す**（安全第1層）。この結果:
#
# - **`surge-io` を止める / Pi が落ちる = STM32 が E-Stop をラッチする。**
#   解除には車両のボタン2を押す必要がある
# - `Restart=on-failure` で io_node が再起動しても、**E-Stop は解除されない**。
#   ラッチは人間の操作でしか戻らない（それが仕様）
set -eu

cd "$(dirname "$0")/../.." || exit 1
ROOT=$(pwd)
USER_NAME=${SUDO_USER:-pi}
PY="$ROOT/.venv/bin/python -u"
# **surge-logger は既定でこの一覧に入れない**（SD 書き込みの無駄を避けるため。上記）。
# **surge-cam-track / surge-line-perception は入れる**
# （いずれも待機中は認識・推論を回さない設計のため。上記）
UNITS=(surge-io surge-camera surge-telemetry surge-planning surge-cam-track surge-cam-e2e surge-e2e-fusion surge-line-perception surge-stereo surge-stereo-e2e surge-arrow-signal surge-mdns)
WITH_LOGGER=0

# 走行の上限（速度・舵角）は **STM32 から受け取る `LIMITS`（車両の物理的な上限）だけ**で決まる。
# io_node は `LIMITS` を受け取るまで ARM を通さない（`io_node._arm_block_reason`）ので、io_node の
# `--max-speed`/`--max-steer` は走行には一度も効かない（ARM していない間の表示用の既定。「LIMITS を受け取るまでの
# フォールバック」ではない。レビュー VC-5・A-5）。値は Pi・GUI の仮の上限（`convert.FALLBACK_MAX_SPEED_M_S`）と
# 揃えてあり、`raspi/tests/test_generated_limits.py` が突き合わせる。
# 実車の上限を変えたいときは STM32 側の定数を直すこと。
# 据え切りを続けるとステア MD が過熱するので `temp[2]` を見ておくこと。
ARM="--allow-arm --max-speed 3.0 --max-steer 0.524"
MODE="arm 有効"
# --remove も root が要る（unit・drop-in の削除）ので、引数を見る前に確かめる
if [ "$(id -u)" -ne 0 ]; then
  echo "sudo で実行すること" >&2
  exit 1
fi

# 引数は全部見る（`--safe --with-logger` のように並べられる。以前は先頭の1つしか見ず、2つ目以降を黙って捨てていた）。
# 知らない引数は打ち間違いなので止める（`--saf` で黙って ARM 有効のまま入るのを避ける）
for opt in "$@"; do
case "$opt" in
  --safe)   ARM=""; MODE="arm 封印（DISARM 固定）" ;;
  --with-logger) WITH_LOGGER=1; UNITS+=(surge-logger) ;;
  --remove)
    systemctl disable --now "${UNITS[@]}" surge-logger surge-cam-perception surge-logclean.timer 2>/dev/null || true
    rm -f /etc/systemd/system/surge-*.service /etc/systemd/system/surge-logclean.timer
    # drop-in（io・telemetry の優先度と周波数、知覚系・記録の nice）は unit ごとにある。全部消す
    rm -rf /etc/systemd/system/surge-*.service.d
    rm -f /etc/udev/rules.d/99-surge-fan.rules
    rm -f /etc/sudoers.d/surge-shutdown
    # logind（RemoveIPC）・NetworkManager（Wi-Fi の省電力）の設定も戻す
    rm -f /etc/systemd/logind.conf.d/10-surge-removeipc.conf
    rm -f /etc/NetworkManager/conf.d/10-surge-wifi-powersave.conf
    systemctl daemon-reload
    systemctl restart systemd-logind 2>/dev/null || true
    systemctl reload NetworkManager 2>/dev/null || true
    udevadm control --reload-rules 2>/dev/null || true
    # 節電のために切ったものを元に戻す（下の「節電」節を参照）
    systemctl enable --now bluetooth 2>/dev/null || true
    echo "削除した"
    exit 0 ;;
  *)
    echo "知らない引数: $opt（使えるのは --safe --with-logger --remove）" >&2
    exit 2 ;;
esac
done

write_unit() {          # write_unit <名前> <説明> <ExecStart の引数> [After...]
  local name=$1 desc=$2 args=$3 after=${4:-}
  cat > "/etc/systemd/system/$name.service" <<EOF
# raspi/setup/install_services.sh が生成。手で編集しても再実行で上書きされる
[Unit]
Description=SURGE Mk.2 — $desc
# network.target には依存しない（バスは ipc、GUI は 0.0.0.0 bind で、Wi-Fi/NM の起動を待つ理由がない。
# 待つと起動が約 1 秒遅れる）
After=$after

[Service]
Type=simple
User=$USER_NAME
WorkingDirectory=$ROOT
ExecStart=$PY -m $args
Restart=on-failure
RestartSec=3
# 記録は 1分あたり .sfl 約 2.5MB ＋ .mcap 約 10.3MB（実測。大半は画像）。放置すると増え続けるので
# surge-logclean.timer が毎時「7日より古いもの」と「合計 8GB 超過ぶん」を消している
StandardOutput=append:$ROOT/logs/$name.out
StandardError=append:$ROOT/logs/$name.out

[Install]
WantedBy=multi-user.target
EOF
}

mkdir -p "$ROOT/logs"
chown "$USER_NAME" "$ROOT/logs"

# ── ★★ RemoveIPC を止める（踏んだ罠） ──
#
# systemd-logind の既定 `RemoveIPC=yes` は、**そのユーザーの最後のセッションが
# 終わった時点で uid 所有の POSIX 共有メモリを全部消す。** User=pi で動く
# systemd サービスの分まで巻き添えになるので、**SSH を切った瞬間に
# `/dev/shm/surge_cam0` が unlink される。**
#
# 症状が分かりにくい: camera_node はマッピングを保持したまま動き続ける
# （`image/front` は 30Hz で流れる）が、**新しく attach するプロセスだけが失敗する。**
# つまり「GUI のカメラだけ映らない」「ロガーの画像だけ入らない」という形で出る。
mkdir -p /etc/systemd/logind.conf.d
cat > /etc/systemd/logind.conf.d/10-surge-removeipc.conf <<'EOF'
# raspi/setup/install_services.sh が生成。
# camera_node の /dev/shm/surge_cam* が SSH ログアウトで消えるのを防ぐ。
[Login]
RemoveIPC=no
EOF
systemctl restart systemd-logind || true

# ── ★ 節電（PMIC 実測にもとづく） ──
#
# `vcgencmd pmic_read_adc` で全レールを実測して切り分けた結果（3ノード稼働・
# GUI 未接続 = 走行相当で **合計 4.06W**）:
#
# | カメラ2台（モジュール+ISP+node） | 1.15W | 28% |
# | Wi-Fi/BT レール                 | 0.42W | 10% |
# | telemetry_node                  | 0.26W |  6% |
# | HDMI / ディスプレイスタック      | 0.17W |  4% |
# | io_node + OS + レール固定        | 2.07W | 51% |
#
# ## ★★ CPU クロックを下げても節電にはならない（実測で確認）
#
# 負荷をかけて「電力」と「処理速度」を同時に測ると、**1仕事あたりの
# エネルギーはクロックによらずほぼ一定**だった:
#
#   2400MHz: 6.64W / 16.6 ops/s = 0.400 J/op
#   2000MHz: 5.51W / 13.9 ops/s = 0.395 J/op
#   1500MHz: 4.15W / 10.5 ops/s = 0.394 J/op
#
# アイドルの固定消費（約2.5W）が大きいので、クロックを絞ると瞬時電力は
# 下がるが**その分だけ時間が伸びて総エネルギーは変わらない**（race to idle）。
# よって governor はいじらない。**ondemand のままが正解。**
# 下げる意味があるのはピーク電流・発熱・ファン回転を抑えたいときだけで、`scaling_max_freq` は
# その目的で telemetry_node が ARM/DISARM に合わせて書き換えている（DISARM 中 1.5GHz・ARM 中 2.0GHz。
# `raspi/io/cpufreq.py`、書き込み権限は下の surge-telemetry の drop-in）。このスクリプト自身は固定値を書かない
#
# ここで削るのは「仕事をしていないのに消えている分」だけにする。
#
# ## ★★ HDMI を落とす案は**採用できなかった**
#
# `vcgencmd display_power 0` を oneshot unit で叩く案を入れかけたが、
# **Pi 5 では動かない**:
#
#     $ sudo vcgencmd display_power 0
#     vc_gencmd_read_response returned -1
#     error=1 error_msg="Command not registered"     # 終了コード 255
#
# 原因は Pi 5 のファームウェアが **`variant start_cd`**（機能削減版。
# `dmesg | grep firmware` で確認できる）で、ディスプレイ系の gencmd を
# 持っていないため。Pi 5 は表示が Linux 側の KMS に移っており、VideoCore に
# 頼む昔のやり方が通らない。
#
# ⚠ **この失敗は最初の実測を汚染していた。** エラーを `2>/dev/null` で潰したまま
#    測ったので「HDMI を切ると 0.17W 減る」と読めてしまったが、実際にはコマンドは
#    何もしていない。あの差はノイズだった。**効果を測るときは終了コードを見ること。**
#
# HDMI レールは実測 0.061W で、モニタ未接続でも出ている（コネクタの HPD 用）。
# ソフトからは落とせないので**諦める**。`cmdline.txt` の `video=HDMI-A-1:d` は
# 未検証（再起動が要るうえ、効くのは KMS の処理分だけで 0.06W ではない）。

# Bluetooth は**一度も使う予定がない**ので落とす。
# ただし実測の差は測定ノイズ以下（<0.05W）だった。**節電目的では効かない。**
# 動かす理由のないデーモンを消しておく、以上の意味はないと理解しておくこと。
# ⚠ `config.txt` の `dtoverlay=disable-bt` は**使わない**。あれは BT を UART から
#    切り離す副作用で `/dev/serial0` の割り当てを動かすので、STM32 との UART が壊れる
systemctl disable --now bluetooth 2>/dev/null || true

# ── 起動短縮 ──
# cloud-init は rpi-imager の初回設定（ユーザ・Wi-Fi・ホスト名）専用で、起動経路上に約 0.9 秒ある。
# 初回設定は済んでいるので止める（実測: サービス起動 5.05s→2.86s、network.target 非依存化と合わせて）。
# 戻すには `sudo rm /etc/cloud/cloud-init.disabled` して再起動
touch /etc/cloud/cloud-init.disabled

# Wi-Fi の省電力を**切る**。Raspberry Pi OS の既定は有効で、無線が眠っている間の
# 受信はルーターが溜めて次のビーコン（約100ms周期）で渡すので、GUI の指令の到着が揺れる
# （手動操縦のデッドマン 150ms の余裕を削る）。得は小さい——`docs/archive/power_audit_2026-10.md` の実測を参照。
# NetworkManager の全接続の既定にする（`2` = 無効。接続ごとの設定が無ければこれが効く）
mkdir -p /etc/NetworkManager/conf.d
cat > /etc/NetworkManager/conf.d/10-surge-wifi-powersave.conf <<'EOF'
# raspi/setup/install_services.sh が生成。
[connection]
wifi.powersave = 2
EOF

# **`--log` は付けない。** `.sfl` の記録は GUI の「ログ」タブ（`log/ctrl`）で
# セッション中に開始/停止する運用にしたため、既定では記録なしで起動する
# `--require-gpio` は付けない: GPIO6 を開けなくても io_node は起動し続けて監視・表示を続け、その代わり
# `--allow-arm` でも ARM を封印して理由を GUI に出す（`io_node._open_gpio` の `heartbeat_error`。B-2）。
# 起動を止めると GUI から原因が見えず、E-Stop・電池などの監視も止まる
IO_ARGS="raspi.nodes.io_node --quiet $ARM"
write_unit surge-io        "UART/GPIO ノード" "$IO_ARGS"
# io_node は GPIO6 のハートビート（5ms ごとのトグル）を自分で出している。カメラの推論・SLAM と
# CPU を取り合って 50ms 途切れると STM32 が E-Stop をラッチするので、取り合いになったときに
# 先に走らせる。プロセス全体は nice だけ（実時間クラスにはしない——io_node が空回りしても他を止めない）。
# **ハートビートのスレッドだけ**は自分で SCHED_FIFO（優先度 50、`raspi/io/gpio.py` の HB_RT_PRIORITY）に
# する。nice -10 でも走行中は起床が 140ms 遅れ、止まっている車が E-Stop に入った（2026-12-11）。
# そのための権限が LimitRTPRIO（CAP_SYS_NICE より狭い。優先度 50 以下の実時間クラスだけを許す）。
# write_unit が上書きしない drop-in に置く
mkdir -p /etc/systemd/system/surge-io.service.d
cat > /etc/systemd/system/surge-io.service.d/10-priority.conf <<'EOF'
[Service]
Nice=-10
LimitRTPRIO=50
EOF
write_unit surge-camera    "カメラ"           "raspi.nodes.camera_node --quiet"
# **`--host 0.0.0.0` を明示する。** telemetry_node の既定は loopback にしてある
# （制御 API を持つサーバの既定が全インタフェースだと、「打ち忘れ」ではなく
# 「打たなかった日」が危険側に転ぶ）。
# 手元の PC から GUI を開くのがこのシステムの前提なので、ここでは開ける。
# **この引数を消すと Pi 自身からしか GUI が見えなくなる**（症状は「繋がらない」だけで
# 原因が分かりにくいので、消す前にこのコメントを読むこと）
write_unit surge-telemetry "WebSocket サーバ"  "raspi.nodes.telemetry_node --host 0.0.0.0" "surge-io.service"
# CPU の上限周波数（`raspi/io/cpufreq.py`。DISARM 中 1.5GHz・ARM 中 2.0GHz）を
# pi ユーザーの telemetry_node から書けるようにする。`scaling_max_freq` は既定
# root:root 644。cpufreq の policy は udev のイベントで扱いにくいので、起動の
# たびに `ExecStartPre=+`（root 権限で実行）で gpio グループに書き込み権限だけ渡す
# （`99-surge-fan.rules` と同じ思想）。write_unit が上書きしない drop-in に置く
mkdir -p /etc/systemd/system/surge-telemetry.service.d
cat > /etc/systemd/system/surge-telemetry.service.d/10-cpufreq.conf <<'EOF'
[Service]
ExecStartPre=+/bin/sh -c 'f=/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq; [ -e "$f" ] && chgrp gpio "$f" && chmod 664 "$f" || true'
EOF
# **常時上げてよい。** planning_node は `auto/cmd` に出すだけで、`cmd` には
# 一切 publish しない。engage するのは GUI の自動運転タブから人間が行うので、
# 起動していること自体が車を動かす条件にはならない（`--allow-arm` とは独立）
write_unit surge-planning  "自動運転"         "raspi.nodes.planning_node --quiet" \
           "surge-io.service"
# `follow_object` 用の対象追跡。**常時上げてよい**（上記コメント参照）。
# `--quiet` は渡さない（argparseに無いオプション）
write_unit surge-cam-track "対象追従(follow_object用)の追跡" \
           "raspi.nodes.cam_track_node" "surge-camera.service"
# ロガーの unit は**常に置く**（`--with-logger` を付けたときだけ enable する）。
# 置いておけば `sudo systemctl start surge-logger` で一時的に録れる
write_unit surge-logger    "MCAP 記録"        "raspi.nodes.logger_node --quiet" \
           "surge-io.service surge-camera.service"
if [ "$WITH_LOGGER" = 0 ]; then
  # 既定では止める。前回 --with-logger で入れたまま残っていることがある
  systemctl disable --now surge-logger 2>/dev/null || true
fi

# 廃止したセグメンテーション推論の unit が Pi に残っていれば止めて消す
systemctl disable --now surge-cam-perception 2>/dev/null || true
rm -f /etc/systemd/system/surge-cam-perception.service

# cam_e2e も**常時 enable**（IDLE/ACTIVE 設計。
# `auto/ctrl` が `cam_e2e` の間だけ推論する。`docs/development.md` §12.3）
write_unit surge-cam-e2e "カメラE2E(模倣学習)推論(cam_e2e用)" \
           "raspi.nodes.cam_e2e_node" "surge-camera.service"

# e2e_fusion も**常時 enable**（同じ IDLE/ACTIVE 設計。`auto/ctrl` が `e2e_fusion` の間だけ推論する。
# `docs/development.md` §12.4）。点群（surge-io）と画像（surge-camera）の両方を読む
write_unit surge-e2e-fusion "E2E融合(LiDAR+カメラ)推論(e2e_fusion用)" \
           "raspi.nodes.e2e_fusion_node" "surge-camera.service"

# stereo も**常時 enable**（同じ IDLE/ACTIVE 設計。`cam/config` の `depth`＝深度の視聴者か、ステレオを使う
# 自動運転モードが ARM 中に選ばれている間だけ照合する。`docs/archive/stereo_plan.md` 段階4）。未校正なら待つだけ
write_unit surge-stereo "前方ステレオの障害物検出(scan/stereo)" \
           "raspi.nodes.stereo_node" "surge-camera.service"

# stereo_e2e も**常時 enable**（同じ IDLE/ACTIVE 設計。`auto/ctrl` が `stereo_e2e` の間だけ推論する）。
# 視差（surge-stereo の `stereo/disp`）と画像（surge-camera）を読み、LiDAR は使わない
write_unit surge-stereo-e2e "ステレオE2E(画像+視差)推論(stereo_e2e用)" \
           "raspi.nodes.stereo_e2e_node" "surge-camera.service"

# line_perception も**常時 enable**（`UNITS` に入っている）。`line_trace` が
# 選ばれていない間は自身で IDLE に落ちる（`line_perception_node.py` の
# モジュールdocstring参照）ので、常時起動してよい
write_unit surge-line-perception "前方カメラの白線認識(line_trace用)" \
           "raspi.nodes.line_perception_node" "surge-camera.service"

# arrow_signal（矢印信号⑥、`raspi/nodes/arrow_signal_node.py`）も**常時 enable**（`UNITS` に入っている）。
# 誤検出の心配は GUI の設定パネル「矢印信号」の有効トグル（`config/signal.json` に残る）で抑える——
# OFF の間はカメラすら読まず `route/select` も流さない。以前は unit だけ置いて既定で無効にしていたが、
# 電源を入れて走らせると起動せず認識しない事故になった（2026-11-28）。
# 試験用の `raspi/tools/route_select.py` は同じ `signal` として publish するので、使うときは止める
write_unit surge-arrow-signal "前方カメラの矢印信号(⑥)認識" \
           "raspi.nodes.arrow_signal_node" "surge-camera.service"

# ── CPU の取り合いで走りの指令を止めない（nice の drop-in。write_unit が上書きしない） ──
#
# 走行中の load1 は 4 コアに対して 6〜8 あり（実機 `surge_20261128_072613`）、planning_node と telemetry_node が
# 知覚系と同じ優先度で取り合って、ヘアピン入口で `auto/cmd` の中継が 340ms 止まり、舵が直進のまま壁に当たった。
# 指令の経路（planning → telemetry）を知覚系より先に走らせる。io_node（-10、GPIO6 のハートビート）は
# それより上のまま。知覚系・記録は +5（使う人がいなければ休んでいるので、走りの邪魔をしないことを優先する）。
# camera は撮影の周期を崩さないよう 0 のまま
set_nice() {            # set_nice <unit> <nice>
  mkdir -p "/etc/systemd/system/$1.service.d"
  printf '[Service]\nNice=%s\n' "$2" > "/etc/systemd/system/$1.service.d/10-priority.conf"
}
set_nice surge-planning  -5
set_nice surge-telemetry -5
for u in surge-stereo surge-arrow-signal surge-cam-e2e surge-e2e-fusion surge-stereo-e2e \
         surge-line-perception surge-cam-track surge-logger; do
  set_nice "$u" 5
done

# avahi の補助（`raspi/tools/mdns_unicast.py`）。**これが無いと Wi-Fi だけで繋いだ端末
# （iPad・iPhone）から `surge-mk2.local` が引けず、GUI が開けない**ことがある:
# アクセスポイントが無線端末宛てのマルチキャストを中継しないと、avahi の返事が
# 届かない（実測。IP 直打ちなら開ける）。問い合わせ元へユニキャストで
# 返して塞ぐ。avahi は止めないし設定も変えない。バスには繋がらないので他の unit と
# 依存関係は無い
write_unit surge-mdns "ホスト名の mDNS 応答（ユニキャスト）" "raspi.tools.mdns_unicast"

# ── 古いログを消すタイマー（放置するとカードが埋まる） ──
#
# ## ★ 日付だけで消すのでは間に合わない
#
# 実測は **`.sfl` 2.5MB/分 ＋ `.mcap` 10.3MB/分 = 約 12.8MB/分**。
# 電源を入れっぱなしにすると **1日で 18GB** 増える。空きは 22GB しかないので、
# 「毎日・7日より古いものを消す」では**掃除が来る前にカードが埋まる**。
#
# そこで2本立てにする:
#   ① 7日より古いものを消す（普段はこれで足りる）
#   ② 合計が MAX_LOG_MB を超えている間、**古い順に消す**（連続運転の保険）
# タイマーは毎日ではなく**毎時**。
MAX_LOG_MB=8000
OUT_MAX_MB=10       # logs/*.out 1本あたりの上限
OUT_KEEP_MB=2       # 上限を超えたときに残す末尾

cat > /etc/systemd/system/surge-logclean.service <<EOF
[Unit]
Description=SURGE Mk.2 — 古い記録（.sfl / .mcap）を消す
[Service]
Type=oneshot
ExecStart=/usr/bin/find $ROOT/logs -name '*.sfl' -mtime +7 -delete
ExecStart=/usr/bin/find $ROOT/logs -name '*.mcap' -mtime +7 -delete
ExecStart=/usr/bin/find $ROOT/logs -name '*.mcap.bak' -mtime +7 -delete
# 合計が上限を超えている間、古い順に消す（mcap_repair --inplace の .mcap.bak も対象）。
# **最終更新が1分以内のもの（記録中）は消さない**——残りが記録中の1本だけになったとき、それを消すと
# 書き手は消えた実体へ書き続け、何も残らない。消せるものが無ければやめる
ExecStart=/bin/sh -c 'cd $ROOT/logs || exit 0; \
  while [ "\$(du -sm . | cut -f1)" -gt $MAX_LOG_MB ]; do \
    f=""; \
    for c in \$(ls -tr *.sfl *.mcap *.mcap.bak 2>/dev/null); do \
      [ -n "\$(find "\$c" -maxdepth 0 -mmin +1)" ] && { f="\$c"; break; }; \
    done; \
    [ -n "\$f" ] || break; \
    echo "上限 ${MAX_LOG_MB}MB 超過のため削除: \$f"; rm -f "\$f"; \
  done'
# 各サービスの標準出力（logs/<unit 名>.out、unit の StandardOutput=append:）は追記だけで、
# ★ このコメントは <<EOF の中なのでバッククォートを書かない（コマンドとして実行される）
# 放っておくと際限なく伸びる（カメラの再起動ループや LOG の連発で数十MB）。
# ${OUT_MAX_MB}MB を超えたら末尾 ${OUT_KEEP_MB}MB だけ残す。書き手は O_APPEND で開いているので、
# その場で中身を差し替えても続きは末尾に付く（ファイルを消すと書き手は消えたファイルに書き続ける）
ExecStart=/bin/sh -c 'cd $ROOT/logs || exit 0; \
  for f in *.out; do \
    [ -f "\$f" ] || continue; \
    [ "\$(wc -c < "\$f")" -gt $((OUT_MAX_MB * 1048576)) ] || continue; \
    tail -c $((OUT_KEEP_MB * 1048576)) "\$f" > "\$f.tmp" && cat "\$f.tmp" > "\$f"; \
    rm -f "\$f.tmp"; echo "\$f を末尾 ${OUT_KEEP_MB}MB に切り詰めた"; \
  done'
EOF
cat > /etc/systemd/system/surge-logclean.timer <<EOF
[Unit]
Description=SURGE Mk.2 — ログ掃除（毎時）
[Timer]
OnCalendar=hourly
Persistent=true
[Install]
WantedBy=timers.target
EOF

# Pi5純正ファン（`raspi/io/fan.py`）を pi ユーザーから書けるようにする udev ルール。
# 既定では root:root 644 で書けない（実機で確認済み）。`--safe` でも要る
# （ファンの手動制御と ARM 封印は無関係なため）
cp "$ROOT/raspi/setup/99-surge-fan.rules" /etc/udev/rules.d/99-surge-fan.rules
udevadm control --reload-rules
udevadm trigger --subsystem-match=hwmon
udevadm trigger --subsystem-match=thermal

# GUIからのシャットダウンを許可する（telemetry_node が sudo 経由で叩く固定コマンドのみ）。
# 引数まで固定しているので、GUI 側からの任意コマンド実行にはならない
# （99-surge-fan.rules が sysfs 書き込み権限だけを絞って渡しているのと同じ思想）
cat > /etc/sudoers.d/surge-shutdown <<EOF
$USER_NAME ALL=(root) NOPASSWD: /sbin/shutdown -h now
EOF
chmod 0440 /etc/sudoers.d/surge-shutdown
visudo -cf /etc/sudoers.d/surge-shutdown

# 動いている surge-io の引数（unit を書き換える前に起動したもの）を控えておく。
# `enable --now` は動いている unit を再起動しないので、書き換えた引数は次に起動するまで効かない
IO_RUNNING=""
IO_PID=$(systemctl show -p MainPID --value surge-io 2>/dev/null || echo 0)
if [ "${IO_PID:-0}" -gt 0 ] && [ -r "/proc/$IO_PID/cmdline" ]; then
  IO_RUNNING=$(tr '\0' ' ' < "/proc/$IO_PID/cmdline" | xargs)
fi
IO_WANT=$(echo "$PY -m $IO_ARGS" | xargs)

systemctl daemon-reload
systemctl enable --now "${UNITS[@]}" surge-logclean.timer

IO_STALE=0
if [ -n "$IO_RUNNING" ] && [ "$IO_RUNNING" != "$IO_WANT" ]; then
  IO_STALE=1
fi

echo
if [ "$IO_STALE" = 1 ]; then
  echo "=== unit を書き換えた（$MODE）。★ ただし surge-io はまだ古い引数で動いている ==="
  echo "  今: $IO_RUNNING"
  echo "  次: $IO_WANT"
  case "$IO_RUNNING" in
    *--allow-arm*) [ -n "$ARM" ] || echo "  ★★ 今の surge-io は --allow-arm 付き。封印はまだ効いていない" ;;
  esac
  echo "  反映: sudo systemctl restart surge-io （★ E-Stop がラッチする。車両のボタン2で解除）"
else
  echo "=== 入れた（$MODE） ==="
fi
systemctl --no-pager --plain list-units 'surge-*' | head -10
echo
echo "  状態  : systemctl status surge-io"
echo "  ログ  : journalctl -u surge-io -f   /   tail -F $ROOT/logs/surge-io.out"
echo "  停止  : sudo systemctl stop ${UNITS[*]}"
echo "  無効化: sudo $0 --remove"
if [ "$WITH_LOGGER" = 1 ]; then
  echo
  echo "  ★ surge-logger 有効。SD に約 10.3MB/分（1日 15GB）書く。書き換え寿命に注意"
else
  echo
  echo "  記録: 既定では何も録らない。GUI の「ログ」タブから開始/停止する"
  echo "        .sfl  … Pi の SD に書く（GUI から一覧・ダウンロード・削除できる）"
  echo "        .mcap … SD には書かず、ブラウザに直接ダウンロードされる"
  echo "        GUI を開けないときは代わりに: tools/record.sh（Mac で実行）"
fi
echo
if [ -n "$ARM" ]; then
  echo
  # 引数は `$ARM` から拾って出す。**数字をここに直書きすると必ず腐る**（実際に腐った）
  echo "  ★★ arm 有効。GUI で ARM を押せばモータが回る（$ARM。上限は STM32 の LIMITS が優先）"
  echo "  ★  surge-io を止めた時点で STM32 が E-Stop をラッチする（車両のボタン2で解除）"
fi
