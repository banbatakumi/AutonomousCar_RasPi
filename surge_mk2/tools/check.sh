#!/usr/bin/env bash
# CI と**同じ検査**をローカルで走らせる。**CI（`.github/workflows/ci.yml`）もこのスクリプトを呼ぶ。**
#
#   ./tools/check.sh                  全部
#   ./tools/check.sh --fast           生成物の --check と ruff だけ（数秒。コミット前向き）
#   ./tools/check.sh --only raspi,sim 区分を選ぶ（gen ruff raspi tools sim slam2d ml gui）
#
# ## なぜ要るか
#
# 生成器の `--check` を3つ持っていても、**実行を人間の記憶に頼ると忘れる。**
# GitHub Actions が動くのは push 後なので、手元でも同じものを1コマンドで
# 打てないと「push してから気づく」を繰り返す。
#
# ## 対象の一覧はここにしか書かない
#
# 以前は CI と このスクリプトにテストの対象を別々に手書きしていて、ずれた
# （ml_stereo_e2e・tools/stereo_bench・GUI の eslint/vitest がどちらでも回っていなかった。
# 2026-12-08 のレビュー C-5）。CI はこのスクリプトを `--only` で区分ごとに呼ぶだけにした。
# ML は `ml_*/tests` を glob で拾うので、系統を足しても書き足し忘れが起きない。
#
# ## ファーム
#
# fwsim のテストはファームのリポジトリ（`tools/fwsim/fw.py` の `FW_DIR`・`SURGE_FW_DIR`）が無いと飛ぶ。
# CI は `SURGE_REQUIRE_FW=1` でファームを checkout して回す（飛ばすと「写しの照合」が緑のまま走らない）。
#
# pre-commit に入れるなら（リポジトリ根で。シンボリックリンクにすると `$0` が `.git/hooks/` を指し、
# 下の `cd` が別の場所へ行くので、絶対パスで呼ぶ小さなフックにする）:
#   printf '#!/bin/sh\nexec "$(git rev-parse --show-toplevel)/surge_mk2/tools/check.sh" --fast\n' \
#     > .git/hooks/pre-commit && chmod +x .git/hooks/pre-commit
set -u

cd "$(dirname "$0")/.." || exit 1
PY=".venv/bin/python"
[ -x "$PY" ] || PY="python3"

ALL="gen ruff raspi tools sim slam2d ml gui"
ONLY="$ALL"
case "${1:-}" in
  --fast) ONLY="gen ruff" ;;
  --only) ONLY="$(echo "${2:-}" | tr ',' ' ')" ;;
  "") ;;
  *) echo "使い方: $0 [--fast | --only gen,ruff,raspi,tools,sim,slam2d,ml,gui]" >&2; exit 2 ;;
esac
for s in $ONLY; do
  case " $ALL " in *" $s "*) ;; *) echo "知らない区分: $s（$ALL）" >&2; exit 2 ;; esac
done
want() { case " $ONLY " in *" $1 "*) return 0 ;; esac; return 1; }

fail=0
run() {                 # run <説明> <コマンド...>
  local label=$1; shift
  printf '── %s\n' "$label"
  if "$@"; then
    return 0
  fi
  echo "   ✗ 失敗: $label" >&2
  fail=1
}

# ── 生成物が正と一致しているか（これが本体） ──
if want gen; then
  run "vehicle.toml → gui/src/generated/vehicle.ts" "$PY" config/generate.py --check
  run "protocol.toml → proto/packets.py, surge_proto.h" "$PY" raspi/proto/generate.py --check
  run "msgs/types.py → gui/src/generated/msgs.ts" "$PY" config/gen_msgs.py --check
  # 生成コードだけでなく**文書中の版番号**も見る（手書きの版番号は片方だけ古くなっても気づけない）
  run "protocol.toml → 文書中の版番号" "$PY" config/check_docs.py --check
fi

# 未使用 import・空 f-string・未定義名（issue #24 の再発防止）。規則と対象は pyproject.toml の [tool.ruff]。
# ruff は dev 専用（Pi の requirements には入れない）なので、無ければ黙って飛ばす
if want ruff; then
  RUFF=".venv/bin/ruff"
  [ -x "$RUFF" ] || RUFF="$(command -v ruff || true)"
  if [ -n "$RUFF" ]; then
    run "ruff" "$RUFF" check .
  else
    echo "── ruff … 見つからないので飛ばす（.venv/bin/pip install ruff で有効化）"
  fi
fi

want raspi && run "pytest (raspi)" "$PY" -m pytest raspi/tests -q
# Mac 側の補助ツール。校正（`tools/calib`）の値は全ノードとファームが信じて走るので、解析が真値を
# 復元するかのテスト（真値の分かっているシムで試験を走らせる。約 40 秒）も入れる。
# fwsim はファームの定数の写しの突き合わせ・制御ロジック・車速 KF（全部で数秒）
want tools && run "pytest (tools)" "$PY" -m pytest tools/tests tools/calib/tests tools/cam_calib/tests \
  tools/fwsim/tests tools/stereo_bench/tests -q
want sim && run "pytest (sim)" "$PY" -m pytest sim/tests -q
# SLAM（Pi の走行中も同じコードが動く）
want slam2d && run "pytest (slam2d)" "$PY" -m pytest slam2d/tests -q

# ML のテスト（torch が要る）。系統ごとに別プロセスで回す（テストのモジュール名が系統間で同じため）
if want ml; then
  if "$PY" -c "import torch" 2>/dev/null; then
    for t in ml_*/tests; do
      run "pytest (${t%/tests})" "$PY" -m pytest "$t" -q
    done
  else
    echo "── pytest (ml_*) … torch が無いので飛ばす"
  fi
fi

if want gui; then
  if [ -d gui/node_modules ]; then
    run "tsc -b" bash -c "cd gui && npx tsc -b"
    run "eslint" bash -c "cd gui && npm run --silent lint"
    run "vitest" bash -c "cd gui && npm test --silent"
  else
    echo "── gui … gui/node_modules が無いので飛ばす（npm ci を先に）"
  fi
fi

[ "$fail" = 0 ] && echo "すべて通った" || echo "失敗あり" >&2
exit "$fail"
