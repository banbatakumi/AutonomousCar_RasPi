"""Pi 上で「`vehicle.toml` の `[control]` が STM32 に入ったか」を調べる。`tools/deploy.sh --restart-io` が再起動の後に呼ぶ。

    python -m raspi.tools.control_params_check [--timeout 20]
    # 終了コード 0=ok（全項目が STM32 の答えと一致） 1=mismatch/unsupported/invalid 2=決まらない（pending のまま・届かない）

`diag/link` の `control_params_status`（GUI の「制御パラメータ: 適用済み ✓」と同じ値）を、`pending` 以外になるまで待つ。
io_node は接続のたびに `[control]` を STM32 へ送るので、再起動の直後はしばらく `pending`（や `none`）になる。
"""

from __future__ import annotations

import argparse
import sys
import time

_FINAL_BAD = ("mismatch", "unsupported", "invalid")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--timeout", type=float, default=20.0, help="待つ時間 [s]")
    args = ap.parse_args(argv)

    from raspi.bus.zbus import Subscriber
    from raspi.msgs.types import TOPIC_DIAG_LINK

    last = None
    with Subscriber([TOPIC_DIAG_LINK]) as sub:
        end = time.monotonic() + args.timeout
        while time.monotonic() < end:
            for _topic, msg in sub.poll(timeout_ms=100):
                last = msg
                st = msg.control_params_status
                if st == "ok":
                    print(f"制御パラメータ: 適用済み ✓（{len(msg.control_params)} 項目が STM32 の答えと一致）")
                    return 0
                if st in _FINAL_BAD:
                    print(f"!! 制御パラメータ: {st}")
                    for p in msg.control_params_problems:
                        print(f"   {p}")
                    return 1
    if last is None:
        print(f"!! diag/link が {args.timeout:.0f} 秒届かない（io_node が動いていない？）")
    else:
        print(f"!! 制御パラメータ: {last.control_params_status} のまま {args.timeout:.0f} 秒たった"
              "（STM32 と繋がっているか GUI で確かめる）")
    return 2


if __name__ == "__main__":
    sys.exit(main())
