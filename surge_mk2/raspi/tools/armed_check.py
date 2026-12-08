"""Pi 上で「今 ARM 中（走れる状態）か」を調べる。`tools/deploy.sh` が再起動の前に呼ぶ。

    python -m raspi.tools.armed_check        # 終了コード 0=止まっている／分からない 3=ARM 中

`vehicle_state` を最大 1 秒待ち、`mode != 0`（MANUAL/AUTO）か `armed` なら ARM 中とする。
io_node が動いていない（何も届かない）ときは「止まっている」扱い——その場合は再起動しても
走っている車を止めることにはならない。

ARM 中に `--restart` すると telemetry のデッドマンで急停止し、slam2d の確定前の地図も消える
（2026-12-08 のレビュー C-6）。deploy は ARM 中なら `--force` が無い限り再起動しない。
"""

from __future__ import annotations

import sys
import time

ARMED_EXIT = 3


def is_armed(state) -> bool:
    return bool(getattr(state, "armed", False)) or int(getattr(state, "mode", 0)) != 0


def main(timeout_s: float = 1.0) -> int:
    from raspi.bus.zbus import Subscriber
    from raspi.msgs.types import TOPIC_VEHICLE_STATE

    with Subscriber([TOPIC_VEHICLE_STATE]) as sub:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            for _topic, msg in sub.poll(timeout_ms=50):
                if is_armed(msg):
                    print(f"ARM 中（mode={msg.mode} armed={msg.armed}）")
                    return ARMED_EXIT
                print("止まっている")
                return 0
    print("vehicle_state が届かない（io_node が動いていない）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
