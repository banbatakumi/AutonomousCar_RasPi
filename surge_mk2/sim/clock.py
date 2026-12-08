"""シムの「今」と「待つ」の差し替え。`SimLink`・`sim.bench` が受け取る。

- `WallClock`: 壁時計（`time.monotonic_ns` と `time.sleep`）。`sim.run`（io_node と GUI が実時間で
  動く）と `sim.bench --realtime` が使う
- `VirtualClock`: 仮想時間。**待つ＝時計を進めるだけ**で、計算に何秒かかっても時刻は進まない。
  `sim.bench` の既定。ホストの負荷（重いベンチの並列・他のプロセス）で計画周期・指令の間隔が変わらず、
  同じ seed・同じコマンドなら同じ結果になる（`sim/bench.py` の「仮想時間」）

`VirtualClock` は 0 から始めない。`VirtualStm32.advance_to` は `_t0 == 0` を「まだ始まっていない」と
読むので、0 で始めると毎回やり直しになる。
"""

from __future__ import annotations

import time

__all__ = ["WallClock", "VirtualClock", "VIRTUAL_START_NS"]

#: `VirtualClock` の始まりの時刻 [ns]（0 でなければ何でもよい）
VIRTUAL_START_NS = 1_000_000_000


class WallClock:
    """壁時計。"""

    virtual = False

    @staticmethod
    def now_ns() -> int:
        return time.monotonic_ns()

    @staticmethod
    def sleep(seconds: float) -> None:
        time.sleep(max(0.0, seconds))


class VirtualClock:
    """仮想時間。`sleep` と `advance` だけが時刻を進める（単調、ns の整数）。"""

    virtual = True

    def __init__(self, start_ns: int = VIRTUAL_START_NS) -> None:
        if start_ns <= 0:
            raise ValueError("VirtualClock は正の時刻から始める（VirtualStm32 が 0 を未開始と読む）")
        self._t = int(start_ns)

    def now_ns(self) -> int:
        return self._t

    def sleep(self, seconds: float) -> None:
        self.advance(seconds)

    def advance(self, seconds: float) -> None:
        if seconds > 0.0:
            self._t += int(round(seconds * 1e9))

    def advance_to(self, t_ns: int) -> None:
        self._t = max(self._t, int(t_ns))
