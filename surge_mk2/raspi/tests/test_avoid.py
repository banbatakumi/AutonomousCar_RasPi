"""`raspi/nav/avoid.py`（障害物を横へ避ける一時経路）のテスト。

半径5mの円周コース（道幅を変えられる）に障害物を置いて確かめる:

- 避ける経路は窓の外では元の経路と同じ（添字もそのまま）
- 車体外形が障害物と壁から `clear` 以上離れる
- 足す曲率が「曲がれる曲率の余り」に収まる
- 道が狭くて通れなければ `None`、近すぎて横へずれる距離が無くても `None`
- 窓の速度を抑え、手前で減速し切れるように下げる
"""

import math
import unittest


import numpy as np

from raspi.nav import avoid as av
from raspi.nav.obstacles import Obstacle
from raspi.nav.raceline import RaceLine, curvature

R = 5.0
RES = 0.02
FOOT = ((0.30, 0.09), (0.30, -0.09), (-0.07, -0.09), (-0.07, 0.09))


class _RingGrid:
    """半径 `R ± width/2` に壁がある円周コースの格子（`_BodyCheck` が読む面だけ）。"""

    def __init__(self, width: float) -> None:
        self.resolution = RES
        self.origin = (-R - 2.0, -R - 2.0)
        n = int((2 * R + 4.0) / RES)
        c = (np.arange(n) + 0.5) * RES + self.origin[0]
        xx, yy = np.meshgrid(c, c)
        rr = np.hypot(xx, yy)
        self._wall = (np.abs(rr - (R + width / 2)) < RES) | (np.abs(rr - (R - width / 2)) < RES)

    def wall_mask(self):
        return self._wall


def _ring_path(v=2.0) -> RaceLine:
    n = int(2 * math.pi * R / 0.1)
    a = np.arange(n) * 2 * math.pi / n
    xy = np.column_stack([R * np.cos(a), R * np.sin(a)])      # 反時計回り
    return RaceLine(xy=xy, v=np.full(n, v), kappa=curvature(xy), length=2 * math.pi * R)


def _obstacle_on_path(path: RaceLine, index: int, r=0.08, lateral=0.0) -> Obstacle:
    x, y = path.xy[index]
    nx, ny = x / R, y / R                                      # 外向き（進行方向の右）
    return Obstacle(x - lateral * nx, y - lateral * ny, r, 10)


class TestCapSpeed(unittest.TestCase):
    def test_window_is_capped_and_approach_decelerates(self):
        path = _ring_path(v=2.0)
        window = np.arange(50, 70)
        out = av.cap_speed(path, window, 1.0, a_brake=2.0)
        self.assertTrue(np.all(out.v[window] <= 1.0))
        # 手前は窓の入口で 1.0 になるよう減速: v² ≤ 1 + 2·a·d
        d = (50 - np.arange(30, 50)) * (2 * math.pi * R / len(path))
        self.assertTrue(np.all(out.v[30:50] <= np.sqrt(1.0 + 2 * 2.0 * d) + 1e-9))
        self.assertEqual(out.v[0], 2.0)

    def test_exit_accelerates_within_the_limit(self):
        """`a_accel` を渡すと、窓の出口でも1点で元の速度へ跳ばない。"""
        path = _ring_path(v=2.0)
        window = np.arange(50, 70)
        step = 2 * math.pi * R / len(path)
        self.assertEqual(av.cap_speed(path, window, 1.0, a_brake=2.0).v[70], 2.0)
        out = av.cap_speed(path, window, 1.0, a_brake=2.0, a_accel=1.5)
        d = (np.arange(70, 100) - 69) * step
        self.assertTrue(np.all(out.v[70:100] <= np.sqrt(1.0 + 2 * 1.5 * d) + 1e-9))
        self.assertLess(out.v[70], 1.2)
        self.assertEqual(out.v[200], 2.0)


if __name__ == "__main__":
    unittest.main()
