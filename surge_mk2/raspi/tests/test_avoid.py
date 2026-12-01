"""`raspi/nav/avoid.py`（経路を横へずらした一時経路の共通部品）のテスト。

半径5mの円周コースで確かめる:

- 合流の一時経路（`join_in`）は始点で車の位置と向きに一致し、窓の終わりで経路へつながる。窓の外は元の経路のまま
- 車体と点群の余裕（`clearance_to_points`）
"""

import math
import unittest

import numpy as np

from raspi.nav import avoid as av
from raspi.nav.centerline import normals
from raspi.nav.raceline import RaceLine, curvature

R = 5.0
FOOT = ((0.30, 0.09), (0.30, -0.09), (-0.07, -0.09), (-0.07, 0.09))


def _ring_path(v=2.0) -> RaceLine:
    n = int(2 * math.pi * R / 0.1)
    a = np.arange(n) * 2 * math.pi / n
    xy = np.column_stack([R * np.cos(a), R * np.sin(a)])      # 反時計回り
    return RaceLine(xy=xy, v=np.full(n, v), kappa=curvature(xy), length=2 * math.pi * R)


class TestJoinIn(unittest.TestCase):
    def test_starts_at_the_car_and_ends_on_the_path(self):
        path = _ring_path()
        nrm = normals(path.xy)
        i, d0, slope0, length = 20, 0.2, -0.15, 2.0
        plan = av.join_in(path, i, d0, slope0, length)
        xy = plan.path.xy
        # 始点: 横に d0 ずれている
        self.assertAlmostEqual(float((xy[i] - path.xy[i]) @ nrm[i]), d0, places=6)
        # 始点の向き: 経路の接線に対して傾き slope0
        t = path.xy[i + 1] - path.xy[i]
        q = xy[i + 1] - xy[i]
        rel = math.atan2(t[0] * q[1] - t[1] * q[0], t @ q)
        self.assertAlmostEqual(math.tan(rel), slope0, delta=0.03)
        # 窓の終わりから先は元の経路のまま
        end = int(plan.window[-1])
        np.testing.assert_allclose(xy[end + 1:end + 40], path.xy[end + 1:end + 40], atol=1e-9)
        self.assertLess(float(np.abs((xy[end] - path.xy[end]) @ nrm[end])), 1e-3)
        self.assertEqual(len(plan.path), len(path))


class TestClearance(unittest.TestCase):
    def test_clearance_to_points(self):
        xy = np.column_stack([np.linspace(0.0, 1.0, 11), np.zeros(11)])
        far = np.array([[0.5, 1.0]])
        near = np.array([[0.5, 0.05]])
        self.assertGreater(av.clearance_to_points(xy, FOOT, far), 0.8)
        self.assertLess(av.clearance_to_points(xy, FOOT, near), 0.0)


if __name__ == "__main__":
    unittest.main()
