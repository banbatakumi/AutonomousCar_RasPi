"""`nav/obstacles.py`（凍結地図に無いものを見つける）のテスト。

縛る性質:

- **真正面の障害物が、点群の継ぎ目（方位 0°）で割れない。** 他に候補点があっても1つのまま、
  遠くて点が少なくても検出される
- 壁の近くの除外は**距離**で効く（格子に対して斜めの壁でも指定の幅だけ除外する）
- 壁寄りの障害物は、`wall_pad` の外に1点でもあれば 10cm 壁寄りの点まで数える。
  `wall_pad` の外に点が無い塊（壁の点のずれ）は数えない
"""

import math
import unittest


import numpy as np

from raspi.nav import obstacles as obs_mod
from raspi.nav.deskew import Points
from slam2d.core.grid import OccGrid


def _open_grid() -> OccGrid:
    """全面が空きと分かっている凍結地図（8m 四方、車は中央）。"""
    g = OccGrid(resolution=0.025, size_m=8.0)
    g.misses[:] = 5
    g.frozen = True
    return g


def _scan(*circles: tuple[float, float, float]) -> Points:
    """車体座標の円柱 `(x, y, r)` を、方位 0〜359° の順（実機の点群と同じ）で見た点群。"""
    xs, ys, hit = [], [], []
    for deg in range(360):
        a = math.radians(deg)
        dx, dy = math.cos(a), math.sin(a)
        best = math.inf
        for cx, cy, r in circles:
            b = dx * cx + dy * cy
            disc = b * b - (cx * cx + cy * cy - r * r)
            if disc >= 0.0 and b > 0.0:
                best = min(best, b - math.sqrt(disc))
        ok = math.isfinite(best)
        t = best if ok else 3.9
        xs.append(t * dx)
        ys.append(t * dy)
        hit.append(ok)
    return Points(np.array(xs), np.array(ys), np.array(hit), 1, False)


class TestSeam(unittest.TestCase):
    POSE = (0.0, 0.0, 0.0)

    def _near(self, out, x, y):
        return [o for o in out if math.hypot(o.x - x, o.y - y) < 0.3]

    def test_obstacle_dead_ahead_alone(self):
        out = obs_mod.detect(_open_grid(), _scan((1.5, 0.0, 0.10)), self.POSE)
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0].n, 7)

    def test_obstacle_dead_ahead_is_not_split_by_another_candidate(self):
        """左にもう1つあると、正面の点（357〜359° と 0〜3°）の間に別の候補が挟まる。"""
        alone = obs_mod.detect(_open_grid(), _scan((1.5, 0.0, 0.10)), self.POSE)[0]
        out = obs_mod.detect(_open_grid(), _scan((1.5, 0.0, 0.10), (0.0, 1.5, 0.10)), self.POSE)
        front = self._near(out, 1.5, 0.0)
        self.assertEqual(len(front), 1)
        self.assertEqual(front[0].n, alone.n)
        self.assertAlmostEqual(front[0].y, 0.0, delta=0.01)
        self.assertAlmostEqual(front[0].r, alone.r, delta=0.005)
        self.assertEqual(len(self._near(out, 0.0, 1.5)), 1)

    def test_far_obstacle_dead_ahead_is_still_detected(self):
        """3m 先は3点しか当たらない。割れると `min_points` を切って検出されなかった。"""
        out = obs_mod.detect(_open_grid(), _scan((3.0, 0.0, 0.10), (0.0, 1.5, 0.10)), self.POSE)
        self.assertEqual(len(self._near(out, 3.0, 0.0)), 1)


class TestWallPad(unittest.TestCase):
    def test_diagonal_wall_is_padded_by_distance(self):
        """45° の壁から 0.15m 未満のセルは候補にしない（ひし形の膨張だと 10.6cm しか除外しない）。"""
        g = _open_grid()
        i = np.arange(60, 260)
        g.hits[i, i] = 20                        # 対角の壁
        g.hits[i, i + 1] = 20
        free = obs_mod.free_mask(g, 0.15)
        rows, cols = np.nonzero(free[80:240, 80:240])
        # 壁（直線 row = col）までの距離
        d = np.abs(rows - cols) / math.sqrt(2.0) * g.resolution
        self.assertGreaterEqual(float(d.min()), 0.15 - g.resolution)

    def test_axis_aligned_wall_is_unchanged(self):
        g = _open_grid()
        g.hits[100, 50:250] = 20
        free = obs_mod.free_mask(g, 0.15)
        self.assertFalse(free[94:107, 60:240].any())      # ±6 セル（0.15m）は除外
        self.assertTrue(free[93, 60:240].all())
        self.assertTrue(free[107, 60:240].all())


class TestNearBand(unittest.TestCase):
    """実機（道幅 約0.6m）: 壁から 25cm の障害物が `wall_pad=0.25` で見つからず当たった。"""

    POSE = (0.0, 0.0, 0.0)
    PAD = 0.25

    def _grid(self) -> OccGrid:
        g = _open_grid()
        col, row = g.to_cell(np.array([0.0]), np.array([-0.26]))
        g.hits[int(row[0]), :] = 20                 # 車の右 26cm に、進行方向と平行な壁
        return g

    def _detect(self, pts, *, near: bool):
        g = self._grid()
        return obs_mod.detect(g, pts, self.POSE, wall_pad=self.PAD,
                              free=obs_mod.free_mask(g, self.PAD),
                              near=obs_mod.free_mask(g, obs_mod.near_pad(self.PAD)) if near else None)

    def test_obstacle_beside_wall_is_counted_with_near_band(self):
        pts = _scan((2.0, 0.0, 0.06))               # 壁から 20〜32cm にまたがる
        self.assertEqual(self._detect(pts, near=False), [])
        out = self._detect(pts, near=True)
        self.assertEqual(len(out), 1)
        self.assertGreaterEqual(out[0].n, 3)

    def test_cluster_without_a_point_outside_wall_pad_is_ignored(self):
        pts = _scan((2.0, -0.07, 0.05))             # 全点が壁から 25cm 未満（壁の点のずれに相当）
        self.assertEqual(self._detect(pts, near=True), [])

    def test_near_pad_never_exceeds_wall_pad(self):
        self.assertAlmostEqual(obs_mod.near_pad(0.25), 0.15)
        self.assertAlmostEqual(obs_mod.near_pad(0.15), 0.10)
        self.assertAlmostEqual(obs_mod.near_pad(0.05), 0.05)


class TestVelocityTracker(unittest.TestCase):
    """動く物の速度を出す。静止物の重心のぶれを速度と取り違えない。"""

    def _run(self, track):
        tr = obs_mod.VelocityTracker()
        out = []
        for k in range(10):
            x, y = track(k * 0.1)
            out = tr.update(k * 0.1, [obs_mod.Obstacle(x, y, 0.1, 5)])
        return out[0]

    def test_constant_velocity_is_recovered(self):
        o = self._run(lambda t: (1.0 + 0.8 * t, 2.0 - 0.3 * t))
        self.assertAlmostEqual(o.vx, 0.8, places=2)
        self.assertAlmostEqual(o.vy, -0.3, places=2)

    def test_static_jitter_is_not_a_velocity(self):
        rng = np.random.default_rng(0)
        o = self._run(lambda t: (1.0 + rng.normal(0, 0.03), 2.0 + rng.normal(0, 0.03)))
        self.assertEqual(o.speed, 0.0)

    def test_one_missed_cycle_keeps_the_velocity(self):
        """1 周期見えなくても履歴を捨てない（捨てると 0.3〜0.4s 静止物に見える）。"""
        tr = obs_mod.VelocityTracker()
        out = []
        for k in range(10):
            t = k * 0.1
            if k == 6:
                out = tr.update(t, [])
                continue
            out = tr.update(t, [obs_mod.Obstacle(1.0 + 1.5 * t, 2.0, 0.1, 5)])
            if k == 7:
                self.assertAlmostEqual(out[0].vx, 1.5, places=1)
        self.assertAlmostEqual(out[0].vx, 1.5, places=1)

    def test_one_missed_scan_keeps_a_confirmed_obstacle(self):
        """確かな物（2 周期以上見えた）を 1 周期見落としても、予測の位置で出し続け、`confirm` も外さない。
        2 周期続けて見えなければ出さない（LD06 の継ぎ目を物の方位が走査と同じ向きに越えると、その 1 周には写らない）。"""
        tr = obs_mod.VelocityTracker()
        cone = np.column_stack([np.full(4, 2.0), np.linspace(0.30, 0.40, 4)])
        seen = obs_mod.Obstacle(2.0, 0.35, 0.05, 4, cone)
        prev = []
        for k in range(4):
            now = tr.update(k * 0.1, [seen] if k != 2 else [])
            conf = obs_mod.confirm(now, prev)
            prev = now
            if k >= 1:
                self.assertEqual(len(conf), 1, f"周期 {k}")
        self.assertEqual(len(tr.update(0.4, [])), 1)
        self.assertEqual(tr.update(0.5, []), [])

    def test_single_detection_is_not_coasted(self):
        """1 回しか見えていない物（ノイズかもしれない）は、見えなくなったら出さない。"""
        tr = obs_mod.VelocityTracker()
        tr.update(0.0, [obs_mod.Obstacle(2.0, 0.35, 0.05, 4)])
        self.assertEqual(tr.update(0.1, []), [])

    def test_lost_track_is_dropped_after_a_while(self):
        """長く見えない履歴は捨てる（別の物に結ばない）。"""
        tr = obs_mod.VelocityTracker()
        for k in range(6):
            tr.update(k * 0.1, [obs_mod.Obstacle(1.0 + 1.5 * k * 0.1, 2.0, 0.1, 5)])
        for k in range(6, 11):
            tr.update(k * 0.1, [])
        out = tr.update(1.1, [obs_mod.Obstacle(2.65, 2.0, 0.1, 5)])
        self.assertEqual(out[0].speed, 0.0)

    def test_split_detection_of_one_car_is_merged(self):
        """1 台の車が 2 つの検出（後ろ面と側面）に割れても、1 つの動く物として返す（余った方が静止物にならない）。"""
        tr = obs_mod.VelocityTracker()
        out = []
        for k in range(10):
            t = k * 0.1
            x = 1.0 + 1.5 * t
            rear = np.column_stack([np.full(5, x), np.linspace(-0.09, 0.09, 5)])
            side = np.column_stack([np.linspace(x + 0.25, x + 0.40, 4), np.full(4, 0.09)])
            objs = [obs_mod.Obstacle(float(rear[:, 0].mean()), 0.0, 0.09, 5, rear)]
            if k >= 3:                                            # 途中から側面も見える（間隔 0.25m で別の塊）
                objs.append(obs_mod.Obstacle(float(side[:, 0].mean()), 0.09, 0.08, 4, side))
            out = tr.update(t, objs)
        self.assertEqual(len(out), 1)
        self.assertGreater(out[0].speed, 1.0)

    def test_static_obstacle_beside_a_passing_car_is_not_merged(self):
        """動く車のそばの静止物（自分の追跡がある）は車にまとめない。"""
        tr = obs_mod.VelocityTracker()
        cone = np.column_stack([np.full(5, 2.0), np.linspace(0.30, 0.40, 5)])
        out = []
        for k in range(10):
            t = k * 0.1
            x = 1.0 + 1.5 * t
            rear = np.column_stack([np.full(5, x), np.linspace(-0.09, 0.09, 5)])
            out = tr.update(t, [obs_mod.Obstacle(x, 0.0, 0.09, 5, rear),
                                obs_mod.Obstacle(2.0, 0.35, 0.05, 5, cone)])
        self.assertEqual(len(out), 2)
        self.assertEqual(sorted(round(o.speed > 0.0) for o in out), [0, 1])



if __name__ == "__main__":
    unittest.main()


class TestBehindWall(unittest.TestCase):
    """`behind`（`Frontend.behind_wall`）が「壁の向こう」と言った候補は捨てる。LiDAR の光は壁を通らないので、
    低い壁の上を越えて見えた奥か壁での反射（木の仕切り壁の向こうの点がヘアピンの空きに障害物として出た）。"""

    POSE = (0.0, 0.0, 0.0)

    def test_candidates_behind_a_wall_are_dropped(self):
        pts = _scan((1.5, 0.0, 0.10), (0.0, 1.5, 0.10))
        seen = []

        def behind(x, y):
            seen.append(len(x))
            return y > 1.0                                  # 左の物は壁の向こうだったとする

        out = obs_mod.detect(_open_grid(), pts, self.POSE, behind=behind)
        self.assertEqual(len(out), 1)
        self.assertAlmostEqual(out[0].x, 1.5, delta=0.15)
        # 候補（地図の空きに落ちた点）だけを渡す。全点を撃たない
        self.assertEqual(len(seen), 1)
        self.assertLess(seen[0], 40)

    def test_all_behind_returns_nothing(self):
        out = obs_mod.detect(_open_grid(), _scan((1.5, 0.0, 0.10)), self.POSE,
                             behind=lambda x, y: np.ones(len(x), dtype=bool))
        self.assertEqual(out, [])


class TestWallShift(unittest.TestCase):
    """へこんだ・ずれたダクトの壁（壁の脇の長く細い線）は障害物にしない。物体は残す。"""

    POSE = (0.0, 0.0, 0.0)

    def _grid(self) -> OccGrid:
        g = _open_grid()
        g.hits[:, 280:282] = 20             # x = +3.0 付近の縦の壁
        return g

    def _line(self, x: float, half_len: float, n: int = 12) -> Points:
        ys = np.linspace(-half_len, half_len, n)
        return Points(np.full(n, x), ys, np.ones(n, dtype=bool), 1, False)

    def test_long_thin_line_beside_wall_is_dropped(self):
        g = self._grid()
        wd = obs_mod.wall_distance(g)
        wall_x = g.to_world(np.array([280]), np.array([0]))[0][0]
        pts = self._line(float(wall_x) - 0.22, 0.4)      # 壁の手前 22cm（wall_pad 0.15 の外）に長さ 0.8m の線
        self.assertTrue(obs_mod.detect(g, pts, self.POSE, wall_pad=0.15))      # 渡さなければ従来どおり出る
        self.assertEqual(obs_mod.detect(g, pts, self.POSE, wall_pad=0.15, wall_dist=wd), [])

    def test_compact_object_beside_wall_is_kept(self):
        g = self._grid()
        wd = obs_mod.wall_distance(g)
        wall_x = float(g.to_world(np.array([280]), np.array([0]))[0][0])
        pts = self._line(wall_x - 0.22, 0.06, n=6)
        self.assertEqual(len(obs_mod.detect(g, pts, self.POSE, wall_pad=0.15, wall_dist=wd)), 1)

    def test_long_line_far_from_wall_is_kept(self):
        g = _open_grid()
        wd = obs_mod.wall_distance(g)
        pts = self._line(1.5, 0.4)
        self.assertEqual(len(obs_mod.detect(g, pts, self.POSE, wall_pad=0.15, wall_dist=wd)), 1)
