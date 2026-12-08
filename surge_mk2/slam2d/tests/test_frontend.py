"""`core/frontend.py`（1周期の処理）のテスト。

縛る性質:

- 止まっていれば姿勢は動かない／キーフレームは増えない
- 動けばキーフレームが増え、地図が育つ
- **見失っても地図作成を永久に止めない**（旧実装が落ちた「見失い→地図を更新
  しない→永久に見失う」の再発防止）
- 凍結地図では地図を焼かない（追跡専用）
- `apply_correction()`で地図・軌跡・今の姿勢がまとめて補正される
- 凍結地図で壁の向こうに見えた点を位置合わせから外す（外しすぎたらやめる）
"""

import math
import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import numpy as np  # noqa: E402

from slam2d.core import frontend as frontend_mod  # noqa: E402
from slam2d.core.frontend import Frontend, FrontendConfig  # noqa: E402
from slam2d.core.grid import OccGrid  # noqa: E402
from slam2d.core.motion import (ConstantVelocityModel, ExternalTwistModel,  # noqa: E402
                                GyroBiasEstimator, SpeedScaleEstimator)
from slam2d.core.types import Pose2D, RawScan, Twist2D, compose  # noqa: E402
from slam2d.tests.helpers import ROOM, make_raw_scan, make_room_points  # noqa: E402


def _make_frontend(motion=None, **config_kwargs) -> Frontend:
    grid = OccGrid(resolution=0.025, size_m=14.0, origin=(-2.0, -2.0))
    if motion is None:
        motion = ConstantVelocityModel()
    return Frontend(grid, motion, FrontendConfig(max_range=8.0, **config_kwargs))


class TestStationary(unittest.TestCase):
    def test_pose_does_not_drift(self):
        fe = _make_frontend()
        for _ in range(10):
            u = fe.update(make_raw_scan(3.0, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        self.assertAlmostEqual(fe.pose.x, 0.0, delta=0.01)
        self.assertAlmostEqual(fe.pose.y, 0.0, delta=0.01)
        self.assertFalse(u.lost)

    def test_only_one_keyframe(self):
        fe = _make_frontend()
        for _ in range(10):
            fe.update(make_raw_scan(3.0, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        self.assertEqual(len(fe.keyframes), 1)


class TestMoving(unittest.TestCase):
    def test_tracks_a_straight_run(self):
        """既知の速度で進む間、推定した移動量が真の移動量に一致する。"""
        motion = ExternalTwistModel(lambda: Twist2D(0.2, 0.0, 0.0))
        fe = _make_frontend(motion=motion, kf_dist=0.05)
        for i in range(25):
            u = fe.update(make_raw_scan(3.0 + 0.02 * i, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        self.assertFalse(u.lost)
        self.assertAlmostEqual(fe.pose.x, 0.02 * 24, delta=0.02)
        self.assertAlmostEqual(fe.pose.y, 0.0, delta=0.02)
        self.assertGreater(len(fe.keyframes), 3)
        self.assertEqual(len(fe.trajectory), len(fe.keyframes))
        self.assertGreater(int(fe.grid.wall_mask().sum()), 100)

    def test_tracks_rotation(self):
        motion = ExternalTwistModel(lambda: Twist2D(0.0, 0.0, math.radians(20.0)))
        fe = _make_frontend(motion=motion, kf_yaw=math.radians(2.0))
        for i in range(20):
            fe.update(make_raw_scan(3.0, 2.0, math.radians(2.0 * i), segs=ROOM,
                                    max_range=8.0), 0.1)
        self.assertAlmostEqual(math.degrees(fe.pose.yaw), 2.0 * 19, delta=1.0)


class TestLost(unittest.TestCase):
    def _drive(self, fe, n=15):
        for i in range(n):
            fe.update(make_raw_scan(3.0 + 0.01 * i, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)

    def test_unrelated_scan_is_lost(self):
        motion = ExternalTwistModel(lambda: Twist2D(0.1, 0.0, 0.0))
        fe = _make_frontend(motion=motion, kf_dist=0.02)
        self._drive(fe)
        weird = [(0.0, 0.0, 1.0, 3.0), (1.0, 3.0, -2.0, 1.0)]
        u = fe.update(make_raw_scan(3.0, 2.0, 0.0, segs=weird, max_range=8.0), 0.1)
        self.assertTrue(u.lost)

    def test_lost_scan_does_not_grow_the_map(self):
        motion = ExternalTwistModel(lambda: Twist2D(0.1, 0.0, 0.0))
        fe = _make_frontend(motion=motion, kf_dist=0.02)
        self._drive(fe)
        before = fe.grid.hits.copy()
        weird = [(0.0, 0.0, 1.0, 3.0)]
        fe.update(make_raw_scan(3.0, 2.0, 0.0, segs=weird, max_range=8.0), 0.1)
        self.assertTrue(np.array_equal(before, fe.grid.hits))

    def test_scan_without_matchable_points_is_lost_and_not_baked(self):
        """地図があるのに合わせる点が1つも無い周は、見失い扱いにして地図へ焼かない
        （以前は matched=False のまま lost=False で、推測航法の姿勢のキーフレームが増えた）。"""
        motion = ExternalTwistModel(lambda: Twist2D(0.1, 0.0, 0.0))
        fe = _make_frontend(motion=motion, kf_dist=0.02)
        self._drive(fe)
        n_kf, before = len(fe.keyframes), fe.grid.hits.copy()
        raw = make_raw_scan(3.0, 2.0, 0.0, segs=ROOM, max_range=8.0)
        raw = RawScan(raw.angles, raw.ranges, np.zeros(len(raw.ranges), dtype=bool),
                      np.ones(len(raw.ranges), dtype=bool), raw.t_point_ns)
        u = fe.update(raw, 0.1)
        self.assertFalse(u.matched)
        self.assertTrue(u.lost)
        self.assertEqual(len(fe.keyframes), n_kf)
        self.assertTrue(np.array_equal(before, fe.grid.hits))

    def test_mapping_restarts_after_a_long_loss(self):
        """見失い続けたら局所地図を作り直して走り続ける（永久に止まらない）。"""
        motion = ExternalTwistModel(lambda: Twist2D(0.1, 0.0, 0.0))
        fe = _make_frontend(motion=motion, kf_dist=0.02, restart_after=5)
        self._drive(fe)
        weird = [(0.0, 0.0, 1.0, 3.0), (1.0, 3.0, -2.0, 1.0)]
        for _ in range(8):
            fe.update(make_raw_scan(3.0, 2.0, 0.0, segs=weird, max_range=8.0), 0.1)
        self.assertGreaterEqual(fe.restarts, 1)
        # 作り直した後は、新しい環境に対して見失っていない
        u = fe.update(make_raw_scan(3.0, 2.0, 0.0, segs=weird, max_range=8.0), 0.1)
        self.assertFalse(u.lost)

    def test_jump_is_recovered_by_wide_search(self):
        """予測が大きく外れても、総当たりで探し直して復帰する。"""
        motion = ExternalTwistModel(lambda: Twist2D(0.0, 0.0, 0.0))
        fe = _make_frontend(motion=motion, kf_dist=0.02)
        self._drive(fe, 20)
        fe.pose = Pose2D(fe.pose.x + 0.25, fe.pose.y - 0.2, fe.pose.yaw)   # 瞬間移動させる
        for _ in range(4):
            u = fe.update(make_raw_scan(3.19, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        self.assertFalse(u.lost)
        self.assertAlmostEqual(fe.pose.x, 0.19, delta=0.05)
        self.assertAlmostEqual(fe.pose.y, 0.0, delta=0.05)


def _relocalize_single_stage(fe: Frontend, field_, hx, hy, center: Pose2D):
    """`Frontend._relocalize()`の粗→中→細（Issue #17）にする前の1段総当たり。

    等価性テスト専用のリファレンス実装（削除・移動しないこと）。
    """
    from slam2d.core.register import register, search
    cfg = fe.config
    sr = search(field_, hx, hy, center, trans=cfg.reloc_trans, rot=cfg.reloc_rot,
               trans_step=cfg.reloc_trans_step, rot_step=cfg.reloc_rot_step)
    if sr.score <= 0.0:
        return None
    if sr.second >= cfg.reloc_ambiguity * sr.score:
        return None
    return register(field_, hx, hy, sr.pose, config=cfg.register)


class TestRelocalizeCoarseToFine(unittest.TestCase):
    """Issue #17: `_relocalize()`を粗→中→細の3段にした変更の安全性。

    **精度は落とさず、速くなっている**ことを、凍結した部屋の地図に対して
    複数の見失い姿勢（真の姿勢から±0.35m・±12°ずらした初期値）から探し直し、
    旧・単段総当たり版と比べて確認する。1段版が失敗する（`None`を返す）
    ケースで3段版が成功するのは許容する（探索範囲・曖昧さ判定は同じで、
    段を分けたぶん実質的な刻みが細かくなる場面があるため）。逆に**1段版が
    成功したのに3段版が失敗する、または位置誤差が明確に悪化するのは不可**。
    """

    def _frozen_grid(self) -> OccGrid:
        grid = OccGrid(resolution=0.05, size_m=10.0, min_hits=2, min_seen=2)
        for (x, y, yaw) in [(1.0, 1.0, 0.0), (3.0, 1.0, 0.3), (5.0, 1.0, 0.6),
                            (5.0, 3.0, 1.2), (3.0, 3.0, 2.0), (1.0, 3.0, 2.8),
                            (1.5, 2.0, 1.5), (4.0, 2.0, -0.5)]:
            grid.integrate(make_room_points(x, y, yaw, segs=ROOM), Pose2D(x, y, yaw))
        grid.freeze()
        return grid

    def test_matches_or_improves_on_single_stage_search(self):
        grid = self._frozen_grid()
        rng = np.random.default_rng(0)
        true_poses = [(2.0, 1.5, 0.2), (4.5, 1.5, 1.0), (2.5, 3.3, 2.5),
                     (1.2, 2.5, -1.0), (4.0, 2.8, 0.7)]

        both_recovered_err = []
        old_only = 0
        for (tx, ty, tyaw) in true_poses:
            pts = make_room_points(tx, ty, tyaw, segs=ROOM, noise_sigma=0.01, rng=rng)
            for _ in range(3):
                center = Pose2D(tx + rng.uniform(-0.35, 0.35), ty + rng.uniform(-0.35, 0.35),
                               tyaw + rng.uniform(-math.radians(12), math.radians(12)))
                fe = _make_frontend()
                fe.grid = grid
                field_ = fe._field(center)

                old = _relocalize_single_stage(fe, field_, pts.x, pts.y, center)
                new = fe._relocalize(field_, pts.x, pts.y, center)

                if old is not None and new is None:
                    old_only += 1
                if old is not None and new is not None:
                    old_err = math.hypot(old.pose.x - tx, old.pose.y - ty)
                    new_err = math.hypot(new.pose.x - tx, new.pose.y - ty)
                    both_recovered_err.append((old_err, new_err))

        self.assertEqual(old_only, 0,
                         "3段探索が、1段総当たりでは復帰できていたケースを落とした")
        for old_err, new_err in both_recovered_err:
            # 位置合わせ結果が違う局所解に収束しても数mm差までは許容する
            self.assertLess(new_err, max(old_err * 1.5, old_err + 0.01),
                            f"old={old_err:.4f}m new={new_err:.4f}m")


class TestFrozenMap(unittest.TestCase):
    def test_frozen_map_is_not_modified_and_tracking_continues(self):
        motion = ExternalTwistModel(lambda: Twist2D(0.2, 0.0, 0.0))
        fe = _make_frontend(motion=motion, kf_dist=0.05)
        for i in range(20):
            fe.update(make_raw_scan(3.0 + 0.02 * i, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        fe.grid.freeze()
        hits = fe.grid.hits.copy()
        n_kf = len(fe.keyframes)
        for i in range(20, 40):
            u = fe.update(make_raw_scan(3.0 + 0.02 * i, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        self.assertFalse(u.lost)
        self.assertTrue(np.array_equal(hits, fe.grid.hits))
        self.assertEqual(len(fe.keyframes), n_kf)       # 凍結後はキーフレームも増えない
        self.assertAlmostEqual(fe.pose.x, 0.02 * 39, delta=0.03)


def _frozen_tracker(**config_kwargs) -> Frontend:
    """ROOM を20周期ぶん作って凍結した、+x へ 0.2m/s で進む追跡器。"""
    motion = ExternalTwistModel(lambda: Twist2D(0.2, 0.0, 0.0))
    fe = _make_frontend(motion=motion, kf_dist=0.05, **config_kwargs)
    for i in range(20):
        fe.update(make_raw_scan(3.0 + 0.02 * i, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
    fe.grid.freeze()
    return fe


#: 上の壁の代わりに、その 0.4m 外側の壁（低い壁越しに見えた隣の部屋）が見えている
GHOST_ROOM = [s for s in ROOM if s != (6.0, 4.0, 0.0, 4.0)] + [(6.0, 4.4, 0.0, 4.4)]


class TestBehindWall(unittest.TestCase):
    def test_clean_scan_keeps_almost_all_points(self):
        fe = _frozen_tracker()
        for i in range(20, 30):
            u = fe.update(make_raw_scan(3.0 + 0.02 * i, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        self.assertFalse(u.lost)
        self.assertLess(fe.behind_ratio, 0.03)

    def test_points_seen_over_the_wall_are_dropped(self):
        fe = _frozen_tracker()
        for i in range(20, 30):
            u = fe.update(make_raw_scan(3.0 + 0.02 * i, 2.0, 0.0, segs=GHOST_ROOM, max_range=8.0), 0.1)
        self.assertFalse(u.lost)
        self.assertGreater(fe.behind_ratio, 0.2)
        self.assertAlmostEqual(fe.pose.x, 0.02 * 29, delta=0.02)
        self.assertAlmostEqual(fe.pose.y, 0.0, delta=0.02)

    def test_too_many_dropped_points_disable_the_filter(self):
        # 真上（上の壁まで 2m）へ、壁の手前 1.9m の点と壁の向こう 2.4m の点
        hx, hy = np.array([0.0, 0.0]), np.array([1.9, 2.4])
        fe = _frozen_tracker(behind_max_ratio=0.6)
        self.assertEqual(fe._not_behind_wall(hx, hy, fe.pose).tolist(), [True, False])
        # 半分も外れるなら予測の方を疑い、全点を使う
        fe = _frozen_tracker(behind_max_ratio=0.4)
        self.assertEqual(fe._not_behind_wall(hx, hy, fe.pose).tolist(), [True, True])
        self.assertAlmostEqual(fe.behind_ratio, 0.5)

    def test_disabled_by_zero_margin(self):
        fe = _frozen_tracker(behind_margin=0.0)
        fe.update(make_raw_scan(3.0 + 0.02 * 20, 2.0, 0.0, segs=GHOST_ROOM, max_range=8.0), 0.1)
        self.assertEqual(fe.behind_ratio, 0.0)


class TestBehindWallQuery(unittest.TestCase):
    """`behind_wall`（障害物の検出が使う）: 凍結地図の壁＋`behind_margin` より遠い点だけ True。"""

    def test_points_beyond_the_wall(self):
        fe = _frozen_tracker()
        # 上の壁（車から 2m）の手前 1.5m・壁の上 2.0m・壁の向こう 2.6m、右の壁の向こう
        hx = np.array([0.0, 0.0, 0.0, 3.5])
        hy = np.array([1.5, 2.0, 2.6, 0.0])
        self.assertEqual(fe.behind_wall(hx, hy, fe.pose).tolist(), [False, False, True, True])

    def test_nothing_while_mapping_or_disabled(self):
        fe = _make_frontend()
        self.assertFalse(fe.behind_wall(np.array([0.0]), np.array([9.0]), fe.pose).any())
        fe = _frozen_tracker(behind_margin=0.0)
        self.assertFalse(fe.behind_wall(np.array([0.0]), np.array([2.6]), fe.pose).any())


#: 地図を作った後に、上の壁から 0.3m の所へ置いた箱（地図に無い物）
BOX = [(3.2, 3.4, 4.4, 3.4), (4.4, 3.4, 4.4, 3.7), (4.4, 3.7, 3.2, 3.7), (3.2, 3.7, 3.2, 3.4)]


class TestUnmappedObject(unittest.TestCase):
    """凍結地図の壁より手前の点（地図に無い物）は位置合わせに使わない（`front_margin`）。

    2026-11-06 `surge_20261106_024246`: 通路の壁の近くに置いた障害物の点が 0.5m 以内の壁へ対応付けられ、
    残差が `max_rms` を超えて見失い → 推測航法になった。外さないと姿勢も通路の向きへ引っ張られる。"""

    def test_points_on_an_unmapped_box_are_dropped(self):
        fe = _frozen_tracker()
        for i in range(20, 30):
            u = fe.update(make_raw_scan(3.0 + 0.02 * i, 2.0, 0.0, segs=ROOM + BOX, max_range=8.0), 0.1)
            self.assertFalse(u.lost)
        self.assertGreater(fe.front_ratio, 0.05)
        self.assertLess(fe.last.rms, 0.03)
        self.assertAlmostEqual(fe.pose.x, 0.02 * 29, delta=0.02)
        self.assertAlmostEqual(fe.pose.y, 0.0, delta=0.02)

    def test_clean_scan_drops_nothing(self):
        fe = _frozen_tracker()
        fe.update(make_raw_scan(3.0 + 0.02 * 20, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        self.assertLess(fe.front_ratio, 0.01)

    def test_disabled_by_zero_margin(self):
        fe = _frozen_tracker(front_margin=0.0)
        fe.update(make_raw_scan(3.0 + 0.02 * 20, 2.0, 0.0, segs=ROOM + BOX, max_range=8.0), 0.1)
        self.assertEqual(fe.front_ratio, 0.0)


#: 車の両脇 0.3m を、地図に無い長い物（並走する他車）が塞ぐ
SIDE_CARS = [(2.0, 2.3, 5.5, 2.3), (2.0, 1.7, 5.5, 1.7)]


class TestHeavilyOccluded(unittest.TestCase):
    """★ 点群の半分以上が地図に無い物で遮られても、外した残りで追い続ける（`behind_max_ratio`）。

    以前は外した割合が 5 割を超えると無条件に全点へ戻し、他車の点で残差が膨らんで見失っていた
    （2026-11-08 `surge_20261108_023048`: 41% → 52% の周期に一致度 1.00 → 0.65 → 0.23）。"""

    def test_side_cars_do_not_make_it_lost(self):
        fe = _frozen_tracker()
        for i in range(20, 35):
            u = fe.update(make_raw_scan(3.0 + 0.02 * i, 2.0, 0.0, segs=ROOM + SIDE_CARS, max_range=8.0), 0.1)
            self.assertFalse(u.lost, i)
        self.assertGreater(fe.front_ratio, 0.5)
        self.assertGreater(fe.filter_doubts, 0)
        self.assertAlmostEqual(fe.pose.x, 0.02 * 34, delta=0.02)
        self.assertAlmostEqual(fe.pose.y, 0.0, delta=0.02)
        self.assertGreater(fe.wall_hits, 20)


class TestApplyCorrection(unittest.TestCase):
    def test_correction_moves_map_trajectory_and_pose(self):
        motion = ExternalTwistModel(lambda: Twist2D(0.2, 0.0, 0.0))
        fe = _make_frontend(motion=motion, kf_dist=0.05)
        for i in range(20):
            fe.update(make_raw_scan(3.0 + 0.02 * i, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        old_grid = fe.grid
        old_pose = fe.pose
        last_kf = fe.keyframes[-1].pose
        shift = Pose2D(0.5, 0.25, 0.0)
        poses = [compose(shift, k.pose) for k in fe.keyframes]
        fe.apply_correction(poses)
        self.assertIsNot(fe.grid, old_grid)
        self.assertGreater(fe.grid.seq, old_grid.seq)
        self.assertEqual(len(fe.trajectory), len(poses))
        self.assertAlmostEqual(fe.trajectory[-1].x, poses[-1].x, places=6)
        # 今の姿勢も同じだけ動く（最後のキーフレームとの相対関係は保たれる）
        self.assertAlmostEqual(fe.pose.x - old_pose.x, 0.5, delta=1e-6)
        self.assertAlmostEqual(fe.pose.y - old_pose.y, 0.25, delta=1e-6)
        self.assertAlmostEqual(fe.pose.x - poses[-1].x, old_pose.x - last_kf.x, delta=1e-6)
        self.assertGreater(int(fe.grid.wall_mask().sum()), 100)

    def test_rejects_mismatched_length(self):
        fe = _make_frontend()
        fe.update(make_raw_scan(3.0, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        with self.assertRaises(ValueError):
            fe.apply_correction([])


NS = 1_000_000_000


def _timed_scan(x: float, t_ns: int, *, drop: slice | None = None) -> RawScan:
    """`t_ns` に終わる 0.1s の1周。点ごとに時刻を振る。`drop` のセクタは欠測（無効・時刻 0）。"""
    raw = make_raw_scan(3.0 + x, 2.0, 0.0, segs=ROOM, max_range=8.0)
    tp = (t_ns - NS // 10 + np.arange(360) * (NS // 10 // 360)).astype(np.int64)
    valid = raw.valid.copy()
    if drop is not None:
        valid[drop] = False
        tp[drop] = 0
    return RawScan(raw.angles, raw.ranges, valid, raw.saturated, tp)


class TestTwistHistory(unittest.TestCase):
    """`add_twist()` で履歴を入れたとき、点ごとの脱スキュー（`deskew_traj`）が使われる。"""

    def _run(self, drop: slice | None) -> tuple[int, Frontend]:
        tw = Twist2D(0.2, 0.0, 0.0)
        fe = _make_frontend(motion=ExternalTwistModel(lambda: tw), kf_dist=0.05)
        t = NS
        with mock.patch.object(frontend_mod, "deskew_traj",
                               wraps=frontend_mod.deskew_traj) as traj:
            for i in range(20):
                for k in range(1, 11):
                    fe.add_twist(t - NS // 10 + k * NS // 100, tw)
                fe.update(_timed_scan(0.02 * i, t, drop=drop), 0.1)
                t += NS // 10
            return traj.call_count, fe

    def test_per_point_deskew_is_used(self):
        n, fe = self._run(None)
        self.assertEqual(n, 20)
        self.assertAlmostEqual(fe.pose.x, 0.02 * 19, delta=0.03)

    def test_a_missing_sector_does_not_disable_it(self):
        """欠けたセクタの点は時刻 0 で届く。1つ欠けただけで全周の脱スキューを諦めない。"""
        n, fe = self._run(slice(30, 60))
        self.assertEqual(n, 20)
        self.assertAlmostEqual(fe.pose.x, 0.02 * 19, delta=0.03)


class TestEmptyCycleAndNonFinite(unittest.TestCase):
    def test_all_invalid_cycle_does_not_double_count_dead_reckoning(self):
        """全点無効の周は姿勢を進めない（次の周が2周期ぶんを返すため）。"""
        tw = Twist2D(1.0, 0.0, 0.0)
        fe = _make_frontend(motion=ExternalTwistModel(lambda: tw), kf_dist=0.05)
        t = NS
        for i in range(6):
            for k in range(1, 11):
                fe.add_twist(t - NS // 10 + k * NS // 100, tw)
            raw = _timed_scan(0.1 * i, t)
            if i == 4:
                raw = RawScan(raw.angles, raw.ranges, np.zeros(360, dtype=bool),
                              raw.saturated, np.zeros(360, dtype=np.int64))
                before = fe.pose.x
                fe.update(raw, 0.1)
                self.assertAlmostEqual(fe.pose.x, before, places=6)
            else:
                fe.update(raw, 0.1)
            t += NS // 10
        # 空の周の後、2周期ぶん(0.2m)だけ進む。二重に積むと0.3m以上に飛ぶ
        self.assertAlmostEqual(fe.pose.x, 0.5, delta=0.06)

    def test_non_finite_twist_is_ignored(self):
        fe = _make_frontend()
        fe.add_twist(NS, Twist2D(float("nan"), 0.0, 0.0))
        fe.add_twist(NS + 1000, Twist2D(1.0, 0.0, float("inf")))
        self.assertEqual(len(fe.twists), 0)
        fe.update(make_raw_scan(3.0, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        self.assertTrue(all(math.isfinite(v) for v in (fe.pose.x, fe.pose.y, fe.pose.yaw)))


class TestRecoveryDoesNotTeach(unittest.TestCase):
    def test_bias_is_not_learned_from_the_jump_back(self):
        """見失いから戻る周期の姿勢の差（溜まったずれ）を、1周期ぶんの回頭として学習しない。"""
        bias = GyroBiasEstimator()
        motion = ExternalTwistModel(lambda: Twist2D(0.2, 0.0, 0.0), bias_estimator=bias)
        fe = _make_frontend(motion=motion, kf_dist=0.05)
        for i in range(20):
            fe.update(make_raw_scan(3.0 + 0.02 * i, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        fe.grid.freeze()
        for i in range(20, 25):
            fe.update(make_raw_scan(3.0 + 0.02 * i, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        before = bias.bias
        # 見失っている間に 20cm・10° ずれた、という状態から探し直しで戻る
        fe.lost_streak = fe.config.reloc_after
        relocs = fe.relocs
        fe.pose = Pose2D(fe.pose.x + 0.2, fe.pose.y, fe.pose.yaw + math.radians(10.0))
        u = fe.update(make_raw_scan(3.0 + 0.02 * 25, 2.0, 0.0, segs=ROOM, max_range=8.0), 0.1)
        self.assertFalse(u.lost)
        self.assertEqual(fe.relocs, relocs + 1)
        self.assertAlmostEqual(math.degrees(fe.pose.yaw), 0.0, delta=0.5)
        self.assertEqual(bias.bias, before)
        # 次の周期からは学習に戻る（止めたままにしない）
        self.assertEqual(fe.lost_streak, 0)


class TestBehindWallRays(unittest.TestCase):
    def test_bucketed_rays_match_full_length_rays(self):
        """レイを距離の順に束ねて撃っても、全点を最遠点まで撃つのと判定は同じ。"""
        fe = _frozen_tracker(behind_max_ratio=1.0)
        raw = make_raw_scan(3.4, 2.0, 0.3, segs=GHOST_ROOM, max_range=8.0)
        ang, r = raw.angles[raw.valid], raw.ranges[raw.valid]
        hx, hy = r * np.cos(ang), r * np.sin(ang)
        pose = Pose2D(0.4, 0.0, 0.3)
        got = fe._not_behind_wall(hx, hy, pose)
        with mock.patch.object(frontend_mod, "_BEHIND_BUCKETS", 1):
            want = fe._not_behind_wall(hx, hy, pose)
        self.assertTrue(np.array_equal(got, want))
        self.assertGreater(int((~got).sum()), 10)       # 壁の向こうの点を実際に外している


class TestCorrectedDelta(unittest.TestCase):
    def test_applies_learned_bias_and_scale(self):
        bias, scale = GyroBiasEstimator(), SpeedScaleEstimator()
        bias.bias, scale.scale = 0.1, 1.1
        tw = Twist2D(1.0, 0.0, 0.1)
        fe = _make_frontend(motion=ExternalTwistModel(lambda: tw, bias_estimator=bias,
                                                      scale_estimator=scale))
        t0 = NS
        for k in range(0, 31):
            fe.add_twist(t0 + k * NS // 100, tw)
        # 読みのヨーレートは 0.1 でゼロ点も 0.1 → 補正後は直進、前進は 1.1 倍
        d = fe.corrected_delta(t0 + NS // 10, t0 + 2 * NS // 10)
        self.assertAlmostEqual(d.x, 0.11, delta=1e-6)
        self.assertAlmostEqual(d.y, 0.0, delta=1e-6)
        self.assertAlmostEqual(d.yaw, 0.0, delta=1e-9)
        # 補正前の履歴は曲がる
        raw = fe.twists.delta(t0 + NS // 10, t0 + 2 * NS // 10)
        self.assertAlmostEqual(raw.yaw, 0.01, delta=1e-6)


class TestLoadMapDropsCaches(unittest.TestCase):
    def test_open_mask_of_the_old_map_is_not_reused(self):
        """★ `load_map` は地図から作ったキャッシュを全部捨てる。`seq` は格子ごとの数なので、
        別の格子が同じ `seq` だと前の地図の「空きと確定した所」のマスクを使い続けていた。"""
        fe = _frozen_tracker()
        fe.update(make_raw_scan(3.0 + 0.02 * 20, 2.0, 0.0, segs=ROOM + BOX, max_range=8.0), 0.1)
        self.assertIsNotNone(fe._open_mask)
        other = OccGrid(resolution=0.025, size_m=10.0, origin=(-2.0, -2.0))
        other.seq = fe.grid.seq
        other.freeze()
        fe.load_map(other)
        self.assertIsNone(fe._open_mask)
        self.assertIsNone(fe._behind_mask)
        self.assertIsNone(fe._frozen_field)


class TestTimeGoesBack(unittest.TestCase):
    """時計が付け直されて時刻が大きく戻ったとき、twist の履歴を捨てて入れ直せる。
    （少し戻った周を後ろへ戻す予測は、姿勢が点群の時刻のものなので正しい。`Frontend._advance_time`）"""

    def _tracker(self):
        tw = Twist2D(1.0, 0.0, 0.0)
        fe = _make_frontend(motion=ExternalTwistModel(lambda: tw), kf_dist=0.05)
        t = NS
        for i in range(5):
            for k in range(1, 11):
                fe.add_twist(t - NS // 10 + k * NS // 100, tw)
            fe.update(_timed_scan(0.1 * i, t), 0.1)
            t += NS // 10
        return fe, t - NS // 10

    def test_clock_reset_clears_the_twist_history(self):
        """時刻が大きく戻ったら履歴を捨てる。捨てないと、新しい時刻のサンプルが二度と入らない。"""
        fe, _ = self._tracker()
        n = len(fe.twists)
        self.assertGreater(n, 2)
        fe.add_twist(NS // 10, Twist2D(1.0, 0.0, 0.0))          # 最後のサンプル（約1.4s）から1s以上戻る
        self.assertEqual(list(fe.twists.t), [NS // 10])
        self.assertEqual(fe._t_ref, 0)

    def test_reset_time_keeps_pose_and_map(self):
        fe, _ = self._tracker()
        pose, kfs = fe.pose, len(fe.keyframes)
        fe.reset_time()
        self.assertEqual(len(fe.twists), 0)
        self.assertEqual(fe._t_ref, 0)
        self.assertEqual(fe.pose, pose)
        self.assertEqual(len(fe.keyframes), kfs)


if __name__ == "__main__":
    unittest.main()
