"""`raspi/auto/slam2d_raceline.py`（slam2d版レーシングライン）の統合テスト。

`slam2d`のFrontendが実際にraspi側の型
（`Scan`/`VehicleState`）を受け取って動くこと、既存の`raspi/nav/`（経路生成・
追従・障害物検出）がダックタイピングでそのまま動くことを確認する。
"""

import math
import tempfile
import unittest
from pathlib import Path


import numpy as np

from raspi.auto import mapstore
from raspi.auto.registry import PLANNERS, make_planner
from raspi.auto.slam2d_raceline import (BUILD, DONE, EXPLORE, LOCATE, LOCATED, RACE,
                                        Slam2dRaceLine, forward_traj)
from raspi.msgs import VehicleState
from raspi.nav.grid import unpack_trinary
from raspi.tests.test_nav import ROOM, make_room_scan
from slam2d.core.grid import OccGrid
from slam2d.core.types import Pose2D, Twist2D
from slam2d.tests.helpers import make_room_points


def vs(speed=0.0, yaw_rate=0.0) -> VehicleState:
    return VehicleState(speed=speed, yaw_rate=yaw_rate, steer_actual=0.0)


#: 部屋の中を1周する合成軌道（中心 (4.0, 2.0)・半径 1.2m。中の板を避け、壁から 0.8m 以上）
_LAP_R = 1.2
_LAP_SPEED = 0.3
_LAP_START = (4.0, 0.8, 0.0)


def drive_one_lap_and_build(p: Slam2dRaceLine, params: dict, *, steps: int = 265,
                            dt: float = 0.1):
    """EXPLORE で1周強走って地図を確定し、BUILD が終わるまで回す。最後の `AutoState` を返す。

    車は**進む向きを向いて**走る（`forward_traj` は車の向きに前へ進んだ点だけを残す。
    以前の軌道は向きが 90° ずれていて真横に進んでおり、全点が落ちて BUILD が必ず失敗していた）。
    レーシングラインはワーカーで引くので、計算が終わるのを待ってから次の `plan()` を呼ぶ。
    """
    w = _LAP_SPEED / _LAP_R
    x0, y0, _ = _LAP_START
    for i in range(steps):
        a = w * i * dt
        pose = (x0 + _LAP_R * math.sin(a), y0 + _LAP_R * (1.0 - math.cos(a)), a)
        p.plan(make_room_scan(*pose, segs=ROOM), vs(speed=_LAP_SPEED, yaw_rate=w), params, dt)
    a = w * (steps - 1) * dt
    stop = (x0 + _LAP_R * math.sin(a), y0 + _LAP_R * (1.0 - math.cos(a)), a)
    p.request_freeze()
    st = p.plan(make_room_scan(*stop, segs=ROOM), vs(), params, dt)
    while p._freeze_iter is not None:          # 地図の確定は数周期に分かれて進む
        st = p.plan(make_room_scan(*stop, segs=ROOM), vs(), params, dt)
    for _ in range(10):
        if st.phase != BUILD:
            break
        if p._build_job is not None:
            p._build_job.result(timeout=60)
        st = p.plan(make_room_scan(*stop, segs=ROOM), vs(), params, dt)
    return st


class TestSlam2dRaceLineStateMachine(unittest.TestCase):
    def setUp(self):
        # BUILD完了で`_auto_save_map()`が実際の`saved_maps/`へ書き込まないよう、
        # このクラスの全テストで一時ディレクトリへ差し替える
        self._td = tempfile.TemporaryDirectory()
        self._orig_maps_dir = mapstore.MAPS_DIR
        mapstore.MAPS_DIR = Path(self._td.name) / "saved_maps"

        self.p = Slam2dRaceLine()
        self.params = Slam2dRaceLine.merged({})

    def tearDown(self):
        mapstore.MAPS_DIR = self._orig_maps_dir
        self._td.cleanup()

    def drive(self, n=10, dt=0.1, *, move=0.0, segs=ROOM):
        out = None
        for i in range(n):
            pose = (3.0 + move * i, 2.0, 0.0)
            out = self.p.plan(make_room_scan(*pose, segs=segs), vs(speed=move / dt),
                              self.params, dt)
        return out

    def test_registered(self):
        self.assertIn(Slam2dRaceLine.id, PLANNERS)
        self.assertIsInstance(make_planner("slam2d_raceline"), Slam2dRaceLine)

    def test_starts_in_explore(self):
        self.assertEqual(self.p.phase, EXPLORE)

    def test_without_vehicle_state_it_does_not_run(self):
        st = self.p.plan(make_room_scan(3.0, 2.0, 0.0), None, self.params, 0.1)
        self.assertFalse(st.ready)
        self.assertIn("車両状態", st.reason)

    def test_explore_delegates_to_follow_the_gap(self):
        st = self.drive(6, move=0.02)
        self.assertEqual(st.phase, EXPLORE)
        self.assertIn("地図作成", st.reason)
        self.assertNotEqual((st.gap_start_deg, st.gap_end_deg), (0.0, 0.0))

    def test_manual_explore_does_not_drive_and_still_maps(self):
        """自動運転に入っていない EXPLORE は人のラジコンでの地図作成（指令を出さない）。"""
        self.p.set_engaged(False)
        st = self.drive(30, move=0.02)
        self.assertEqual(st.phase, EXPLORE)
        self.assertFalse(st.ready)
        self.assertEqual((st.gap_start_deg, st.gap_end_deg), (0.0, 0.0))
        self.assertIn("手動で地図作成", st.reason)
        self.assertGreater(len(self.p.slam.trajectory), 3)

    def test_manual_freeze_from_manual_explore_moves_to_build(self):
        self.p.set_engaged(False)
        self.drive(30, move=0.02)
        self.p.request_freeze()
        st = self.drive(1)
        self.assertEqual(st.phase, BUILD)

    def test_steering_while_stopped_warns(self):
        self.p.set_engaged(False)
        st = None
        for i in range(40):
            v = VehicleState(speed=0.0, yaw_rate=0.0, steer_actual=0.3 * (i % 2))
            st = self.p.plan(make_room_scan(3.0, 2.0, 0.0), v, self.params, 0.1)
        self.assertIn("据え切り", st.reason)

    def test_disengage_during_explore_keeps_the_map(self):
        self.drive(30, move=0.02)
        n = len(self.p.slam.trajectory)
        self.assertGreater(n, 3)
        self.p.on_disengage()
        self.assertEqual(self.p.phase, EXPLORE)
        self.assertEqual(len(self.p.slam.trajectory), n)

    def test_disengage_outside_explore_resets(self):
        self.drive(30, move=0.02)
        self.p.phase = DONE
        self.p.on_disengage()
        self.assertEqual(self.p.phase, EXPLORE)
        self.assertEqual(len(self.p.slam.trajectory), 0)

    def test_map_grows_while_moving(self):
        """動きながら食わせると地図（占有格子）が育つ。"""
        self.drive(30, move=0.02)
        self.assertGreater(int(self.p.slam.grid.wall_mask().sum()), 0)

    def test_lap_progress_accumulates(self):
        """円弧状に回頭させると`lap_progress`（累積回頭÷360°）が増える。"""
        dt = 0.1
        yaw_rate = math.radians(36.0)   # 1周10秒相当
        out = None
        yaw = 0.0
        for i in range(20):
            yaw += yaw_rate * dt
            out = self.p.plan(make_room_scan(3.0, 2.0, yaw), vs(speed=0.05, yaw_rate=yaw_rate),
                              self.params, dt)
        self.assertGreater(out.lap_progress, 0.0)

    def test_reset_clears_phase_and_map(self):
        self.drive(10, move=0.02)
        self.p.reset()
        self.assertEqual(self.p.phase, EXPLORE)
        self.assertEqual(self.p.laps, 0)
        self.assertIsNone(self.p.path)

    def test_clear_bumps_grid_seq_monotonically(self):
        """「地図を削除」で新しい(空の)地図のseqが前より必ず大きいこと。

        seqが0に戻ると、GUI側の「古い版で新しい版を上書きしない」ガード
        （`gui/src/ws/map.ts`）に新しい地図が弾かれ、削除前の地図が
        画面に残り続ける不具合になる（実車で確認済み）。
        """
        self.drive(20, move=0.02)
        seq_before = self.p.slam.grid.seq
        self.p.request_clear()
        self.assertGreater(self.p.slam.grid.seq, seq_before)

    def test_snapshot_returns_a_map(self):
        self.drive(5, move=0.02)
        snap = self.p.snapshot()
        self.assertIsNotNone(snap)
        self.assertGreater(len(snap.cells), 0)

    def test_manual_freeze_moves_to_build(self):
        """「地図を確定」は自動判定の逃げ道。押したら次の周期でBUILD。"""
        self.drive(14, move=0.02)
        self.p.request_freeze()
        st = self.drive(1)
        self.assertEqual(st.phase, BUILD)
        self.assertTrue(self.p.slam.grid.frozen)

    def test_freeze_flushes_loop_closures_and_deactivates_backend(self):
        """EXPLORE中に複数周回るとループ拘束が検出され、`request_freeze()`で
        `flush()`により反映される。凍結後は`Frontend`直結の追跡専用に切り替わる
        （`_slam2d_nav.py`のモジュールdocstring「ループ閉じを使う」参照）。

        円軌道は`speed`(前進方向)と`yaw_rate`が実際の移動方向と整合する正しい
        unicycle運動学（`x = cx - r(1-cos(wt))`, `y = cy + r*sin(wt)`,
        `yaw = wt + pi/2`）を使う——他のテストの`_drive_to_race()`等が使う式
        （`x`に`sin`、`y`に`1-cos`を当てる形）は進行方向と機体姿勢が90°
        ズレており、短い距離では影響が出ないが、複数周走らせるとFrontendが
        早期に見失い状態になり地図が育たなくなる（ループ閉じを検証できない）
        ことを実測で確認したため、ここでは使わない。
        """
        dt = 0.1
        speed = 0.3
        radius = 1.3   # ROOM(6x4m、中心(3,2))の壁に接触しない範囲
        cx, cy = 3.0, 2.0
        yaw_rate = speed / radius
        n_steps = 500   # 円周(2*pi*1.3m)を1.8周ぶん、min_index_gap(既定20)を十分超える
        for i in range(n_steps):
            t = i * dt
            yaw = yaw_rate * t + math.pi / 2
            x = cx - radius * (1 - math.cos(yaw_rate * t))
            y = cy + radius * math.sin(yaw_rate * t)
            self.p.plan(make_room_scan(x, y, yaw, segs=ROOM),
                       vs(speed=speed, yaw_rate=yaw_rate), self.params, dt)

        self.assertTrue(self.p.slam._backend_active)
        self.p.request_freeze()
        # 確定（ループ閉じの反映）は数周期に分けて進む。その間は指令を出さない
        cycles = 0
        while self.p.phase == EXPLORE and cycles < 200:
            st = self.p.plan(make_room_scan(cx, cy, math.pi / 2, segs=ROOM),
                             vs(speed=0.0, yaw_rate=0.0), self.params, dt)
            cycles += 1
            if self.p.phase == EXPLORE:
                self.assertFalse(st.ready)
        self.assertGreater(cycles, 1)
        self.assertEqual(self.p.phase, BUILD)

        self.assertFalse(self.p.slam._backend_active)
        self.assertGreater(self.p.slam.loop_closures, 0)

    def test_last_lap_runs_past_the_start_before_freezing(self):
        """最後の周回を検出しても、すぐには確定せず出発点を越えて走り足す
        （`LAP_OVERRUN_*`）。ループ拘束が増えるか上限の距離を走ったら確定する。
        中心線に使う最後の周は検出した位置で切る（走り足しは混ぜない）。"""
        from raspi.auto.slam2d_raceline import LAP_OVERRUN_MAX_M
        dt, speed, radius, cx, cy = 0.1, 0.3, 1.3, 3.0, 2.0
        w = speed / radius
        params = dict(self.params, explore_laps=1)
        detected_at = None
        for i in range(800):
            t = i * dt
            yaw = w * t + math.pi / 2
            x = cx - radius * (1 - math.cos(w * t))
            y = cy + radius * math.sin(w * t)
            self.p.plan(make_room_scan(x, y, yaw, segs=ROOM), vs(speed=speed, yaw_rate=w), params, dt)
            if detected_at is None and self.p._overrun is not None:
                detected_at = self.p.slam.distance
                lap_end = self.p._lap_idx[-1]
                self.assertEqual(self.p.phase, EXPLORE)
                self.assertEqual(self.p.laps, 1)
            if self.p._freeze_iter is not None or self.p.phase != EXPLORE:
                break
        self.assertIsNotNone(detected_at)
        self.assertIsNotNone(self.p._freeze_iter)
        self.assertLessEqual(self.p.slam.distance - detected_at, LAP_OVERRUN_MAX_M + 0.1)
        self.assertEqual(self.p._lap_idx[-1], lap_end)

    def test_manual_freeze_during_overrun_freezes_at_once(self):
        """走り足しの途中でも「地図を確定」は即時。周回は数え直さない。"""
        self.drive(14, move=0.02)
        self.p.laps = 1
        self.p._lap_idx.append(len(self.p.slam.trajectory))
        self.p._overrun = (self.p.slam.distance, self.p.slam.loop_closures)
        n = len(self.p._lap_idx)
        self.p.request_freeze()
        st = self.drive(1)
        self.assertEqual(st.phase, BUILD)
        self.assertEqual(self.p.laps, 1)
        self.assertEqual(len(self.p._lap_idx), n)
        self.assertIsNone(self.p._overrun)

    def test_build_brakes_and_reports_progress(self):
        self.drive(14, move=0.02)
        self.p.request_freeze()
        st = self.drive(1)
        self.assertFalse(st.ready)
        self.assertEqual(st.phase, BUILD)
        self.assertIn("経路", st.reason)

    def test_build_failure_does_not_raise(self):
        """経路を作れなくても例外を投げない（軌跡が短すぎる状態で確定させる）。"""
        self.drive(3)
        self.p.request_freeze()
        for _ in range(4):
            st = self.drive(1)
        self.assertFalse(st.ready)
        self.assertEqual(st.phase, BUILD)
        self.assertIn("作れなかった", st.reason)

    def test_full_state_machine_builds_saves_and_waits_in_done(self):
        """★ EXPLORE→BUILD→DONEまで通しで動き、地図が自動保存されること。

        BUILD完了後は**自動ではRACEへ進まず**`DONE`で待つ（バンビの指示、
        2026-09-03——地図内の好きな場所へ車を動かし直す間を作るため）。
        その間に地図が自動保存され、「レーシングライン走行」
        （`request_load()`）を押すと`LOCATE`へ進むことを確認する。

        `LOCATE`→`RACE`の自己位置復元の精度自体は`TestSlam2dRaceLineSavedMapLoad`
        （既知姿勢から構築した地図）で検証する——この合成円弧軌道はSLAM追跡の
        精度検証を意図したものではないため（十分な距離を動かして地図を
        育てるためだけの軌道）。
        """
        self.assertEqual(self.p.phase, EXPLORE)
        st = drive_one_lap_and_build(self.p, self.params)
        self.assertGreater(self.p.slam.lap_progress(), 0.9)
        self.assertEqual(st.phase, DONE, st.reason)
        self.assertIsNotNone(self.p.path)

        # 地図が自動保存されていること
        self.assertTrue(self.p._saved_map_name)
        self.assertIsNotNone(mapstore.load_map(self.p._saved_map_name))

        # 「レーシングライン走行」を押す＝`request_load()`でLOCATEへ進む
        self.p.request_load(self.p._saved_map_name)
        self.assertEqual(self.p.phase, LOCATE)


class TestObstacleBrakeAndMdFault(unittest.TestCase):
    """障害物で始めた制動を足元で解かない／駆動 MD が無応答のときの抑え（実機 2026-10-08）。"""

    def setUp(self):
        from raspi.msgs.types import AutoState
        from raspi.nav import obstacles as obs_mod
        from raspi.nav.raceline import RaceLine, curvature
        from raspi.proto.generated import packets

        self.AutoState, self.Obstacle, self.packets = AutoState, obs_mod.Obstacle, packets
        self.p = Slam2dRaceLine()
        self.params = Slam2dRaceLine.merged({"obstacle_avoid": 1})
        n = 200
        a = np.arange(n) * 2 * math.pi / n
        xy = np.column_stack([5.0 * np.cos(a), 5.0 * np.sin(a)])       # 半径5m・点間 約16cm
        self.path = RaceLine(xy=xy, v=np.full(n, 2.0), kappa=curvature(xy),
                             length=2 * math.pi * 5.0)
        self.p._dt = 0.1

    def _vs(self, speed, md=(17, 17, 49)):
        return VehicleState(speed=speed, armed=True, md_status=list(md))

    def test_obstacle_under_the_nose_still_blocks(self):
        """base_link の 20cm 先・横 5cm（`blocking` が飛ばす足元の帯）でも塞がれ扱いになる。"""
        self.p.obstacles.obs = [self.Obstacle(5.0 - 0.05, 0.20, 0.05, 5)]
        hit, dist = self.p._blocking(self.path, 0, self._vs(1.0), self.params)
        self.assertIsNotNone(hit)
        st = self.AutoState(target_speed=2.0)
        self.assertTrue(self.p._obstacle_response(st, hit, dist, self._vs(1.0), self.params,
                                                  self.path, 0))
        self.assertTrue(st.brake)
        self.assertEqual(st.target_speed, 0.0)

    def test_visible_points_decide_instead_of_the_fitted_circle(self):
        """重心と半径の円では当たるが、見えている点は車体から 10cm 以上離れている。"""
        xy = self.path.xy[1:4]
        pts = np.array([[5.0 - 0.20, 0.20], [5.0 - 0.21, 0.24], [5.0 - 0.22, 0.28]])
        self.assertGreater(self.p._clear_of(xy, self.Obstacle(4.90, 0.22, 0.12, 3, pts)), 0.05)
        self.assertLess(self.p._clear_of(xy, self.Obstacle(4.90, 0.22, 0.12, 3)), 0.0)

    def test_obstacle_beside_the_body_does_not_block(self):
        # 横 30cm（車体側面から 16cm）。障害物との余裕 0.10m なら塞がない
        self.p.obstacles.obs = [self.Obstacle(5.0 - 0.30, 0.20, 0.05, 5)]
        params = dict(self.params, avoid_margin=0.10)
        hit, _ = self.p._blocking(self.path, 0, self._vs(1.0), params)
        self.assertIsNone(hit)

    def test_obstacle_clearance_follows_only_the_obstacle_margin(self):
        """避ける経路の確かめ・最後の砦の合格線は障害物との余裕だけで決まる（壁の `avoid_clear` に依らない）。"""
        from raspi.auto import slam2d_raceline as mod
        for clear in (0.0, 0.05, 0.2):
            p = dict(self.params, avoid_margin=0.10, avoid_clear=clear)
            self.assertAlmostEqual(mod._obstacle_clear(p), 0.10 - mod._OT_CHECK_SLACK)
            self.assertAlmostEqual(mod._near_clear(p), min(mod._NEAR_CLEAR, 0.10 - mod._OT_CHECK_SLACK))
        # 余裕 0 なら触れる候補も通し、最後の砦もそれに合わせて下がる（自分の避ける経路で止まらない）
        p0 = dict(self.params, avoid_margin=0.0)
        self.assertLess(mod._obstacle_clear(p0), 0.0)
        self.assertLessEqual(mod._near_clear(p0), mod._obstacle_clear(p0))

    def test_blocking_band_uses_only_the_obstacle_margin(self):
        """線を塞ぐかの帯は障害物との余裕だけで決まり、壁からの余裕（`line_margin`）には依らない。"""
        self.p.obstacles.obs = [self.Obstacle(5.0 - 0.30, 0.20, 0.05, 5)]       # 側面から 16cm
        for lm in (0.0, 0.05, 0.3):
            near = dict(self.params, avoid_margin=0.20, line_margin=lm)
            far = dict(self.params, avoid_margin=0.10, line_margin=lm)
            self.assertIsNotNone(self.p._blocking(self.path, 0, self._vs(1.0), near)[0])
            self.assertIsNone(self.p._blocking(self.path, 0, self._vs(1.0), far)[0])

    def test_brake_is_held_when_detection_drops_out(self):
        o = self.Obstacle(5.0, 0.6, 0.05, 5)
        st = self.AutoState(target_speed=2.0)
        self.p._obstacle_response(st, o, 0.6, self._vs(1.5), self.params, self.path, 0)
        self.assertTrue(st.brake)
        st = self.AutoState(target_speed=2.0)                          # 次の周期: 検出が消えた
        self.assertTrue(self.p._obstacle_response(st, None, math.inf, self._vs(1.2), self.params,
                                                  self.path, 0))
        self.assertTrue(st.brake)
        st = self.AutoState(target_speed=2.0)                          # 止まったら解く
        self.assertFalse(self.p._obstacle_response(st, None, math.inf, self._vs(0.0), self.params,
                                                   self.path, 0))
        self.assertFalse(st.brake)

    def test_one_md_down_caps_speed_and_both_down_stops(self):
        run = self.packets.MDS_RUNNING
        st = self.AutoState(target_speed=2.5)
        note = self.p._md_fault(st, self._vs(2.0, (17, run, 49)), self.params)
        self.assertIn("右後輪", note)
        self.assertEqual(st.target_speed, self.params["md_fault_speed"])
        st = self.AutoState(target_speed=2.5)
        self.assertIsNone(self.p._md_fault(st, self._vs(2.0, (run, run, 49)), self.params))
        self.assertEqual(st.target_speed, 0.0)
        st = self.AutoState(target_speed=2.5)                          # 戻れば元どおり
        self.assertEqual(self.p._md_fault(st, self._vs(2.0), self.params), "")
        self.assertEqual(st.target_speed, 2.5)

    def test_steer_hold_stops_and_resumes(self):
        # io_node が舵の追従を待っている（`raspi/core/steer_guard.py`）。止める指令にして、戻れば元どおり
        st = self.AutoState(target_speed=2.5)
        vs = self._vs(1.0)
        vs.steer_hold = True
        self.assertIsNone(self.p._md_fault(st, vs, self.params))
        self.assertTrue(st.brake)
        self.assertEqual(st.target_speed, 0.0)
        self.assertIn("舵", st.reason)
        st = self.AutoState(target_speed=2.5)
        self.assertEqual(self.p._md_fault(st, self._vs(1.0), self.params), "")
        self.assertEqual(st.target_speed, 2.5)

    def test_one_md_down_too_long_stops(self):
        run = self.packets.MDS_RUNNING
        self.p._md_t = self.params["md_fault_s"]
        st = self.AutoState(target_speed=2.5)
        self.assertIsNone(self.p._md_fault(st, self._vs(2.0, (run, 17, 49)), self.params))
        self.assertTrue(st.brake)

    def test_unreported_md_status_is_not_a_fault(self):
        st = self.AutoState(target_speed=2.5)
        self.assertEqual(self.p._md_fault(st, self._vs(2.0, (0, 0, 0)), self.params), "")

    def test_drive_undervoltage_that_lasts_stops_until_reengaged(self):
        """駆動電池の電圧低下の警告が `batt_low_s` 続いたら止まり、警告が消えても走り出さない（2026-10-26
        `surge_20261026_104056`: 警告から 6.7 秒全開で走り、MD が落ちて舵が固まったまま壁に当たった）。"""
        low = VehicleState(speed=3.0, armed=True, flags=self.packets.FLG_FAULT_DRIVE_UNDERVOLTAGE,
                           batt_voltage=[7.7, 10.0])
        n = int(round(self.params["batt_low_s"] / self.p._dt))
        for _ in range(n - 1):
            st = self.AutoState(target_speed=3.0)
            self.assertFalse(self.p._low_batt(st, low, self.params))
        st = self.AutoState(target_speed=3.0)
        self.assertFalse(self.p._low_batt(st, self._vs(3.0), self.params))     # 途切れたら数え直す
        for _ in range(n):
            st = self.AutoState(target_speed=3.0)
            stopped = self.p._low_batt(st, low, self.params)
        self.assertTrue(stopped)
        self.assertEqual(st.target_speed, 0.0)
        self.assertIn("電圧低下", st.reason)
        st = self.AutoState(target_speed=3.0)
        self.assertTrue(self.p._low_batt(st, self._vs(0.0), self.params))      # 電圧が戻っても止まったまま
        self.p.reset()
        self.assertFalse(self.p._low_batt(self.AutoState(target_speed=3.0), self._vs(0.0), self.params))


class TestObstaclePadFollowsPath(unittest.TestCase):
    """`obstacle_pad` は、経路が壁にいちばん寄る所の壁までの距離まで詰める（実機 2026-10-11:
    壁から 19cm の脚が、経路から壁まで 15〜17cm のラインの上で 0.4m 手前まで見つからなかった）。"""

    RES = 0.025

    def _planner(self, wall_y: float) -> Slam2dRaceLine:
        from raspi.auto._slam2d_nav import occgrid_from_trinary
        from raspi.nav.raceline import RaceLine

        tri = np.ones((160, 200), dtype=np.uint8)                  # 4m×5m、全部空き
        tri[int(round((wall_y + 2.0) / self.RES)), :] = 2          # 経路と平行な壁
        p = Slam2dRaceLine()
        p.slam.replace_grid_for_race(occgrid_from_trinary(
            tri, resolution=self.RES, origin=(-1.0, -2.0), seq=1))
        xy = np.column_stack([np.linspace(0.0, 3.0, 31), np.zeros(31)])
        p.path = RaceLine(xy=xy, v=np.full(31, 1.0), kappa=np.zeros(31), length=3.0, closed=False)
        return p

    def _pad(self, wall_y: float, pad: float = 0.25) -> float:
        p = self._planner(wall_y)
        return p.obstacles.pad_for(p.slam.grid, p.path.xy, Slam2dRaceLine.merged({"obstacle_pad": pad}, hidden=True))

    def test_narrowed_to_the_wall_clearance_of_the_path(self):
        self.assertAlmostEqual(self._pad(-0.20), 0.20, delta=0.03)

    def test_not_narrowed_below_the_floor(self):
        self.assertAlmostEqual(self._pad(-0.08), 0.15)

    def test_unchanged_when_the_path_keeps_away_from_walls(self):
        self.assertAlmostEqual(self._pad(-0.60), 0.25)

    def test_a_smaller_setting_is_kept(self):
        self.assertAlmostEqual(self._pad(-0.20, pad=0.10), 0.10)


class TestKappaMax(unittest.TestCase):
    """最小旋回半径は幾何だけでなく、同定した舵の効きを通して決める。"""

    def test_default_is_geometric(self):
        from raspi.core.vehicle import Vehicle
        v = Vehicle()
        self.assertAlmostEqual(v.kappa_max, math.tan(v.max_steer) / v.wheelbase, places=6)

    def test_identified_steer_widens_min_radius(self):
        from dataclasses import replace

        from raspi.core.vehicle import Vehicle
        v = replace(Vehicle(), steer_gain=0.993, steer_gain_cubic=-0.392)
        self.assertAlmostEqual(1.0 / v.kappa_max, 0.46, delta=0.01)
        # 実舵角が指令に届かないぶんと、オフセットの不利な側も半径を広げる
        self.assertGreater(1.0 / replace(v, steer_servo_gain=0.87).kappa_max, 0.52)
        self.assertLess(replace(v, steer_offset_rad=0.01).kappa_max, v.kappa_max)
        self.assertEqual(replace(v, steer_offset_rad=-0.01).kappa_max,
                         replace(v, steer_offset_rad=0.01).kappa_max)


class TestForwardTraj(unittest.TestCase):
    def test_reverse_and_turn_in_place_are_dropped(self):
        # +x へ 1m 進み、0.5m 後退し、その場で向きを変え、+x へ 1.5m まで進み直す
        fwd = [(0.1 * i, 0.0, 0.0) for i in range(11)]
        back = [(1.0 - 0.1 * i, 0.0, 0.0) for i in range(1, 6)]
        spin = [(0.5, 0.0, 0.1 * k) for k in range(1, 4)] + [(0.5, 0.0, 0.0)]
        again = [(0.5 + 0.1 * i, 0.0, 0.0) for i in range(1, 11)]
        out = forward_traj(np.array(fwd + back + spin + again))
        self.assertTrue(np.all(np.diff(out[:, 0]) > 0))
        self.assertAlmostEqual(out[-1, 0], 1.5)
        self.assertEqual(len(out), 16)       # 0.0〜1.5 を 0.1 刻み（重複なし）

    def test_short_input_is_returned_as_is(self):
        one = np.array([[0.0, 0.0, 0.0]])
        self.assertIs(forward_traj(one), one)


class TestSlam2dNavDistance(unittest.TestCase):
    """`Slam2dNav.distance` の増分計算が、軌跡を全部足し直した値と一致するか。"""

    def test_incremental_matches_full_sum(self):
        from raspi.auto._slam2d_nav import Slam2dNav
        nav = Slam2dNav(resolution=0.05, size_m=4.0)
        traj = nav._fe.trajectory
        self.assertEqual(nav.distance, 0.0)
        rng = np.random.default_rng(0)
        for _ in range(3):
            for _ in range(10):
                traj.append(Pose2D(*rng.normal(size=3)))
            arr = np.asarray(traj)[:, :2]
            full = float(np.hypot(*np.diff(arr, axis=0).T).sum())
            self.assertAlmostEqual(nav.distance, full)
        # ループ閉じで軌跡のリストごと差し替わったら数え直す
        nav._fe.trajectory = [Pose2D(0, 0, 0), Pose2D(3, 4, 0)]
        self.assertAlmostEqual(nav.distance, 5.0)


class TestSlam2dNavDeskewScanCache(unittest.TestCase):
    """Issue #19: `deskew_scan()`が`update()`の脱スキューを使い回すこと。

    RACEでは`plan()`が`update()`のすぐ後に同じ`scan`を`_detect_obstacles`
    （`deskew_scan`経由）へも渡す。二重に`deskew_traj`を走らせないための
    キャッシュが、**同じscanでは同一の点群を返し**、**違うscanでは
    ちゃんと別の結果を返す**（古い結果を使い回さない）ことを確認する。
    """

    def test_same_scan_reuses_update_result_identically(self):
        from raspi.auto._slam2d_nav import Slam2dNav

        nav = Slam2dNav(resolution=0.05, size_m=8.0, lidar_x=0.05, lidar_y=0.0)
        scan = make_room_scan(1.0, 1.0, 0.0)
        nav.on_vehicle_state(VehicleState(t_capture=scan.t_capture - 90_000_000,
                                          speed=0.5, yaw_rate=0.1))
        nav.on_vehicle_state(VehicleState(t_capture=scan.t_capture,
                                          speed=0.5, yaw_rate=0.1))
        nav.update(scan, 0.1, yaw_rate=0.1, speed=0.5)

        cached = nav._fe.last_points
        self.assertIsNotNone(cached)
        reused = nav.deskew_scan(scan)
        # 同一オブジェクト（コピーでなく使い回し）であること
        self.assertIs(reused, cached)

    def test_different_scan_is_not_reused(self):
        from raspi.auto._slam2d_nav import Slam2dNav

        nav = Slam2dNav(resolution=0.05, size_m=8.0)
        scan1 = make_room_scan(1.0, 1.0, 0.0, t0=1_000_000_000)
        scan2 = make_room_scan(1.5, 1.2, 0.3, t0=1_300_000_000)
        nav.on_vehicle_state(VehicleState(t_capture=scan1.t_capture, speed=0.3, yaw_rate=0.0))
        nav.update(scan1, 0.1, yaw_rate=0.0, speed=0.3)
        after_scan1 = nav._fe.last_points

        pts2 = nav.deskew_scan(scan2)
        self.assertIsNot(pts2, after_scan1)
        self.assertNotEqual(pts2.t_ref_ns, after_scan1.t_ref_ns)


class TestSlam2dRaceLineSavedMapLoad(unittest.TestCase):
    """保存済み地図の読み込み（`request_load`）→ `LOCATE`（自己位置復元）→
    `RACE`までの統合テスト。`raspi/auto/mapstore.py`（保存側）と
    `slam2d.core.localize.GlobalLocalizer`（復元側）の両方が実際に噛み合うこと
    を確認する（それぞれの単体テストは`test_mapstore.py`/`slam2d/tests/test_localize.py`）。
    """

    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self._orig_dir = mapstore.MAPS_DIR
        mapstore.MAPS_DIR = Path(self._td.name) / "saved_maps"

    def tearDown(self):
        mapstore.MAPS_DIR = self._orig_dir
        self._td.cleanup()

    def _drive_to_race(self) -> Slam2dRaceLine:
        """`test_full_state_machine_builds_saves_and_waits_in_done`と同じ軌道で
        `DONE`（BUILD完了・自動保存済み・レーシングライン走行待ち）まで到達させる。
        """
        p = Slam2dRaceLine()
        st = drive_one_lap_and_build(p, Slam2dRaceLine.merged({}))
        self.assertEqual(st.phase, DONE, st.reason)
        return p

    def _save_current_map(self, p: Slam2dRaceLine, name: str) -> None:
        am = p.snapshot()
        self.assertIsNotNone(am)
        trinary = unpack_trinary(am.cells, am.width, am.height)
        mapstore.save_map(
            name, resolution=am.resolution, origin_x=am.origin_x, origin_y=am.origin_y,
            trinary=trinary, centerline_xy=np.asarray(am.centerline, dtype=np.float64),
            raceline_xy=np.asarray(am.raceline, dtype=np.float64),
            raceline_v=np.asarray(am.raceline_v, dtype=np.float64))

    def test_request_clear_grip_keeps_map_and_resets_memory(self):
        """「学習値を消す」は地図を残し、planner が持っている値も初期化する。

        ファイルだけ消すと、planner が次の保存で古い値を書き戻す
        （`request_clear_grip` の docstring）。
        """
        mapstore.save_map(
            "learned", resolution=0.05, origin_x=0.0, origin_y=0.0,
            trinary=np.zeros((4, 4), dtype=np.uint8), centerline_xy=np.zeros((0, 2)),
            raceline_xy=np.zeros((0, 2)), raceline_v=np.zeros(0))
        mapstore.save_grip(
            "learned", '{"format": 1, "cell_m": 0.25, "level": 4.5, "ok": 4.4, '
                       '"bad": 4.6, "cells": []}')
        p = Slam2dRaceLine()
        p.grip.name = "learned"
        p.grip.learner.map.level = 4.5

        p.request_clear_grip("learned")

        self.assertIsNotNone(mapstore.load_map("learned"))
        self.assertEqual(mapstore.load_grip("learned"), "")
        self.assertEqual(p.grip.learner.map.level, 0.0)
        self.assertEqual(p.grip.name, "learned")   # 次の保存先は同じ地図のまま

    def test_disengage_on_a_saved_map_returns_to_locate_not_explore(self):
        """★ 保存地図で走っている途中に自動運転を解いても、地図作成（EXPLORE）へ戻らない。

        戻ると、人が engage し直した瞬間に FTG の地図作成走行が始まっていた。
        """
        p = self._drive_to_race()
        self._save_current_map(p, "course_b")
        fresh = Slam2dRaceLine()
        fresh.request_load("course_b")
        fresh.phase = RACE                      # 走っている途中を模す
        fresh.on_disengage()
        self.assertEqual(fresh.phase, LOCATE)
        self.assertTrue(fresh.slam.grid.frozen)
        self.assertIsNotNone(fresh.path)
        self.assertIsNotNone(fresh._locate_seed)    # 今の姿勢を探索の種にする

    def test_request_load_enters_locate_phase_with_frozen_grid_and_path(self):
        p = self._drive_to_race()
        self._save_current_map(p, "course_a")

        fresh = Slam2dRaceLine()
        fresh.request_load("course_a")
        self.assertEqual(fresh.phase, LOCATE)
        self.assertTrue(fresh.slam.grid.frozen)
        self.assertIsNotNone(fresh.path)
        self.assertEqual(fresh.laps, 0)
        # 保存済み地図の読み込み後は`Frontend`直結（追跡専用）に切り替わり、
        # `SlamSystem`のバッチ最適化は経由しない（`_slam2d_nav.py`参照）
        self.assertFalse(fresh.slam._backend_active)

    def test_request_load_missing_map_leaves_phase_unchanged(self):
        fresh = Slam2dRaceLine()
        fresh.request_load("no_such_map")
        self.assertEqual(fresh.phase, EXPLORE)
        self.assertIn("読み込めない", fresh._load_error)

    def test_failed_load_does_not_start_driving(self):
        """★ 読めない地図を指定しても、engage 済みの EXPLORE（FTG の地図作成走行）を始めない。

        GUI の「レーシングライン走行」は読み込みと engage を同じメッセージで送る。
        """
        params = Slam2dRaceLine.merged({})
        scan = make_room_scan(3.0, 2.0, 0.0, segs=ROOM)
        p = Slam2dRaceLine()
        p.set_engaged(True)
        self.assertTrue(p.plan(scan, vs(), params, 0.1).ready)      # 素の EXPLORE は FTG で走る
        p.request_load("no_such_map")
        st = p.plan(scan, vs(), params, 0.1)
        self.assertFalse(st.ready)
        self.assertIn("読み込めない", st.reason)
        # 自動運転を解けば、人の手での地図作成に戻れる
        p.on_disengage()
        p.set_engaged(False)
        self.assertNotIn("読み込めない", p.plan(scan, vs(), params, 0.1).reason)

    def test_map_without_a_line_is_refused(self):
        self._save_manual_map("no_line", raceline_xy=np.zeros((0, 2)))
        p = Slam2dRaceLine()
        p.request_load("no_line")
        self.assertEqual(p.phase, EXPLORE)
        self.assertIn("レーシングラインが無い", p._load_error)
        st = p.plan(make_room_scan(3.0, 2.0, 0.0, segs=ROOM), vs(), Slam2dRaceLine.merged({}), 0.1)
        self.assertFalse(st.ready)

    def test_path_changes_are_published_on_a_frozen_map(self):
        """★ 地図が凍結した後に経路だけ変わっても `(map_seq, route_seq)` が変わる。

        `planning_node`・`telemetry_node` はこの組が変わったときだけ `auto/map` を流す。
        以前は BUILD でできたラインも、設定を変えて作り直した速度も配られなかった。
        """
        params = Slam2dRaceLine.merged({})
        p = Slam2dRaceLine()
        keys, lines = [], []
        orig = p.plan

        def plan(*a, **k):
            st = orig(*a, **k)
            m = p.snapshot()
            if (m.map_seq, m.route_seq) not in keys:
                keys.append((m.map_seq, m.route_seq))
                lines.append((st.phase, len(m.centerline) // 2, len(m.raceline) // 2))
            return st

        p.plan = plan
        st = drive_one_lap_and_build(p, params)
        self.assertEqual(st.phase, DONE, st.reason)
        # 最後に配られた版に、中心線とラインが載っている
        self.assertEqual(lines[-1][0], DONE)
        self.assertGreater(lines[-1][1], 20)
        self.assertGreater(lines[-1][2], 20)
        # 走行中に速度の設定を変えると、作り直した速度が配り直される
        name = p._saved_map_name
        p.request_load(name)
        p._line_job.result(timeout=60)
        st = None
        for _ in range(40):
            st = p.plan(make_room_scan(*_LAP_START, segs=ROOM), vs(), params, 0.1)
            if st.phase == RACE:
                break
        self.assertEqual(st.phase, RACE, st.reason)
        n = len(keys)
        p.plan(make_room_scan(*_LAP_START, segs=ROOM), vs(), {**params, "v_max": 0.8}, 0.1)
        self.assertGreater(len(keys), n)
        self.assertLessEqual(max(p.snapshot().raceline_v), 0.8 + 1e-9)

    def test_line_margin_change_redraws_the_line(self):
        """★ RACE 中に `line_margin` を変えたら、速度だけでなくラインの形も引き直す。"""
        params = Slam2dRaceLine.merged({})
        p = Slam2dRaceLine()
        st = drive_one_lap_and_build(p, params)
        self.assertEqual(st.phase, DONE, st.reason)
        p.request_load(p._saved_map_name)
        p._line_job.result(timeout=60)
        scan = make_room_scan(*_LAP_START, segs=ROOM)
        for _ in range(40):
            if p.plan(scan, vs(), params, 0.1).phase == RACE:
                break
        self.assertEqual(p.phase, RACE)
        before = p.path
        p.plan(scan, vs(), params, 0.1)
        self.assertIsNone(p._line_job)                     # 変えていなければ引き直さない
        wide = {**params, "line_margin": 0.35}
        p.plan(scan, vs(), wide, 0.1)
        self.assertIsNotNone(p._line_job)
        self.assertEqual(p._line_built[0], 0.35)
        p._line_job.result(timeout=60)
        p.plan(scan, vs(), wide, 0.1)
        self.assertIsNone(p._line_job)                     # 同じ値では投げ直さない
        self.assertIsNot(p.path, before)                   # 引き直したラインに差し替わった

    def test_locate_does_not_run_the_tracker(self):
        """LOCATE の間は追跡（`slam.update`）を回さない。ヒントは RACE に入ったら使い切る。"""
        self._save_manual_map("course_b")
        p = Slam2dRaceLine()
        p.request_load("course_b")
        p.request_locate_hint(3.0, 2.0)
        updates = []
        orig = p.slam.update
        p.slam.update = lambda *a, **k: (updates.append(p.phase), orig(*a, **k))[1]
        params = Slam2dRaceLine.merged({})
        for _ in range(30):
            st = p.plan(make_room_scan(3.0, 2.0, 0.1, segs=ROOM), vs(), params, 0.1)
            if st.phase == RACE:
                break
        self.assertEqual(st.phase, RACE)
        self.assertEqual(updates, [])
        self.assertIsNone(p._loc_hint)
        st = p.plan(make_room_scan(3.0, 2.0, 0.1, segs=ROOM), vs(), params, 0.1)
        self.assertEqual(updates, [RACE])
        self.assertGreater(st.match_score, 0.5)

    def test_failed_auto_save_is_reported_in_done(self):
        params = Slam2dRaceLine.merged({})
        p = Slam2dRaceLine()
        blocker = Path(self._td.name) / "blocked"
        blocker.write_text("")                              # ファイルなので下にディレクトリを作れない
        mapstore.MAPS_DIR = blocker / "saved_maps"
        st = drive_one_lap_and_build(p, params)
        self.assertEqual(st.phase, DONE, st.reason)
        st = p.plan(make_room_scan(*_LAP_START, segs=ROOM), vs(), params, 0.1)
        self.assertNotIn("保存した", st.reason)
        self.assertIn("保存に失敗", st.reason)

    def _save_manual_map(self, name: str, raceline_xy=None) -> None:
        """`_drive_to_race()`（実際のEXPLORE走行によるSLAM追跡）は円弧軌道での
        追跡が本来の精度検証を意図していない合成シナリオのため、姿勢が地面
        真値から大きくずれうる（`_build_map`と違って`Frontend`が推測航法
        だけで動くため）。**ここでは自己位置復元の精度そのものを確かめたい**
        ので、「既知姿勢から直接`integrate()`する」手順で、地面真値と完全に一致した地図を作って保存する。
        """
        g = OccGrid(resolution=0.05, size_m=12.0, origin=(-1.0, -1.0))
        for x, y, yaw in [(3.0, 2.0, 0.0), (3.05, 2.0, 0.05), (3.0, 2.05, -0.05),
                         (2.95, 2.0, 0.0), (3.0, 1.95, 0.02)]:
            g.integrate(make_room_points(x, y, yaw), Pose2D(x, y, yaw))
        g.freeze()
        if raceline_xy is None:
            raceline_xy = np.array([[2.0, 1.5], [4.0, 1.5], [4.0, 2.5], [2.0, 2.5]])
        mapstore.save_map(
            name, resolution=g.resolution, origin_x=g.origin[0], origin_y=g.origin[1],
            trinary=g.trinary(), centerline_xy=np.zeros((0, 2)),
            raceline_xy=np.asarray(raceline_xy, dtype=np.float64),
            raceline_v=np.ones(len(raceline_xy)))

    def test_locate_recovers_pose_and_reaches_race(self):
        self._save_manual_map("course_b")
        true_pose = (3.0, 2.0, 0.1)

        fresh = Slam2dRaceLine()
        fresh.request_load("course_b")
        fresh.request_locate_hint(true_pose[0], true_pose[1])   # 対称の疑いによる
        # やり直しを避け、収束を安定させる（GUIの「地図パネルをタップ」と同じ操作）
        params = Slam2dRaceLine.merged({})
        dt = 0.1

        st = None
        for _ in range(30):
            st = fresh.plan(make_room_scan(*true_pose, segs=ROOM), vs(), params, dt)
            if st.phase == RACE:
                break
        self.assertIsNotNone(st)
        self.assertEqual(st.phase, RACE)
        self.assertAlmostEqual(fresh.slam.pose.x, true_pose[0], delta=0.1)
        self.assertAlmostEqual(fresh.slam.pose.y, true_pose[1], delta=0.1)
        self.assertGreater(st.match_score, 0.5)

    def _race_on_line(self, params) -> Slam2dRaceLine:
        """車の居る (3.0, 2.0) を +x 向きに通る経路の地図で、RACE まで進めて経路に乗せる。"""
        xy = np.array([[1.0 + 0.1 * i, 2.0] for i in range(41)]
                      + [[5.0 - 0.1 * i, 3.0] for i in range(41)])
        self._save_manual_map("course_line", raceline_xy=xy)
        p = Slam2dRaceLine()
        p.request_load("course_line")
        p.request_locate_hint(3.0, 2.0)
        for _ in range(30):
            st = p.plan(make_room_scan(3.0, 2.0, 0.0, segs=ROOM), vs(), params, 0.1)
            if st.phase == RACE:
                break
        self.assertEqual(st.phase, RACE)
        p._joined = True
        return p

    def test_watchdog_moves_a_wrong_pose_back_to_the_true_one(self):
        """★ 追跡が誤った姿勢に貼り付いても、見張り（全域の分枝限定法）が真の姿勢へ戻す（`_watch_pose`）。"""
        from slam2d.core import globalmatch
        if not globalmatch.available():
            self.skipTest("C が組めない環境")
        params = Slam2dRaceLine.merged({}, hidden=True)
        p = self._race_on_line(params)
        p.slam.set_pose(2.2, 2.6, 0.5)                   # 真の姿勢 (3.0, 2.0, 0.0) から 1m・29° ずらす
        p.watch.since = 1e9                                # 疑わしくなくても次の周期に探す
        for _ in range(40):
            p.plan(make_room_scan(3.0, 2.0, 0.0, segs=ROOM), vs(), params, 0.1)
            x, y, _ = p.slam.pose
            if math.hypot(x - 3.0, y - 2.0) < 0.1:
                break
        x, y, yaw = p.slam.pose
        self.assertLess(math.hypot(x - 3.0, y - 2.0), 0.1)
        self.assertLess(abs(yaw), math.radians(3.0))

    def test_watchdog_keeps_a_correct_pose(self):
        """正しい姿勢のときは、見張りが探しても乗り換えない。"""
        from slam2d.core import globalmatch
        if not globalmatch.available():
            self.skipTest("C が組めない環境")
        params = Slam2dRaceLine.merged({}, hidden=True)
        p = self._race_on_line(params)
        p.watch.since = 1e9
        for _ in range(30):
            p.plan(make_room_scan(3.0, 2.0, 0.0, segs=ROOM), vs(), params, 0.1)
        self.assertEqual(p.watch.switches, 0)
        x, y, _ = p.slam.pose
        self.assertLess(math.hypot(x - 3.0, y - 2.0), 0.1)     # 追跡そのものの精度（この合成の部屋で約 5cm）

    def test_lost_coasts_on_dead_reckoning_then_stops(self):
        params = Slam2dRaceLine.merged({"coast_s": 0.5, "coast_speed": 0.4}, hidden=True)
        p = self._race_on_line(params)
        weird = [(0.0, 0.0, 1.0, 3.0), (1.0, 3.0, -2.0, 1.0)]
        states = [p.plan(make_room_scan(3.0, 2.0, 0.0, segs=weird), vs(), params, 0.1)
                  for _ in range(8)]
        # 見失って 0.5s までは推測航法で経路を追い続ける（速度は上限まで）
        self.assertTrue(states[0].ready)
        self.assertLessEqual(states[0].target_speed, 0.4 + 1e-9)
        self.assertIn("推測航法", states[0].reason)
        # 超えたら止まる
        self.assertFalse(states[-1].ready)
        self.assertEqual(states[-1].target_speed, 0.0)
        self.assertIn("信用できない", states[-1].reason)
        # 自己位置が戻れば数え直して走る
        st = p.plan(make_room_scan(3.0, 2.0, 0.0, segs=ROOM), vs(), params, 0.1)
        self.assertTrue(st.ready)
        self.assertEqual(p._coast_t, 0.0)
        # 戻った直後は自己位置が跳ぶので、横グリップの学習をしばらく止める
        self.assertGreater(p.grip.quiet_ns, p.grip.gate_t)
        self.assertEqual(p.grip.quiet_why, "自己位置が戻った直後")

    def test_lost_while_stopped_falls_back_to_locate_and_recovers(self):
        from raspi.auto.slam2d_raceline import LOST_RELOCATE_S
        params = Slam2dRaceLine.merged({"coast_s": 0.5, "coast_speed": 0.4}, hidden=True)
        p = self._race_on_line(params)
        weird = [(0.0, 0.0, 1.0, 3.0), (1.0, 3.0, -2.0, 1.0)]
        for _ in range(int((LOST_RELOCATE_S + params["coast_s"]) / 0.1) + 5):   # 続行の後、止まったまま待つ
            st = p.plan(make_room_scan(3.0, 2.0, 0.0, segs=weird), vs(), params, 0.1)
            if p.phase == LOCATE:
                break
        self.assertEqual(p.phase, LOCATE)
        self.assertFalse(st.ready)
        for _ in range(40):
            st = p.plan(make_room_scan(3.0, 2.0, 0.0, segs=ROOM), vs(), params, 0.1)
            if st.phase == RACE:
                break
        self.assertEqual(st.phase, RACE)
        self.assertAlmostEqual(p.slam.pose.x, 3.0, delta=0.1)

    def test_lost_while_moving_does_not_fall_back_to_locate(self):
        params = Slam2dRaceLine.merged({"coast_s": 0.5, "coast_speed": 0.4}, hidden=True)
        p = self._race_on_line(params)
        weird = [(0.0, 0.0, 1.0, 3.0), (1.0, 3.0, -2.0, 1.0)]
        for _ in range(60):
            p.plan(make_room_scan(3.0, 2.0, 0.0, segs=weird), vs(speed=1.0), params, 0.1)
        self.assertEqual(p.phase, RACE)

    def test_coast_disabled_stops_immediately(self):
        params = Slam2dRaceLine.merged({"coast_s": 0.0}, hidden=True)
        p = self._race_on_line(params)
        weird = [(0.0, 0.0, 1.0, 3.0), (1.0, 3.0, -2.0, 1.0)]
        st = p.plan(make_room_scan(3.0, 2.0, 0.0, segs=weird), vs(), params, 0.1)
        self.assertFalse(st.ready)

    def test_locate_restarts_while_the_car_moves(self):
        self._save_manual_map("course_mv")
        p = Slam2dRaceLine()
        p.request_load("course_mv")
        p.request_locate_hint(3.0, 2.0)
        params = Slam2dRaceLine.merged({})
        p.plan(make_room_scan(3.0, 2.0, 0.1, segs=ROOM), vs(), params, 0.1)
        self.assertIsNotNone(p._localizer)
        for _ in range(3):                               # 動きが続けば捨てる（1〜2周期は待つだけ）
            st = p.plan(make_room_scan(3.0, 2.0, 0.1, segs=ROOM), vs(speed=0.3), params, 0.1)
        self.assertIsNone(p._localizer)
        self.assertEqual(st.phase, LOCATE)
        self.assertFalse(st.ready)

    def test_locate_ignores_brief_motion_but_restarts_when_it_persists(self):
        """1〜2 周期の微動では探索を捨てない。続いたら（_LOCATE_MOVE_CYCLES）捨てる。"""
        self._save_manual_map("course_mv2")
        p = Slam2dRaceLine()
        p.request_load("course_mv2")
        p.request_locate_hint(3.0, 2.0)
        params = Slam2dRaceLine.merged({})
        scan = make_room_scan(3.0, 2.0, 0.1, segs=ROOM)
        p.plan(scan, vs(), params, 0.1)
        self.assertIsNotNone(p._localizer)
        for _ in range(2):
            p.plan(scan, vs(speed=0.3), params, 0.1)
            self.assertIsNotNone(p._localizer)
        p.plan(scan, vs(), params, 0.1)                 # 止まれば数え直し
        for _ in range(3):
            p.plan(scan, vs(speed=0.3), params, 0.1)
        self.assertIsNone(p._localizer)

    def test_same_hint_click_keeps_search_but_new_point_restarts(self):
        self._save_manual_map("course_hint_same")
        p = Slam2dRaceLine()
        p.request_load("course_hint_same")
        p.request_locate_hint(3.0, 2.0)
        params = Slam2dRaceLine.merged({})
        p.plan(make_room_scan(3.0, 2.0, 0.1, segs=ROOM), vs(), params, 0.1)
        loc = p._localizer
        self.assertIsNotNone(loc)
        p.request_locate_hint(3.05, 2.05)               # ほぼ同じ点
        self.assertIs(p._localizer, loc)
        p.request_locate_hint(4.0, 2.0)                 # 別の点
        self.assertIsNone(p._localizer)
        self.assertEqual(p._loc_hint_stage, 0)

    def test_locate_widens_hint_radius_when_click_is_off(self):
        """クリックが 0.4m 以上ずれていても、段階的に広げて自己位置を特定する。"""
        self._save_manual_map("course_hint_off")
        p = Slam2dRaceLine()
        p.set_engaged(False)
        p.request_load("course_hint_off")
        p.request_locate_hint(3.0 + 0.7, 2.0)           # 0.4m の外（0.8m の中）
        params = Slam2dRaceLine.merged({})
        st = None
        for _ in range(200):
            st = p.plan(make_room_scan(3.0, 2.0, 0.0, segs=ROOM), vs(), params, 0.1)
            if p.phase != LOCATE:
                break
        self.assertEqual(p.phase, LOCATED, st.reason)
        self.assertAlmostEqual(p.slam.pose.x, 3.0, delta=0.15)
        self.assertAlmostEqual(p.slam.pose.y, 2.0, delta=0.15)

    def test_locate_waits_in_located_until_engaged_then_races(self):
        """未 engage で自己位置を特定すると走り出さず LOCATED で待つ。engage したら RACE へ入る。"""
        self._save_manual_map("course_two_step")
        p = Slam2dRaceLine()
        p.set_engaged(False)
        p.request_load("course_two_step")
        p.request_locate_hint(3.0, 2.0)
        params = Slam2dRaceLine.merged({})
        st = None
        for _ in range(60):
            st = p.plan(make_room_scan(3.0, 2.0, 0.0, segs=ROOM), vs(), params, 0.1)
            if p.phase != LOCATE:
                break
        self.assertEqual(p.phase, LOCATED, st.reason)
        self.assertFalse(st.ready)
        for _ in range(5):                               # 待っている間は走らず、LOCATED のまま
            st = p.plan(make_room_scan(3.0, 2.0, 0.0, segs=ROOM), vs(), params, 0.1)
            self.assertEqual(p.phase, LOCATED)
            self.assertFalse(st.ready)
        p.set_engaged(True)
        st = p.plan(make_room_scan(3.0, 2.0, 0.0, segs=ROOM), vs(), params, 0.1)
        self.assertEqual(p.phase, RACE)
        self.assertAlmostEqual(p.slam.pose.x, 3.0, delta=0.15)

    def test_disengage_relocates_at_the_last_pose_in_one_cycle(self):
        """★ 解いて地図を読み直したら、解く直前の姿勢で 1 回照合して特定済みに戻る（全域・種の探索をしない）。

        会場の試走で、解くたびに 3〜12 秒探し直し、「見つからない」も続いた（`surge_20261031_044100`）。
        """
        self._save_manual_map("course_relocate")
        p = Slam2dRaceLine()
        p.set_engaged(False)
        p.request_load("course_relocate")
        p.request_locate_hint(3.0, 2.0)
        params = Slam2dRaceLine.merged({})
        for _ in range(60):
            p.plan(make_room_scan(3.0, 2.0, 0.2, segs=ROOM), vs(), params, 0.1)
            if p.phase == LOCATED:
                break
        self.assertEqual(p.phase, LOCATED)
        p.phase = RACE                                  # 走っている途中を模す
        p.on_disengage()
        self.assertEqual(p.phase, LOCATE)
        st = p.plan(make_room_scan(3.0, 2.0, 0.2, segs=ROOM), vs(), params, 0.1)
        self.assertEqual(p.phase, LOCATED, st.reason)    # 1 周期で戻る
        self.assertAlmostEqual(p.slam.pose.x, 3.0, delta=0.1)
        self.assertAlmostEqual(p.slam.pose.yaw, 0.2, delta=0.05)

    def test_disengage_seed_radius_covers_the_roll_until_stop(self):
        """解いてから止まるまで転がる分（3.75m/s なら約 3m）を、種の探索半径に入れる。"""
        self._save_manual_map("course_roll")
        p = Slam2dRaceLine()
        p.request_load("course_roll")
        p.phase = RACE
        p._speed_now = 3.75
        p.on_disengage()
        self.assertIsNotNone(p._locate_seed_r)
        self.assertGreater(p._locate_seed_r, 3.0)
        self.assertLessEqual(p._locate_seed_r, 5.0)
        p.request_load("course_roll")                    # 読み直しで既定に戻る
        self.assertIsNone(p._locate_seed_r)

    def test_disengage_falls_back_to_search_when_the_car_was_moved(self):
        """解いた後に車を大きく動かされていたら、直前の姿勢は採らず探索に落ちる。"""
        self._save_manual_map("course_relocate_moved")
        p = Slam2dRaceLine()
        p.set_engaged(False)
        p.request_load("course_relocate_moved")
        p.request_locate_hint(3.0, 2.0)
        params = Slam2dRaceLine.merged({})
        for _ in range(60):
            p.plan(make_room_scan(3.0, 2.0, 0.0, segs=ROOM), vs(), params, 0.1)
            if p.phase == LOCATED:
                break
        self.assertEqual(p.phase, LOCATED)
        p.phase = RACE
        p.on_disengage()
        st = p.plan(make_room_scan(1.5, 1.2, 1.2, segs=ROOM), vs(), params, 0.1)
        self.assertEqual(p.phase, LOCATE, st.reason)
        self.assertIsNone(p._locate_pose)               # 1 回だけ試して捨てる

    def test_located_returns_to_locate_when_tracking_is_lost(self):
        self._save_manual_map("course_two_step_lost")
        p = Slam2dRaceLine()
        p.set_engaged(False)
        p.request_load("course_two_step_lost")
        p.request_locate_hint(3.0, 2.0)
        params = Slam2dRaceLine.merged({})
        for _ in range(60):
            p.plan(make_room_scan(3.0, 2.0, 0.0, segs=ROOM), vs(), params, 0.1)
            if p.phase == LOCATED:
                break
        self.assertEqual(p.phase, LOCATED)
        weird = [(0.0, 0.0, 1.0, 3.0), (1.0, 3.0, -2.0, 1.0)]
        for _ in range(20):
            p.plan(make_room_scan(3.0, 2.0, 0.0, segs=weird), vs(), params, 0.1)
            if p.phase == LOCATE:
                break
        self.assertEqual(p.phase, LOCATE)

    def test_locate_hint_is_recorded_and_resets_in_progress_search(self):
        p = self._drive_to_race()
        self._save_current_map(p, "course_c")

        fresh = Slam2dRaceLine()
        fresh.request_load("course_c")
        params = Slam2dRaceLine.merged({})
        fresh.plan(make_room_scan(3.0, 2.0, math.pi / 2, segs=ROOM), vs(), params, 0.1)
        self.assertIsNotNone(fresh._localizer)

        fresh.request_locate_hint(3.0, 2.0)
        self.assertEqual(fresh._loc_hint, (3.0, 2.0))
        self.assertIsNone(fresh._localizer)   # ヒントで探索をやり直す


class TestAvoidSurvivesRetime(unittest.TestCase):
    """避けている途中に元の経路の速度だけ付け直しても（同じ `xy`）、避ける経路を捨てない。"""

    def _track_once(self, p: Slam2dRaceLine, path):
        from types import SimpleNamespace
        from raspi.msgs import AutoState
        p._detect_obstacles = lambda st, scan, prm: None
        p._avoid_passed = lambda i: False
        p._blocking = lambda *a: (None, math.inf)
        pp = SimpleNamespace(index=3, steer=0.0, speed=1.0, cross_track=0.0, target=(0.0, 0.0))
        pp._replace = lambda **k: pp
        p._follow = lambda *a: pp
        p.slam.pose_now = lambda v: (0.0, 0.0, 0.0)
        p._speed_cmd = lambda *a: (1.0, 0.0)
        prm = Slam2dRaceLine.merged({}, hidden=True)
        p._track(AutoState(), None, vs(), prm, path, (0.0, 0.0, 0.0))

    def test_same_shape_keeps_the_avoid_path(self):
        from raspi.nav.raceline import RaceLine, retime
        xy = np.c_[np.linspace(0, 5, 51), np.zeros(51)]
        base = RaceLine(xy=xy, v=np.ones(51), kappa=np.zeros(51), length=5.0, closed=True)
        p = Slam2dRaceLine()
        avoid = object()
        p._avoid, p._avoid_base, p._avoid_path = avoid, base, base
        retimed = retime(base, v_max=2.0, v_min=0.3, a_lat=3.0, a_accel=2.0, a_brake=2.0)
        self._track_once(p, retimed)
        self.assertIs(p._avoid, avoid)
        self.assertIs(p._avoid_base, retimed)
        moved = RaceLine(**{**base._asdict(), "xy": xy + [0.0, 0.1]})
        self._track_once(p, moved)                      # 形が替わったら捨てる
        self.assertIsNone(p._avoid)


class TestLapCountAcrossLines(unittest.TestCase):
    """周回は地図上の固定ゲートで数える（経路の継ぎ目が違う経路へ乗り換えても数え違えない）。"""

    @staticmethod
    def _circle(phase: float, n: int = 190):
        from raspi.nav.raceline import RaceLine
        a = phase + np.arange(n) * 2 * np.pi / n
        return RaceLine(xy=np.c_[3 * np.cos(a), 3 * np.sin(a)], v=np.ones(n),
                        kappa=np.full(n, 1 / 3), length=2 * np.pi * 3, closed=True)

    def _laps(self, phase_b: float, every: float) -> int:
        from raspi.nav.purepursuit import nearest_index
        p = Slam2dRaceLine()
        lines = [self._circle(0.0), self._circle(phase_b)]
        k, th, nxt = 0, 0.05, every
        while th < 0.05 + 5 * 2 * np.pi:
            if th >= nxt:                       # `slam2d_route._race` の乗り換えと同じ扱い
                k, p._prev_idx, nxt = 1 - k, -1, nxt + every
            line = lines[k]
            p._count_lap(line, nearest_index(line, 3 * math.cos(th), 3 * math.sin(th)))
            th += 0.02
        return p.laps

    def test_switching_between_lines_with_different_seams(self):
        self.assertEqual(self._laps(0.0, 1e9), 5)
        for phase in (0.4, 0.6):
            for every in (0.55, 1.0, 1.5):
                self.assertEqual(self._laps(phase * 2 * np.pi, every * 2 * np.pi), 5,
                                 f"継ぎ目のずれ {phase} 周・{every} 周ごとに乗り換え")


if __name__ == "__main__":
    unittest.main()


class TestLocateScore(unittest.TestCase):
    """LOCATE の候補比較: 周回通路（片端にだけポケット）で真の姿勢が反対側より明確に勝つ。"""

    def test_true_pose_beats_mirrored_corridor(self):
        from raspi.auto.slam2d_raceline import LOCATE_SCORE_RATIO, locate_score
        from slam2d.core.frontend import Frontend, FrontendConfig
        from slam2d.core.motion import ConstantVelocityModel

        def rect(x0, y0, x1, y1):
            return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]
        outer = [(-4, -2, 4, -2), (4, -2, 4, -0.5), (4, -0.5, 5, -0.5), (5, -0.5, 5, 0.5),
                 (5, 0.5, 4, 0.5), (4, 0.5, 4, 2), (4, 2, -4, 2), (-4, 2, -4, -2)]
        segs = outer + rect(-3, -1, 3, 1)
        g = OccGrid(resolution=0.025, size_m=14.0, min_hits=3, min_seen=3, hit_weight=8.0)
        path = ([(x, -1.5, 0.0) for x in np.arange(-3.4, 3.5, 0.1)]
                + [(3.5, y, math.pi / 2) for y in np.arange(-1.4, 1.5, 0.1)]
                + [(x, 1.5, math.pi) for x in np.arange(3.4, -3.5, -0.1)]
                + [(-3.5, y, -math.pi / 2) for y in np.arange(1.4, -1.5, -0.1)])
        for q in path:
            for _ in range(2):
                g.integrate(make_room_points(*q, segs=segs, max_range=8.0), Pose2D(*q))
        g.freeze()
        fe = Frontend(g, ConstantVelocityModel(), FrontendConfig(max_range=8.0))
        rng = np.random.default_rng(1)
        pts = make_room_points(2.6, -1.5, 0.0, segs=segs, max_range=8.0,
                               noise_sigma=0.01, rng=rng)
        true = fe.refine(pts, Pose2D(2.6, -1.6, 0.0))
        mirror = fe.refine(pts, Pose2D(2.6, 1.4, 0.0))
        self.assertGreater(locate_score(true), 0.0)
        self.assertLess(locate_score(mirror), locate_score(true) * LOCATE_SCORE_RATIO)
        self.assertEqual(locate_score(None), 0.0)
        # 頑健な尺度でも真の姿勢が勝つ
        from raspi.auto.slam2d_raceline import locate_score_robust
        from slam2d.core.locscore import LocateScorer
        scorer = LocateScorer(g)
        ts = locate_score_robust(scorer.fit(pts, true.pose, (0.0, 0.0)))
        ms = locate_score_robust(scorer.fit(pts, mirror.pose, (0.0, 0.0)))
        self.assertLess(ms, ts * LOCATE_SCORE_RATIO)


class TestPickLocateHinted(unittest.TestCase):
    """探索範囲が絞れているときだけ、実機の粗い地図の点数（0.2 前後）でも採る。"""

    class _R:
        inlier = 0.95

    def test_low_score_is_taken_only_when_hinted(self):
        from raspi.auto.slam2d_raceline import pick_locate
        r1, r2 = self._R(), self._R()
        scored = [(0.17, 0.14, r1), (0.03, 0.0, r2)]
        self.assertEqual(pick_locate(scored)[1], "low")
        best, why = pick_locate(scored, hinted=True)
        self.assertIs(best, r1)
        self.assertEqual(why, "")

    def test_hinted_still_refuses_close_runner_up_and_tiny_scores(self):
        from raspi.auto.slam2d_raceline import pick_locate
        self.assertEqual(pick_locate([(0.40, 0.0, self._R()), (0.36, 0.0, self._R())],
                                     hinted=True)[1], "ambiguous")
        self.assertEqual(pick_locate([(0.05, 0.0, self._R())], hinted=True)[1], "low")


class TestSlam2dNavRobustness(unittest.TestCase):
    def test_pose_now_uses_the_learned_gyro_bias_and_scale(self):
        """`pose_now()` は `update()` と同じ補正（ジャイロのゼロ点・車速の倍率）で姿勢を進める。"""
        from raspi.auto._slam2d_nav import Slam2dNav
        nav = Slam2dNav(resolution=0.05, size_m=8.0)
        nav._fe.motion._bias.bias = 0.1
        nav._fe.motion._scale.scale = 1.1
        t0 = 1_000_000_000
        nav._fe._t_ref = t0
        for k in range(0, 21):
            nav._fe.add_twist(t0 + k * 10_000_000, Twist2D(1.0, 0.0, 0.1))
        v = VehicleState(speed=1.0, yaw_rate=0.1, steer_actual=0.0, t_capture=t0 + 100_000_000)
        p = nav.pose_now(v)
        self.assertAlmostEqual(p.x, 0.11, delta=1e-4)        # 倍率 1.1
        self.assertAlmostEqual(p.yaw, 0.0, delta=1e-6)       # 読み 0.1 − ゼロ点 0.1

    def test_idle_calibrates_gyro_bias_while_standing_still(self):
        """LOCATE 中（`update()` を呼ばない）でも、止まっていればジャイロのゼロ点を学ぶ。"""
        from unittest import mock
        from raspi.auto import _slam2d_nav as mod
        nav = mod.Slam2dNav(resolution=0.05, size_m=8.0)
        clock = [100.0]
        with mock.patch.object(mod.time, "monotonic", lambda: clock[0]):
            for _ in range(60):
                clock[0] += 0.02
                nav.idle(yaw_rate=0.02, speed=0.0)
        self.assertGreater(nav._fe.motion._bias.still_updates, 10)
        self.assertAlmostEqual(nav._fe.motion.bias, 0.02, delta=0.002)

    def test_missing_g2opy_disables_loop_closure_and_keeps_running(self):
        from unittest import mock
        from raspi.auto._slam2d_nav import Slam2dNav
        real_import = __import__

        def fake_import(name, *a, **k):
            if name == "slam2d.pipeline" or name.startswith("slam2d.pipeline"):
                raise ImportError("g2opy が無い（テスト）")
            return real_import(name, *a, **k)

        with mock.patch("builtins.__import__", fake_import):
            nav = Slam2dNav(resolution=0.05, size_m=4.0, loop_closure=True)
        self.assertEqual(nav.loop_closures, 0)
        self.assertFalse(nav._backend_active)
        nav.reset()          # 再構築（planner の reset）でも落ちない


class TestSpeedProfileFloor(unittest.TestCase):
    def test_v_min_does_not_lift_speed_above_the_lateral_limit(self):
        """`v_min` は直線の下限。横の限界から決まる速度がそれより低い所はそちらを採る。"""
        from raspi.nav import raceline as rl
        t = np.linspace(0.0, 2.0 * np.pi, 120, endpoint=False)
        xy = np.c_[0.15 * np.cos(t), 0.15 * np.sin(t)]          # 半径 15cm（κ≈6.7）
        k = rl.speed_kappa(xy)
        kw = dict(v_max=3.0, v_min=0.8, a_lat=2.0, a_accel=2.8, a_brake=2.5)
        lim = np.sqrt(2.0 / np.maximum(k, 1e-6))
        self.assertLess(float(lim.max()), 0.8)                   # 前提: 横の限界が v_min より低い
        v = rl.speed_profile(xy, k, **kw)
        np.testing.assert_allclose(v, np.minimum(lim, 3.0), rtol=1e-6)
        va = rl.speed_profile(xy, k, **{**kw, "a_lat": np.full(len(xy), 2.0)})
        np.testing.assert_allclose(va, v, rtol=1e-6)

    def test_v_min_still_floors_a_gentle_stretch(self):
        from raspi.nav import raceline as rl
        t = np.linspace(0.0, 2.0 * np.pi, 240, endpoint=False)
        xy = np.c_[4.0 * np.cos(t), 2.0 * np.sin(t)]
        v = rl.speed_profile(xy, rl.speed_kappa(xy), v_max=3.0, v_min=0.35, a_lat=3.0,
                             a_accel=2.8, a_brake=2.5)
        self.assertGreaterEqual(float(v.min()), 0.35 - 1e-9)


class TestCrossCap(unittest.TestCase):
    """経路から壁の側へ外れたら減速する（`_cross_cap`）。"""

    def _planner(self):
        p = Slam2dRaceLine()
        p._joined = True
        return p

    def test_slows_when_off_the_path_whatever_the_steer(self):
        """★ 舵の状態は見ない（舵に余りがあるのに曲がりが足りないずれも壁へ向かう）。"""
        from types import SimpleNamespace
        p = self._planner()
        top = p.vehicle.max_steer
        prm = {"v_min": 0.35}
        v = vs(speed=2.0)
        self.assertAlmostEqual(p._cross_cap(SimpleNamespace(steer=top, cross_track=0.3, index=0), None, v, prm),
                               1.6, places=9)
        self.assertAlmostEqual(p._cross_cap(SimpleNamespace(steer=0.2 * top, cross_track=0.3, index=0), None, v,
                                            prm), 1.6, places=9)
        self.assertEqual(p._cross_cap(SimpleNamespace(steer=top, cross_track=0.05, index=0), None, v, prm),
                         math.inf)
        self.assertAlmostEqual(p._cross_cap(SimpleNamespace(steer=0.0, cross_track=0.3, index=0), None,
                                            vs(speed=0.1), prm), 0.35, places=9)
        p._joined = False                                  # 経路に乗るまでは合流の側に任せる
        self.assertEqual(p._cross_cap(SimpleNamespace(steer=0.0, cross_track=0.3, index=0), None, v, prm),
                         math.inf)

    def test_threshold_follows_the_wall_margin(self):
        """★ しきい値は壁からの余裕 × 0.8。余裕 0.08m なら 6.4cm で掛かる（以前の固定 0.15m は余裕より大きかった）。"""
        from types import SimpleNamespace
        p = self._planner()
        v = vs(speed=2.0)
        at = lambda c: SimpleNamespace(steer=0.0, cross_track=c, index=0)      # noqa: E731
        prm = {"v_min": 0.35, "line_margin": 0.08}
        self.assertEqual(p._cross_cap(at(0.060), None, v, prm), math.inf)
        self.assertLess(p._cross_cap(at(-0.066), None, v, prm), 2.0)
        self.assertEqual(p._cross_cap(at(0.10), None, v, {**prm, "line_margin": 0.15}), math.inf)

    def test_threshold_uses_the_margin_of_the_side_it_drifts_to(self):
        """左カーブ（反時計回りの円）では右が外側。外側の余裕 0.15m・内側 0.05m なら、外（右）へ 0.10m は掛からず、
        内（左）へ 0.06m は掛かる。"""
        from types import SimpleNamespace
        p = self._planner()
        from raspi.nav import raceline as rl_mod
        t = np.linspace(0.0, 2.0 * np.pi, 120, endpoint=False)
        xy = np.c_[1.5 * np.cos(t), 1.5 * np.sin(t)]
        path = rl_mod.RaceLine(xy=xy, v=np.full(len(xy), 2.0), kappa=rl_mod.curvature(xy, True),
                               length=float(2 * np.pi * 1.5), closed=True)
        prm = {"v_min": 0.35, "line_margin": 0.05, "line_margin_out": 0.15}
        v = vs(speed=2.0)
        self.assertEqual(p._cross_cap(SimpleNamespace(steer=0.0, cross_track=-0.10, index=10), path, v, prm),
                         math.inf)
        self.assertLess(p._cross_cap(SimpleNamespace(steer=0.0, cross_track=0.06, index=10), path, v, prm), 2.0)
        self.assertLess(p._cross_cap(SimpleNamespace(steer=0.0, cross_track=-0.13, index=10), path, v, prm), 2.0)


class TestCrossCapPredictsWall(unittest.TestCase):
    """地図に壁があれば、外れても車体が壁に当たる予想がなければ減速しない（`_cross_wall`。実機
    `surge_20261210_115306`: 広いヘアピンの外側へ外れて、壁まで 30cm 以上あるのに毎周 1.0m/s まで落ちた）。"""

    RES = 0.025

    def _planner(self, wall_y: float):
        from raspi.auto._slam2d_nav import occgrid_from_trinary
        from raspi.nav.raceline import RaceLine

        tri = np.ones((160, 200), dtype=np.uint8)                  # 4m×5m、全部空き
        tri[int(round((wall_y + 2.0) / self.RES)), :] = 2          # 経路と平行な右の壁
        p = Slam2dRaceLine()
        p.slam.replace_grid_for_race(occgrid_from_trinary(
            tri, resolution=self.RES, origin=(-1.0, -2.0), seq=1))
        p._joined = True
        xy = np.column_stack([np.linspace(0.0, 3.0, 31), np.zeros(31)])
        path = RaceLine(xy=xy, v=np.full(31, 2.0), kappa=np.zeros(31), length=3.0, closed=False)
        return p, path

    def _cap(self, wall_y: float, cross: float) -> float:
        from types import SimpleNamespace
        p, path = self._planner(wall_y)
        prm = {"v_min": 0.35, "line_margin": 0.10, "line_margin_out": 0.15}
        return p._cross_cap(SimpleNamespace(steer=0.0, cross_track=cross, index=5), path, vs(speed=2.0), prm)

    def test_no_slowdown_when_the_wall_is_far(self):
        """壁が 45cm 先なら、横偏差 20cm（余裕 × 0.8 の 8cm を大きく超える）でも落とさない。"""
        self.assertEqual(self._cap(-0.45, -0.20), math.inf)

    def test_slows_when_the_body_would_reach_the_wall(self):
        """壁が 20cm 先（車体の半幅 9cm を引くと余裕 約 11cm）なら、壁へ 12cm 外れると落とす。4cm なら落とさない。"""
        self.assertAlmostEqual(self._cap(-0.20, -0.12), 1.6, places=9)
        self.assertEqual(self._cap(-0.20, -0.04), math.inf)

    def test_drift_away_from_the_wall_does_not_slow(self):
        self.assertEqual(self._cap(-0.20, 0.12), math.inf)

    def test_wall_ahead_within_the_look_ahead(self):
        """今の位置ではなく、先（2m/s × 0.5s = 1m 以内）で壁に寄る所でも落とす。"""
        from raspi.auto._slam2d_nav import occgrid_from_trinary
        from types import SimpleNamespace
        from raspi.nav.raceline import RaceLine

        tri = np.ones((160, 200), dtype=np.uint8)
        tri[int(round((-0.45 + 2.0) / self.RES)), :] = 2            # 遠い壁
        x0 = int(round((1.2 + 1.0) / self.RES))
        tri[int(round((-0.20 + 2.0) / self.RES)), x0:] = 2           # x=1.2m から先は近い壁
        p = Slam2dRaceLine()
        p.slam.replace_grid_for_race(occgrid_from_trinary(tri, resolution=self.RES, origin=(-1.0, -2.0), seq=1))
        p._joined = True
        xy = np.column_stack([np.linspace(0.0, 3.0, 31), np.zeros(31)])
        path = RaceLine(xy=xy, v=np.full(31, 2.0), kappa=np.zeros(31), length=3.0, closed=False)
        prm = {"v_min": 0.35, "line_margin": 0.10}
        at = lambda i: SimpleNamespace(steer=0.0, cross_track=-0.12, index=i)      # noqa: E731
        self.assertLess(p._cross_cap(at(2), path, vs(speed=2.0), prm), 2.0)        # x=0.2m: 1m 先に近い壁
        self.assertEqual(p._cross_cap(at(2), path, vs(speed=0.2), prm), math.inf)  # 遅ければ 0.3m 先までしか見ない



class TestDropJobStopsRunningWork(unittest.TestCase):
    """B-8: 計算を捨てるとき、走っていれば（`cancel()` に失敗すれば）ワーカーごと止める。
    以前は `Slam2dRoute._abort_job` だけが止めていて、ライン計算中に地図を読み直すと古い計算が
    十数秒ワーカーをふさいだ。"""

    class _Job:
        def __init__(self, running: bool):
            self._running = running
            self.cancelled = False

        def done(self):
            return False

        def cancel(self):
            self.cancelled = not self._running
            return self.cancelled

    def _drop(self, name, running):
        from unittest import mock

        from raspi.auto import slam2d_raceline as mod
        pl = mod.Slam2dRaceLine()
        try:
            setattr(pl, name, self._Job(running))
            with mock.patch.object(mod, "kill_worker", return_value=True) as kill:
                pl._drop_job(name)
            self.assertIsNone(getattr(pl, name))
            return kill
        finally:
            pl.close()

    def test_running_job_kills_its_worker(self):
        self.assertEqual(self._drop("_line_job", True).call_args_list[0].args, (False,))
        self.assertEqual(self._drop("_stop_job", True).call_args_list[0].args, (True,))   # 急ぎのワーカー

    def test_pending_job_is_only_cancelled(self):
        self._drop("_line_job", False).assert_not_called()

    def test_close_stops_a_running_line_job(self):
        from unittest import mock

        from raspi.auto import slam2d_raceline as mod
        pl = mod.Slam2dRaceLine()
        pl._line_job = self._Job(True)
        with mock.patch.object(mod, "kill_worker", return_value=True) as kill:
            pl.close()
        kill.assert_called_once_with(False)


class TestKillWorker(unittest.TestCase):
    """`kill_worker` は 3.14 の `terminate_workers` があれば使い、無ければ私的属性 `_processes` で止める。"""

    def test_prefers_terminate_workers(self):
        from unittest import mock

        from raspi.auto import slam2d_raceline as mod
        w = mock.Mock(spec=["terminate_workers", "shutdown"])
        with mock.patch.dict(mod._WORKERS, {False: w}, clear=False):
            self.assertTrue(mod.kill_worker(False))
            self.assertNotIn(False, mod._WORKERS)
        w.terminate_workers.assert_called_once_with()

    def test_thread_worker_cannot_be_stopped(self):
        from concurrent.futures import ThreadPoolExecutor
        from unittest import mock

        from raspi.auto import slam2d_raceline as mod
        w = ThreadPoolExecutor(max_workers=1)
        with mock.patch.dict(mod._WORKERS, {False: w}, clear=False):
            self.assertFalse(mod.kill_worker(False))
