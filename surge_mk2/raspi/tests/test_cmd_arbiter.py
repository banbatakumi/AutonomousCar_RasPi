"""`raspi/nodes/telemetry/cmd_arbiter.py`（`/cmd` に出す指令の決定。レビュー A-1）の単体テスト。

`TelemetryServer` を組まずに、入力（GUI の指令と受信時刻・`auto/cmd`・E-Stop・engage・`vehicle_state` の
速さと古さ・時刻）だけを渡して出力（`Decision`）を見る。サーバ経由の振る舞いは
`test_cmd_path.py`・`test_auto.py`・`test_telemetry_node.py` が見ている。

    python3 -m pytest raspi/tests/test_cmd_arbiter.py
"""

from __future__ import annotations

import math
import random
import unittest

import msgspec

from raspi.auto.base import RELEASE_STOP_TAG
from raspi.msgs import DriveCmd
from raspi.msgs.types import SYSTEM_CMD_SOURCES
from raspi.nodes.telemetry.cmd_arbiter import (
    CMD_LATE_RELEASE_NS,
    CMD_SPARSE_GAP_NS,
    HANDOVER_BRIDGE_NS,
    HANDOVER_DECEL_M_S2,
    VS_STALE_NS,
    ArbiterLimits,
    CmdArbiter,
)

MS = 1_000_000
LIMITS = ArbiterLimits(cmd_deadman_ms=150.0, auto_link_grace_ms=5000.0,
                       auto_cmd_stale_ms=200.0, speed_ramp_max_m_s2=3.0)
T0 = 100 * 1_000_000_000          # 時刻の起点（0 は「未設定」の意味を持つ所があるので避ける）


def gui(**kw) -> DriveCmd:
    base = dict(mode=1, arm=True, source="gui:t")
    base.update(kw)
    return DriveCmd(**base)


def auto(now: int, *, age_ns: int = 0, **kw) -> DriveCmd:
    base = dict(mode=2, arm=True, source="planning:route", target_speed=1.5, target_steer=0.2)
    base.update(kw)
    a = DriveCmd(**base)
    a.t_pub = now - age_ns
    return a


class _Rig:
    """`CmdArbiter` に入力を流す小さな台。engage・`auto/cmd`・車速を持ち、`decide` の引数にする。"""

    def __init__(self) -> None:
        self.arb = CmdArbiter(LIMITS)
        self.auto_mode = ""
        self.engaged = False
        self.auto: DriveCmd | None = None
        self.vs_speed: float | None = 0.0
        self.vs_age_ns = 0

    def feed(self, cmd: DriveCmd, now: int, t_client=None):
        return self.arb.accept_gui_cmd(cmd, t_client, now)

    def decide(self, now: int):
        d = self.arb.decide(now, auto_mode=self.auto_mode, auto_engaged=self.engaged, auto=self.auto,
                            vs_speed=self.vs_speed, vs_age_ns=self.vs_age_ns)
        if d.disengage:
            self.engaged = False
        return d


class TestDeadman(unittest.TestCase):
    def test_nobody_driving_is_an_explicit_disarm(self):
        d = _Rig().decide(T0)
        self.assertEqual((d.cmd.mode, d.cmd.arm, d.cmd.source), (0, False, "deadman"))
        self.assertIn(d.cmd.source, SYSTEM_CMD_SOURCES)
        self.assertFalse(d.status)               # 途絶の「切れ目」ではない（もともと居ない）

    def test_live_cmd_passes_then_expires_once(self):
        r = _Rig()
        r.feed(gui(target_speed=0.5), T0)
        self.assertEqual(r.decide(T0 + 10 * MS).cmd.source, "gui:t")
        self.assertEqual(r.decide(T0 + LIMITS.cmd_deadman_ns).cmd.source, "gui:t")    # ちょうどは生きている
        d = r.decide(T0 + LIMITS.cmd_deadman_ns + 1)
        self.assertEqual(d.cmd.source, "deadman")
        self.assertTrue(d.status)
        self.assertEqual(r.arb.deadman_trips, 1)
        r.decide(T0 + LIMITS.cmd_deadman_ns + 2)                                     # 切れ目は1回だけ数える
        self.assertEqual(r.arb.deadman_trips, 1)

    def test_passed_cmd_is_a_copy(self):
        """送る指令は `last_cmd` そのものではない（`pub.send` が `seq`/`t_pub` を押すと変化判定が壊れる）。"""
        r = _Rig()
        c = gui(target_speed=0.5)
        r.feed(c, T0)
        out = r.decide(T0).cmd
        self.assertIsNot(out, c)
        self.assertEqual(out, c)

    def test_auto_rides_through_link_gap_then_disengages(self):
        r = _Rig()
        r.auto_mode, r.engaged = "slam2d_route", True
        r.feed(gui(mode=2), T0)
        gap = LIMITS.cmd_deadman_ns * 4
        r.auto = auto(T0 + gap)
        d = r.decide(T0 + gap)
        self.assertEqual((d.cmd.mode, d.cmd.arm, d.cmd.source), (2, True, "auto:slam2d_route"))
        self.assertFalse(d.disengage)
        d = r.decide(T0 + LIMITS.auto_link_grace_ns + 1)
        self.assertEqual(d.cmd.source, "deadman")
        self.assertTrue(d.disengage)              # 回線が戻っても人の engage まで走らない
        self.assertFalse(r.engaged)

    def test_manual_mode_does_not_get_the_auto_grace(self):
        r = _Rig()
        r.auto_mode, r.engaged = "slam2d_route", True
        r.feed(gui(mode=1, target_speed=0.5), T0)
        d = r.decide(T0 + LIMITS.cmd_deadman_ns * 4)
        self.assertEqual(d.cmd.source, "deadman")
        self.assertFalse(d.disengage)

    def test_grace_is_never_shorter_than_deadman(self):
        lim = ArbiterLimits(cmd_deadman_ms=150.0, auto_link_grace_ms=10.0,
                            auto_cmd_stale_ms=200.0, speed_ramp_max_m_s2=3.0)
        self.assertEqual(lim.auto_link_grace_ns, lim.cmd_deadman_ns)


class TestGuiCmdAdmission(unittest.TestCase):
    def test_relay_only_when_the_content_changes(self):
        r = _Rig()
        self.assertTrue(r.feed(gui(target_speed=0.5), T0).relay)
        r.decide(T0)
        self.assertFalse(r.feed(gui(target_speed=0.5), T0 + 20 * MS).relay)   # 同じ中身は定期送信に任せる
        self.assertTrue(r.feed(gui(target_speed=0.6), T0 + 40 * MS).relay)
        self.assertEqual(r.arb.last_cmd_ns, T0 + 40 * MS)

    def test_first_cmd_after_a_deadman_is_relayed_even_if_equal(self):
        r = _Rig()
        r.feed(gui(target_speed=0.5), T0)
        r.decide(T0 + LIMITS.cmd_deadman_ns + 1)                              # デッドマン
        self.assertTrue(r.feed(gui(target_speed=0.5), T0 + LIMITS.cmd_deadman_ns + 2).relay)

    def test_late_go_is_dropped_and_stop_is_not(self):
        r = _Rig()
        r.feed(gui(), T0, t_client=T0 / 1e6)                                  # 基準（いちばん速く届いた）
        late = T0 + 20 * MS
        v = r.feed(gui(target_speed=1.0), late, t_client=late / 1e6 - 500)    # 500ms 遅れの「走れ」
        self.assertFalse(v.relay)
        self.assertEqual(r.arb.stale_cmds, 1)
        self.assertEqual(r.arb.last_cmd.target_speed, 0.0)
        v = r.feed(gui(mode=0, arm=False), late + MS, t_client=late / 1e6 - 500)   # 遅れた「止まれ」は通す
        self.assertTrue(v.relay)
        self.assertFalse(r.arb.last_cmd.arm)

    def test_persistent_lateness_releases_control(self):
        r = _Rig()
        r.feed(gui(), T0, t_client=T0 / 1e6)
        t = T0 + 20 * MS
        self.assertFalse(r.feed(gui(), t, t_client=t / 1e6 - 500).release)
        t2 = t + CMD_LATE_RELEASE_NS
        self.assertTrue(r.feed(gui(), t2, t_client=t2 / 1e6 - 3000).release)

    def test_sparse_go_is_dropped_once(self):
        r = _Rig()
        r.feed(gui(), T0)
        t = T0 + CMD_SPARSE_GAP_NS + 1
        self.assertFalse(r.feed(gui(target_speed=1.0), t).relay)
        self.assertEqual(r.arb.sparse_cmds, 1)
        self.assertTrue(r.feed(gui(target_speed=1.0), t + 20 * MS).relay)     # 50Hz に戻れば次から通る

    def test_old_gui_without_t_is_not_judged_late(self):
        self.assertEqual(CmdArbiter(LIMITS).lateness_ms(None, T0), 0.0)
        self.assertEqual(CmdArbiter(LIMITS).lateness_ms(True, T0), 0.0)
        self.assertEqual(CmdArbiter(LIMITS).lateness_ms(math.nan, T0), 0.0)

    def test_reset_operator_forgets_the_previous_driver(self):
        r = _Rig()
        r.feed(gui(), T0, t_client=1.0)
        r.arb.reset_operator()
        self.assertIsNone(r.arb.last_cmd)
        self.assertIsNone(r.arb.clock_base_ms)
        self.assertEqual(r.arb.prev_cmd_arrival_ns, 0)
        self.assertEqual(r.decide(T0).cmd.source, "deadman")


class TestEstopHold(unittest.TestCase):
    def test_hold_until_arm_is_dropped_then_raised(self):
        r = _Rig()
        r.feed(gui(target_speed=1.0), T0)
        r.arb.estop()
        self.assertEqual(r.decide(T0).cmd.source, "deadman")                  # 指令は捨ててある
        r.feed(gui(target_speed=1.0, light_mode=2), T0 + 20 * MS)             # ARM を保持したまま取り直した
        d = r.decide(T0 + 20 * MS)
        self.assertEqual((d.cmd.arm, d.cmd.target_speed, d.cmd.source), (False, 0.0, "estop_hold"))
        self.assertEqual(d.cmd.light_mode, 2)                                 # 灯火は通す
        self.assertIn(d.cmd.source, SYSTEM_CMD_SOURCES)
        r.feed(gui(arm=False), T0 + 40 * MS)                                  # 人が ARM を外した
        self.assertFalse(r.arb.estop_hold)
        r.feed(gui(target_speed=1.0), T0 + 60 * MS)
        self.assertEqual(r.decide(T0 + 60 * MS).cmd.source, "gui:t")

    def test_hold_beats_auto_merge(self):
        r = _Rig()
        r.auto_mode, r.engaged = "ftg", True
        r.arb.estop()
        r.feed(gui(mode=2), T0)
        r.auto = auto(T0)
        self.assertEqual(r.decide(T0).cmd.source, "estop_hold")

    def test_estop_rising_edge(self):
        arb = CmdArbiter(LIMITS)
        self.assertEqual([arb.estop_rising(a) for a in (False, True, True, False, True)],
                         [False, True, False, False, True])


class TestVsStale(unittest.TestCase):
    def test_stale_vehicle_state_drops_arm(self):
        r = _Rig()
        r.feed(gui(target_speed=1.0, horn=True), T0)
        r.vs_age_ns = VS_STALE_NS + 1
        d = r.decide(T0)
        self.assertEqual((d.cmd.arm, d.cmd.target_speed, d.cmd.source), (False, 0.0, "vs_stale"))
        self.assertTrue(d.cmd.horn)
        self.assertIn(d.cmd.source, SYSTEM_CMD_SOURCES)
        r.vs_age_ns = VS_STALE_NS
        self.assertEqual(r.decide(T0).cmd.source, "gui:t")

    def test_unknown_age_is_not_stale(self):
        r = _Rig()
        r.feed(gui(), T0)
        r.vs_age_ns = -1                         # 来ていない・測れない（io_node 自身の FAULT に任せる）
        self.assertEqual(r.decide(T0).cmd.source, "gui:t")

    def test_stale_beats_estop_hold_and_auto(self):
        r = _Rig()
        r.auto_mode, r.engaged = "ftg", True
        r.arb.estop()
        r.feed(gui(mode=2), T0)
        r.auto = auto(T0)
        r.vs_age_ns = VS_STALE_NS + 1
        self.assertEqual(r.decide(T0).cmd.source, "vs_stale")


class TestMergeAuto(unittest.TestCase):
    def _merge(self, a: DriveCmd | None, g: DriveCmd | None = None, now: int = T0):
        arb = CmdArbiter(LIMITS)
        return arb, arb.merge_auto(g or gui(mode=2, light_mode=2, accel_limit=6.0), now,
                                   auto_mode="ftg", auto=a)

    def test_speed_and_steer_from_planner_rest_from_gui(self):
        _, out = self._merge(auto(T0, target_speed=0.4, target_steer=0.3))
        self.assertEqual((out.target_speed, out.target_steer, out.mode), (0.4, 0.3, 2))
        self.assertEqual(out.light_mode, 2)
        self.assertEqual(out.source, "auto:ftg")

    def test_stale_idle_or_nan_brakes_and_holds_the_last_steer(self):
        for bad in (auto(T0, age_ns=LIMITS.auto_cmd_stale_ns + 1),
                    auto(T0, mode=0, arm=False, source="planning:idle"),
                    auto(T0, target_speed=math.nan),
                    None):
            arb = CmdArbiter(LIMITS)
            arb.merge_auto(gui(mode=2), T0, auto_mode="ftg", auto=auto(T0, target_steer=0.25))
            out = arb.merge_auto(gui(mode=2, brake_torque=0.3), T0, auto_mode="ftg", auto=bad)
            self.assertTrue(out.brake)
            self.assertEqual((out.target_speed, out.target_steer, out.brake_torque), (0.0, 0.25, 0.0))
            self.assertEqual(out.source, "auto:ftg:stale")
            self.assertEqual(arb.auto_stalls, 1)
            self.assertTrue(arb.take_status())
            arb.merge_auto(gui(mode=2), T0, auto_mode="ftg", auto=bad)        # 続いている間は数えない
            self.assertEqual(arb.auto_stalls, 1)

    def test_accel_limit_takes_the_tighter_and_is_capped(self):
        _, out = self._merge(auto(T0, accel_limit=1.6))
        self.assertEqual(out.accel_limit, 1.6)
        _, out = self._merge(auto(T0, accel_limit=12.0), gui(mode=2, accel_limit=0.0))
        self.assertEqual(out.accel_limit, LIMITS.speed_ramp_max_m_s2)

    def test_human_brake_always_passes_and_stronger_torque_wins(self):
        _, out = self._merge(auto(T0, brake=False), gui(mode=2, brake=True))
        self.assertTrue(out.brake)
        _, out = self._merge(auto(T0, brake=True, brake_torque=0.2), gui(mode=2, brake=True, brake_torque=0.5))
        self.assertEqual(out.brake_torque, 0.5)
        _, out = self._merge(auto(T0, brake=True, brake_torque=0.2), gui(mode=2, brake=True, brake_torque=0.0))
        self.assertEqual(out.brake_torque, 0.0)                               # 0 = STM32 の最大

    def test_lights_are_ored_and_torque_launch_come_only_from_planner(self):
        _, out = self._merge(auto(T0, passing=True), gui(mode=2, winker_left=True, torque_mode=True,
                                                         target_torque=0.1, launch=True))
        self.assertTrue(out.passing and out.winker_left)
        self.assertFalse(out.torque_mode or out.launch)
        self.assertEqual(out.target_torque, 0.0)


class TestHandover(unittest.TestCase):
    def _riding(self) -> _Rig:
        """自律で走っている途中（直前の `/cmd` が自律の指令）。"""
        r = _Rig()
        r.auto_mode, r.engaged = "slam2d_route", True
        r.vs_speed = 2.5
        r.feed(gui(mode=2), T0)
        r.auto = auto(T0, target_steer=0.2)
        self.assertEqual(r.decide(T0).cmd.source, "auto:slam2d_route")
        return r

    def test_disengage_while_moving_brakes_with_the_last_steer(self):
        r = self._riding()
        r.engaged = False
        r.auto = None
        d = r.decide(T0 + 10 * MS)
        self.assertEqual(d.cmd.source, "handover")
        self.assertTrue(d.cmd.brake)
        self.assertEqual((d.cmd.target_speed, d.cmd.target_steer), (0.0, 0.2))
        self.assertTrue(d.status)
        self.assertEqual(r.arb.handover_stops, 1)

    def test_ends_when_stopped_and_reports_it(self):
        r = self._riding()
        r.engaged = False
        r.auto = None
        r.decide(T0 + 10 * MS)
        r.vs_speed = 0.0
        d = r.decide(T0 + 20 * MS)
        self.assertEqual(d.cmd.source, "gui:t")
        self.assertIsNone(r.arb.handover_steer)
        self.assertTrue(d.status)

    def test_ends_when_the_human_accelerates(self):
        r = self._riding()
        r.engaged = False
        r.feed(gui(mode=1, target_speed=0.8), T0 + 10 * MS)
        self.assertEqual(r.decide(T0 + 10 * MS).cmd.source, "gui:t")

    def test_not_after_manual_driving(self):
        r = _Rig()
        r.vs_speed = 2.5
        r.feed(gui(mode=1), T0)
        self.assertEqual(r.decide(T0).cmd.source, "gui:t")                   # 自律を送っていなければ受け渡し無し

    def test_borrows_the_release_stop_path(self):
        r = self._riding()
        r.engaged = False
        r.auto = auto(T0 + 10 * MS, source="planning:route" + RELEASE_STOP_TAG, target_steer=0.15,
                      accel_limit=2.5, brake=False)
        d = r.decide(T0 + 10 * MS)
        self.assertEqual(d.cmd.source, "handover:path")
        self.assertEqual((d.cmd.target_steer, d.cmd.accel_limit, d.cmd.brake), (0.15, 2.5, False))

    def test_bridge_until_release_stop_arrives(self):
        r = self._riding()
        r.engaged = False
        r.auto = auto(T0 + 10 * MS, target_steer=0.18)                       # まだ普通の自律の指令
        d = r.decide(T0 + 10 * MS)
        self.assertEqual(d.cmd.source, "handover:path")
        self.assertEqual(d.cmd.accel_limit, HANDOVER_DECEL_M_S2)
        t = T0 + 10 * MS + HANDOVER_BRIDGE_NS + 1
        r.arb.last_cmd_ns = t                                                # GUI は 50Hz で送り続けている
        r.auto = auto(t, target_steer=0.18)
        d = r.decide(t)
        self.assertEqual(d.cmd.source, "handover")                           # つなぎを過ぎたら最大制動

    def test_human_steer_is_used(self):
        r = self._riding()
        r.engaged = False
        r.auto = None
        r.feed(gui(mode=1, target_steer=-0.1), T0 + 10 * MS)
        self.assertEqual(r.decide(T0 + 10 * MS).cmd.target_steer, -0.1)


class TestAutoChanged(unittest.TestCase):
    def test_only_changes_trigger(self):
        arb = CmdArbiter(LIMITS)
        a = auto(T0)
        self.assertTrue(arb.auto_changed(a))
        self.assertFalse(arb.auto_changed(auto(T0 + 20 * MS)))               # t_pub だけ違う
        self.assertTrue(arb.auto_changed(auto(T0, fw_overrides={"tc": 0.0})))


class TestDeterminism(unittest.TestCase):
    """時刻を全部引数で受けるので、同じ入力列には同じ出力列を返す（切り出しの前後比較の土台）。"""

    def _run(self, seed: int) -> list:
        rnd = random.Random(seed)
        r = _Rig()
        r.auto_mode = "ftg"
        now = T0
        out = []
        for _ in range(3000):
            now += rnd.choice([1, 20, 20, 20, 170, 400]) * MS
            e = rnd.random()
            if e < 0.4:
                r.feed(gui(mode=rnd.choice([0, 1, 2]), arm=rnd.random() < 0.8,
                           target_speed=rnd.choice([0.0, 1.0])), now, t_client=now / 1e6)
            elif e < 0.45:
                r.arb.estop()
            elif e < 0.55:
                r.engaged = rnd.random() < 0.6
            elif e < 0.7:
                r.auto = auto(now, age_ns=rnd.choice([0, 300 * MS]), target_steer=rnd.uniform(-0.3, 0.3))
            elif e < 0.8:
                r.vs_speed = rnd.choice([0.0, 2.0])
                r.vs_age_ns = rnd.choice([0, 0, 0, VS_STALE_NS + 1])
            d = r.decide(now)
            out.append((msgspec.structs.asdict(d.cmd), d.disengage, d.status))
        return out

    def test_same_inputs_same_outputs(self):
        self.assertEqual(self._run(3), self._run(3))
        sources = {c["source"].split(":")[0] for c, _, _ in self._run(3)}
        self.assertTrue({"deadman", "gui", "auto", "estop_hold", "vs_stale", "handover"} <= sources, sources)


if __name__ == "__main__":
    unittest.main()
