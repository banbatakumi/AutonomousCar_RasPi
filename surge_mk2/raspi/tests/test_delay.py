"""指令の遅れの見積もり（`raspi/nav/delay.py`）のテスト。slam2d 系と e2e 系で同じ式を使うこと（レビュー VC-4）。"""

import unittest
from types import SimpleNamespace

from raspi.auto.base import CMD_HZ
from raspi.nav.delay import CMD_LATENCY_DEFAULT_S, cmd_delay, cmd_latency, ref_lead, steer_delay


def _veh(latency=0.0, steer=0.05, ff=0.02):
    return SimpleNamespace(control_latency_s=latency, steer_delay_s=steer, speed_ff_filter_s=ff)


class TestDelay(unittest.TestCase):
    def test_unidentified_latency_uses_the_default(self):
        self.assertEqual(cmd_latency(_veh(0.0)), CMD_LATENCY_DEFAULT_S)
        self.assertEqual(cmd_latency(_veh(0.035)), 0.035)

    def test_formulas(self):
        v = _veh(0.03, 0.05, 0.02)
        self.assertAlmostEqual(steer_delay(v), 0.08)
        self.assertAlmostEqual(cmd_delay(v, CMD_HZ), 0.5 / CMD_HZ + 0.03)
        self.assertAlmostEqual(ref_lead(v, CMD_HZ), 0.5 / CMD_HZ + 0.03 + 0.02)

    def test_planners_use_the_same_delay(self):
        """slam2d（Pure Pursuit・MPC）と e2e_fusion の遅延補償・リード時間が同じ値になる。"""
        from raspi.auto.e2e_fusion import E2EFusion
        from raspi.auto.slam2d_raceline import Slam2dRaceLine, mpc_config, pursuit_config
        e2e = E2EFusion()
        p = E2EFusion.merged({})
        sl = Slam2dRaceLine()
        try:
            ps = Slam2dRaceLine.merged({})
            want = steer_delay(sl.vehicle)
            self.assertEqual(pursuit_config(ps, sl.vehicle).delay_s, want)
            self.assertEqual(mpc_config(ps, sl.vehicle).delay_s, want)
            self.assertEqual(e2e._pursuit(p).delay_s, want)
            self.assertEqual(e2e._mpc_config(p).delay_s, want)
            self.assertEqual(sl._ref_lead(), ref_lead(e2e.vehicle, CMD_HZ))
        finally:
            sl.close()


if __name__ == "__main__":
    unittest.main()
