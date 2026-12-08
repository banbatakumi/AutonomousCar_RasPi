"""校正の解析が車両の寸法・質量を `vehicle.toml` から取っているか（レビュー B-13）。

以前の直書き（半径 0.030m・ホイールベース 0.23m・質量 2.0kg）と今の toml は一致しているので、解析の結果は
変わらない——それを値で確かめ、各解析が直書きでなく共通の値（`vehicle_consts`）を使っていることを確かめる。
"""

from __future__ import annotations

import re
import unittest
from pathlib import Path

from raspi.core.vehicle import Vehicle, read_toml
from tools.calib import encoder, slip_gains, speed, steer, torque_scale, tyre, vehicle_consts, wheel

_CALIB = Path(__file__).resolve().parents[1]


class TestVehicleConsts(unittest.TestCase):
    def test_values_come_from_toml(self):
        v = Vehicle.load()
        self.assertEqual(vehicle_consts.WHEELBASE_M, v.wheelbase)
        self.assertEqual(vehicle_consts.WHEEL_RADIUS_M, v.wheel_radius)
        self.assertEqual(vehicle_consts.MASS_KG, float(read_toml()["mass"]))

    def test_same_as_former_hardcoded_values(self):
        """直書きしていた値と同じ（＝この変更で今の解析結果は変わらない）。toml を直したらこのテストも直す。"""
        self.assertEqual(vehicle_consts.WHEELBASE_M, 0.23)
        self.assertEqual(vehicle_consts.WHEEL_RADIUS_M, 0.03)
        self.assertEqual(vehicle_consts.MASS_KG, 2.0)
        self.assertAlmostEqual(speed.G_NOMINAL, 1.0 / (0.03 * 2.0))

    def test_modules_use_shared_values(self):
        self.assertIs(steer.WHEELBASE_M, vehicle_consts.WHEELBASE_M)
        for mod in (encoder, speed, slip_gains, torque_scale):
            self.assertIs(mod.WHEEL_RADIUS_M, vehicle_consts.WHEEL_RADIUS_M, mod.__name__)
        self.assertIs(speed.MASS_KG, vehicle_consts.MASS_KG)
        self.assertIs(wheel.R, vehicle_consts.WHEEL_RADIUS_M)
        self.assertIs(tyre.R, vehicle_consts.WHEEL_RADIUS_M)

    def test_no_hardcoded_vehicle_constants_left(self):
        """解析のコードに寸法・質量の直書き（`= 0.03`・`= 0.23`・`= 2.0` の定数定義）が戻っていない。"""
        pat = re.compile(r"^\s*(WHEEL_RADIUS_M|WHEELBASE_M|MASS_KG|R|r)\s*=\s*[0-9.]+\s*(#.*)?$", re.M)
        for p in sorted(_CALIB.glob("*.py")):
            if p.name in ("vehicle_consts.py", "simcar.py"):    # simcar は試験用の車の真値（解析ではない）
                continue
            self.assertIsNone(pat.search(p.read_text(encoding="utf-8")), p.name)

    def test_gains_unchanged(self):
        """TC・ABS のゲインの式の値が以前（半径 0.030 直書き）と同じ。"""
        J = 2.0e-5
        g = slip_gains.gains_for_inertia(J)
        self.assertAlmostEqual(g["tc_kp_nm_per_m_s"], float(f"{120.0 * J / 0.030:.5g}"))
        self.assertAlmostEqual(torque_scale.torque_scale(16.0, J, 2.0),
                               0.030 * 2.0 / (1 / 16.0 - 2 * J / 0.030))


if __name__ == "__main__":
    unittest.main()
