"""ファームに手で写してある物理定数・同定値・ファームの定数の写しが、正と食い違っていないか。

ファームは `config/vehicle.toml` を読めないので、車体寸法・同定値の一部を `#define` で持っている。
逆に Pi 側（toml・シムの `SpeedController`）はファームの定数を写している。どちらも片方だけ直すと
黙って食い違う（シムと実機が別の車になる・自動停止の距離が実車と合わない）ので、ここで突き合わせる。
ファームのリポジトリ（`tools/fwsim/fw.py` の `FW_DIR`）が無ければ飛ばす。

    cd surge_mk2 && .venv/bin/python -m pytest tools/fwsim/tests/test_fw_constants.py -q
"""

from __future__ import annotations

import re
import sys
import tomllib
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from raspi.auto.base import CMD_HZ  # noqa: E402
from raspi.core.vehicle import DEFAULT_PATH  # noqa: E402
from sim.vehicle import SpeedController  # noqa: E402
from tools.fwsim import scenarios as S  # noqa: E402
from tools.fwsim.fw import FW_DIR, OUT, Firmware, skip_unless_fw  # noqa: E402
from tools.fwsim.plant import NOMINAL  # noqa: E402

HEADERS = ("src/control/drive.h", "src/vehicle/vehicle.h", "src/sensing/lidar.h", "src/control/speed_kf.h",
           "src/control/auto_stop_path.h", "src/comm/ras_link.h", "lib/ultrasonic/ultrasonic.h")

_DEFINE = re.compile(r"^\s*#define\s+([A-Z][A-Z0-9_]*)\s+(.+)$")
_NUM_SUFFIX = re.compile(r"(?<=[0-9.])[fFuU]+\b")
_IDENT = re.compile(r"\b[A-Z][A-Z0-9_]*\b")


def fw_defines(fw_dir: Path) -> dict[str, str]:
    """`HEADERS` の `#define NAME 式`（行継続・行末コメントを畳んだもの）。"""
    out: dict[str, str] = {}
    for rel in HEADERS:
        text = (fw_dir / rel).read_text(encoding="utf-8").replace("\\\n", " ")
        for line in text.splitlines():
            m = _DEFINE.match(line.split("//")[0])
            if m:
                out[m.group(1)] = m.group(2).strip()
    return out


def fw_value(defines: dict[str, str], name: str, _depth: int = 0) -> float:
    """マクロを数値へ展開する（四則演算と括弧だけの式）。"""
    if _depth > 10:
        raise ValueError(f"{name}: 展開が深すぎる")
    expr = _NUM_SUFFIX.sub("", defines[name])
    expr = _IDENT.sub(lambda m: repr(fw_value(defines, m.group(0), _depth + 1)), expr)
    if not re.fullmatch(r"[0-9eE.+\-*/() ]+", expr):
        raise ValueError(f"{name}: 数式でない（{defines[name]}）")
    return float(eval(expr, {"__builtins__": {}}))  # noqa: S307  上の正規表現で数式だけに絞ってある


@skip_unless_fw(HEADERS[0])
class TestFirmwareConstants(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = fw_defines(FW_DIR)
        with open(DEFAULT_PATH, "rb") as fp:
            cls.toml = tomllib.load(fp)

    def fw(self, name: str) -> float:
        return fw_value(self.d, name)

    def assertSame(self, fw_name: str, value: float, tol: float = 1e-6):
        self.assertLessEqual(abs(self.fw(fw_name) - float(value)), tol,
                             f"ファームの {fw_name} = {self.fw(fw_name):.6g} と正の値 {float(value):.6g} が食い違う")

    def test_geometry_matches_vehicle_toml(self):
        t = self.toml
        self.assertSame("DRIVE_WHEELBASE_M", t["wheelbase"])
        self.assertSame("DRIVE_REAR_TRACK_M", t["track"])
        self.assertSame("DRIVE_FRONT_WHEEL_RADIUS_M", t["wheel_radius"])
        self.assertSame("DRIVE_REAR_WHEEL_RADIUS_M", t["wheel_radius"])
        xs = [p[0] for p in t["footprint"]]
        self.assertSame("VEHICLE_BODY_FRONT_X_M", max(xs))
        self.assertSame("VEHICLE_BODY_REAR_X_M", min(xs))
        self.assertSame("VEHICLE_BODY_HALF_WIDTH_M", max(abs(p[1]) for p in t["footprint"]))
        s = t["sensors"]
        self.assertSame("VEHICLE_LIDAR_X_M", s["lidar"]["x"])
        self.assertEqual(float(s["lidar"]["y"]), 0.0, "自動停止の矩形は LiDAR の y オフセットを 0 と仮定している")
        self.assertSame("VEHICLE_ULTRASONIC_FRONT_X_M", s["us_front"]["x"])
        self.assertSame("VEHICLE_ULTRASONIC_REAR_X_M", s["us_rear"]["x"])

    def test_auto_stop_offsets_follow_geometry(self):
        self.assertAlmostEqual(self.fw("VEHICLE_AUTO_STOP_ULTRASONIC_FRONT_OFFSET_CM"), 4.0, places=4)
        self.assertAlmostEqual(self.fw("VEHICLE_AUTO_STOP_ULTRASONIC_REAR_OFFSET_CM"), 3.0, places=4)
        self.assertAlmostEqual(self.fw("VEHICLE_AUTO_STOP_HALF_WIDTH_M"), 0.15, places=6)

    def test_brake_values_are_runtime_params(self):
        """制動の減速度と MD のトルクの遅れはファームが値を持たない（★v0.29、CONFIG_SET で Pi が送る）。

        Pi 側は `[limits] abs_brake_decel_m_s2`（校正 9）と `[control.plant] md_delay_s + md_tau_s`（校正 6）から作り
        （`control_params.DERIVED`）、DISARM 後の制動の上限は同じ式（`disarm_brake_timeout_s`）で io_node・シムも使う"""
        from raspi.core import control_params as cp
        from tools.fwsim.fw import param_table
        for name in ("VEHICLE_BRAKE_DECEL_M_S2", "VEHICLE_MD_TORQUE_TAU_S", "VEHICLE_AUTO_STOP_DECEL_M_S2",
                     "VEHICLE_AUTO_STOP_DELAY_S", "VEHICLE_DISARM_BRAKE_TIMEOUT_S"):
            with self.subTest(name=name):
                self.assertNotIn(name, self.d, "ファームに写しを戻さない（Pi の vehicle.toml が唯一の定義）")
        table = param_table(FW_DIR)
        for key in cp.DERIVED:
            with self.subTest(key=key):
                self.assertIn(key, table)
                self.assertEqual(table[key].id, cp.CONTROL_PARAM_IDS[key])
        self.assertSame("DRIVE_MAX_SPEED_M_S", cp.STM32_MAX_SPEED_M_S)
        self.assertSame("VEHICLE_STOP_TIME_MARGIN", cp.STOP_TIME_MARGIN)

    def test_firmware_constants_copied_to_the_pi(self):
        dyn = self.toml["dynamics"]
        self.assertSame("DRIVE_LPF_TAU_FRONT_S", dyn["speed_filter_s"])
        self.assertSame("DRIVE_SPEED_FF_TAU_S", dyn["speed_ff_filter_s"])
        self.assertSame("DRIVE_HOST_COMMAND_PERIOD_S", 1.0 / CMD_HZ)
        self.assertSame("DRIVE_MAX_TORQUE_NM", dyn["speed_torque_max_nm"] / dyn["drive_ratio"])

    def test_torque_limit_is_the_same_everywhere(self):
        """1 輪のトルク上限は `convert.MAX_TARGET_TORQUE_NM` が Pi 側の唯一の定義。ファーム（`DRIVE_MAX_TORQUE_NM`）・
        GUI（`generated/vehicle.ts` の `DRIVE_FALLBACK`）・toml の `speed_torque_max_nm`（2 輪分）・シムの写しがこれと一致する。
        食い違うと、片方が黙ってクランプして「スライダを上げても効きが変わらない」・ファームが MD を使えないと判断する。"""
        from raspi.msgs import convert
        from sim import stm32 as sim_stm32
        from sim.vehicle import VehicleModel
        limit = convert.MAX_TARGET_TORQUE_NM
        self.assertSame("DRIVE_MAX_TORQUE_NM", limit)
        self.assertSame("DRIVE_MAX_BRAKE_TORQUE_NM", convert.MAX_BRAKE_TORQUE_NM)
        self.assertAlmostEqual(self.toml["dynamics"]["speed_torque_max_nm"], 2 * limit, places=6)
        self.assertEqual(sim_stm32.DRIVE_MAX_TORQUE_NM, limit)
        self.assertEqual(VehicleModel.MAX_BRAKE_TORQUE_NM, convert.MAX_BRAKE_TORQUE_NM)
        # GUI は手書きの数値を持たず、生成物 `DRIVE_FALLBACK`（`config/generate.py` が convert から写す）を読む
        gui = Path(__file__).resolve().parents[3] / "gui" / "src"
        settings = (gui / "store" / "settings.ts").read_text(encoding="utf-8")
        for name, key in (("MAX_TARGET_TORQUE_NM", "maxTargetTorqueNm"), ("MAX_BRAKE_TORQUE_NM", "maxBrakeTorqueNm")):
            self.assertRegex(settings, rf"export const {name}: number = DRIVE_FALLBACK\.{key}\b",
                             f"gui/src/store/settings.ts の {name} が生成物から取っていない")
        gen = (gui / "generated" / "vehicle.ts").read_text(encoding="utf-8")
        for key, expect in (("maxTargetTorqueNm", limit), ("maxBrakeTorqueNm", convert.MAX_BRAKE_TORQUE_NM)):
            m = re.search(rf"^\s*{key}: ([0-9.]+),", gen, re.M)
            self.assertIsNotNone(m, key)
            self.assertAlmostEqual(float(m.group(1)), expect, places=6, msg=f"generated/vehicle.ts の {key}")

    def test_sim_speed_controller_mirrors_drive_h(self):
        for attr, name in (("STANDSTILL_M_S", "DRIVE_STANDSTILL_SPEED_M_S"),
                           ("ANTIWINDUP_TT_S", "DRIVE_ANTIWINDUP_TT_S"),
                           ("LAUNCH_REVERSE_M_S", "DRIVE_LAUNCH_REVERSE_SPEED_M_S"),
                           ("LAUNCH_MIN_STEP_M_S", "DRIVE_LAUNCH_MIN_STEP_M_S"),
                           ("LAUNCH_END_MARGIN_M_S", "DRIVE_LAUNCH_END_MARGIN_M_S"),
                           ("LAUNCH_TIMEOUT_S", "DRIVE_LAUNCH_TIMEOUT_S")):
            with self.subTest(attr=attr):
                self.assertSame(name, getattr(SpeedController, attr))

    def test_stereo_frame_period_matches_the_pi(self):
        """ファームが確認フレームの遅れに使うステレオの間隔が、Pi の ARM 中の照合の頻度と同じ（レビュー M4）。"""
        from raspi.nodes.telemetry_node import STEREO_DEPTH_FPS_ARMED
        self.assertSame("VEHICLE_AUTO_STOP_STEREO_FRAME_PERIOD_S", 1.0 / STEREO_DEPTH_FPS_ARMED)

    def test_stereo_obs_self_exclusion_mirrors_vehicle_h(self):
        """Pi が STEREO_OBS を詰める前に除く自車の範囲（`raspi/core/stereo_obs.py`）が STM32 と同じ。"""
        import raspi.core.stereo_obs as so
        self.assertSame("VEHICLE_BODY_FRONT_X_M", so.BODY_FRONT_X_M)
        self.assertSame("VEHICLE_BODY_REAR_X_M", so.BODY_REAR_X_M)
        self.assertSame("VEHICLE_BODY_HALF_WIDTH_M", so.BODY_HALF_WIDTH_M)
        self.assertSame("VEHICLE_AUTO_STOP_STEREO_SELF_EXT_FRONT_M", so.SELF_EXT_FRONT_M)
        self.assertSame("VEHICLE_AUTO_STOP_STEREO_SELF_EXT_SIDE_M", so.SELF_EXT_SIDE_M)

    def test_sim_stm32_mirrors_vehicle_h(self):
        """シムの STM32（`sim/stm32.py`）が写している自動停止・DISARM 後の制動の値。"""
        import sim.stm32 as st
        self.assertSame("VEHICLE_AUTO_STOP_SENSOR_DELAY_S", st.AUTO_STOP_SENSOR_DELAY_S)
        self.assertSame("VEHICLE_AUTO_STOP_LIDAR_PERIOD_S", st.AUTO_STOP_LIDAR_PERIOD_S)
        from tools.fwsim.fw import param_table
        table = param_table(FW_DIR)
        self.assertAlmostEqual(table["brake_decel_m_s2"].default, st.BRAKE_DECEL_PLACEHOLDER_M_S2, places=7)
        self.assertAlmostEqual(table["md_torque_lag_s"].default, st.MD_TORQUE_LAG_PLACEHOLDER_S, places=7)
        self.assertSame("VEHICLE_AUTO_STOP_DIRECTION_DEADBAND_M_S", st.AUTO_STOP_DIRECTION_DEADBAND_M_S)
        self.assertSame("VEHICLE_AUTO_STOP_HALF_WIDTH_M", st.AUTO_STOP_HALF_WIDTH_M, tol=1e-6)
        self.assertSame("VEHICLE_BODY_FRONT_X_M", st.AUTO_STOP_BODY_FRONT_X_M)
        self.assertSame("VEHICLE_BODY_REAR_X_M", st.AUTO_STOP_BODY_REAR_X_M)
        self.assertSame("VEHICLE_BODY_HALF_WIDTH_M", st.AUTO_STOP_BODY_HALF_WIDTH_M)
        self.assertSame("VEHICLE_LIDAR_X_M", st.AUTO_STOP_LIDAR_X_M)
        self.assertSame("DRIVE_WHEELBASE_M", st.AUTO_STOP_WHEELBASE_M)
        self.assertSame("AUTO_STOP_PATH_STRAIGHT_CURVATURE_1_M", st.AUTO_STOP_STRAIGHT_CURVATURE_1_M)
        self.assertSame("VEHICLE_AUTO_STOP_LIDAR_MIN_POINTS", st.AUTO_STOP_LIDAR_MIN_POINTS)
        self.assertSame("VEHICLE_AUTO_STOP_ULTRASONIC_NEAR_CM", st.AUTO_STOP_ULTRASONIC_NEAR_CM)
        self.assertSame("VEHICLE_AUTO_STOP_ULTRASONIC_FRONT_OFFSET_CM", st.AUTO_STOP_ULTRASONIC_OFFSET_CM[True], tol=1e-4)
        self.assertSame("VEHICLE_AUTO_STOP_ULTRASONIC_REAR_OFFSET_CM", st.AUTO_STOP_ULTRASONIC_OFFSET_CM[False], tol=1e-4)
        self.assertSame("DRIVE_STANDSTILL_SPEED_M_S", st.DISARM_BRAKE_STANDSTILL_M_S)
        self.assertSame("VEHICLE_FAILSAFE_POWER_OFF_S", st.FAILSAFE_POWER_OFF_S)
        self.assertSame("VEHICLE_BRAKE_HOLD_SPEED_M_S", st.BRAKE_HOLD_SPEED_M_S)
        self.assertSame("VEHICLE_BRAKE_HOLD_DELAY_S", st.BRAKE_HOLD_DELAY_S)
        self.assertSame("VEHICLE_DEFAULT_STEER_RATE_RAD_S", st.DEFAULT_STEER_RATE_RAD_S)

    def test_sim_stm32_timing_mirrors_firmware(self):
        """シムの STM32 の時間の定数（2026-12-08 のレビュー V-4 で未照合だったもの）。"""
        import sim.stm32 as st
        ns_per_us = 1000.0
        self.assertSame("RAS_COMMAND_TIMEOUT_US", st.COMMAND_TIMEOUT_NS / ns_per_us)
        self.assertSame("LIDAR_TIMEOUT_US", st.LIDAR_TIMEOUT_NS / ns_per_us)
        self.assertSame("RAS_TELEMETRY_INTERVAL_US", 1e6 / st.TELEMETRY_HZ)
        self.assertSame("RAS_STATS_INTERVAL_US", 1e6 / st.STATS_HZ)
        self.assertSame("ULTRASONIC_TRIGGER_INTERVAL_US", st.US_PERIOD_NS / ns_per_us)
        self.assertSame("VEHICLE_LIDAR_IDLE_OFF_DELAY_S", st.LIDAR_IDLE_OFF_NS / 1e9)
        self.assertSame("LIDAR_SCAN_FREQ_HZ", 1.0 / st.AUTO_STOP_SENSOR_DELAY_S)

    def test_control_param_defaults_match_speed_kf_h(self):
        """`control_params.h` の KF の仮置きは `speed_kf.h` の既定（上位が送る前の動きを v0.26 と同じにする）。"""
        from tools.fwsim.fw import param_table
        table = param_table(FW_DIR)
        for key, macro in (("kf_sigma_s_m", "SPEED_KF_SIGMA_S_M"), ("kf_sigma_a_m_s2", "SPEED_KF_SIGMA_A_M_S2"),
                           ("kf_jerk_psd", "SPEED_KF_JERK_PSD"), ("kf_bias_walk_psd", "SPEED_KF_BIAS_WALK_PSD"),
                           ("kf_lever_arm_m", "SPEED_KF_LEVER_ARM_M")):
            with self.subTest(key=key):
                self.assertAlmostEqual(table[key].default, self.fw(macro), places=7)

    def test_derived_timeouts_are_physical(self):
        """DISARM 後の制動の上限は、最高速から toml の減速度で止まり切れる時間より長い。"""
        from raspi.core.control_params import disarm_brake_timeout_s, load_control_params
        decel = load_control_params()["brake_decel_m_s2"]
        self.assertGreater(disarm_brake_timeout_s(decel), self.fw("DRIVE_MAX_SPEED_M_S") / decel)


def kf_lag_s(out: np.ndarray, dt: float = 5e-4) -> float:
    """加減速している間の「真の車速 − ファームの車速」÷ 加速度 [s]（1次遅れなら時定数に等しい）。"""
    v, k = out[:, OUT["speed"]], out[:, OUT["fw_speed"]]
    a = np.gradient(v, dt)
    m = np.abs(a) > 0.5
    return float(np.mean((v - k)[m] * np.sign(a[m])) / np.mean(np.abs(a[m])))


@skip_unless_fw("src/control/speed_kf.c")
class TestSpeedKfLag(unittest.TestCase):
    """`[dynamics] speed_kf_lag_s`（シムの車速PIの帰還・`speed` の遅れ）を、コンパイルしたファームで測る。"""

    @classmethod
    def setUpClass(cls):
        cls.fw = Firmware()
        with open(DEFAULT_PATH, "rb") as fp:
            cls.lag = float(tomllib.load(fp)["dynamics"]["speed_kf_lag_s"])

    def test_measured_lag_matches_vehicle_toml(self):
        for key in ("launch_pi", "brake", "decel_pi"):
            sc = next(s for s in S.ALL if s.key == key)
            measured = kf_lag_s(S.run(self.fw, NOMINAL, sc).out)
            with self.subTest(scenario=key):
                self.assertLess(abs(measured - self.lag), 1e-3,
                                f"ファームの車速の遅れ {measured * 1e3:.2f}ms と speed_kf_lag_s {self.lag * 1e3:.2f}ms")


if __name__ == "__main__":
    unittest.main()
