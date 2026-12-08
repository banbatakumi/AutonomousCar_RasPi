"""ファームの車両統括（`src/vehicle/vehicle.c`）とシムの写し（`sim/stm32.py`）を**振る舞いで**突き合わせる。

`vehicle.c`（ARM/DISARM・COMMAND 途絶・フェイルセーフ・DISARM 後の制動・長い停車での電源断・予約モード）を
ホストでコンパイルし（HAL・通信・アクチュエータは `tools/fwsim/vehicle_host` の差し替え）、シムの
`VirtualStm32` と**同じ COMMAND の列・同じ車速**を入れて、1ms ごとの状態を比べる（2026-12-08 のレビュー V-4）。
車速はシムの車のものをファームにも渡す（車の違いではなく判断の違いだけを見る）。

比べないもの: 自動停止（LiDAR・超音波。`test_auto_stop_path.py`・`sim/tests/test_stm32_*.py`）、緊急停止
（シムはハートビートを持たない）、ブレーキホールド（シムは位置保持を持たない）、MD の起動待ち（シムの既定 0）。
"""

from __future__ import annotations

import ctypes
import unittest
from pathlib import Path

import numpy as np

from raspi.core.control_params import OVERRIDABLE, load_control_params
from raspi.msgs import DriveCmd, command_from_cmd
from raspi.proto import FrameEncoder, packets
from tools.fwsim.fw import build_shared, skip_unless_fw

HOST = Path(__file__).resolve().parents[1] / "vehicle_host"
SOURCES = ["src/vehicle/vehicle.c", "src/control/auto_stop_path.c", "src/control/stereo_obstacle.c"]
INCLUDES = ("host/shim", "src/vehicle", "src/comm", "src/sensing", "src/power", "src/lighting",
            "lib/pid", "lib/filter", "lib/mymath", "lib/pwm_out", "lib/digitalinout", "lib/buzzer",
            "lib/ld06", "lib/adc_dma", "lib/ultrasonic", "lib/encoder_cal")
MS = 1_000_000
T0 = 1_000_000_000

#: 入力の列: (始まり [s], 終わり [s], 指令 or None（送らない）)。指令は 10ms ごと
_GO = dict(mode=2, arm=True, target_speed=1.5, accel_limit=2.0, target_steer=0.2, steer_rate_limit=1.0)
SCRIPT = [
    (0.0, 0.3, None),                                   # 起動直後（COMMAND 無し）
    (0.3, 0.5, DriveCmd(mode=0)),                        # DISARM が流れる
    (0.5, 2.5, DriveCmd(**_GO)),                         # ARM して走る
    (2.5, 3.2, DriveCmd(mode=2, arm=False)),             # 走行中に ARM が外れる → 停車まで制動
    (3.2, 4.5, DriveCmd(**_GO)),                         # ARM し直して走る
    (4.5, 4.8, None),                                    # COMMAND 途絶（300ms）→ フェイルセーフ
    (4.8, 5.3, DriveCmd(**_GO)),                         # 戻っても ARM を立てたまま → 断る
    (5.3, 5.4, DriveCmd(mode=2, arm=False)),             # ARM を一度下ろす
    (5.4, 6.5, DriveCmd(**_GO)),                         # ARM し直して走る
    (6.5, 7.0, DriveCmd(**{**_GO, "mode": 3})),          # 予約モード（3）→ 今のモードのまま
    (7.0, 7.5, DriveCmd(mode=2, arm=True, brake=True)),  # 制動の指令
    (7.5, 40.0, None),                                   # 長い途絶 → 停車して 30 秒で駆動電源を切る
    (40.0, 40.5, DriveCmd(**_GO)),                       # 戻っても ARM のまま → 断る・電源は入らない
    (40.5, 40.6, DriveCmd(mode=0)),
    (40.6, 42.0, DriveCmd(**_GO)),                       # ARM し直すと電源が入って走る
]
CHANNELS = ("走れる", "制動", "駆動電源", "COMMAND が生きている", "舵角")


def _lib() -> ctypes.CDLL:
    lib = build_shared("vehicle_host", SOURCES, includes=INCLUDES,
                       host_sources=(HOST / "vehicle_stubs.c",), host_includes=(HOST / "shim",))
    lib.host_vehicle_init.argtypes = [ctypes.c_float, ctypes.c_float]
    lib.host_vehicle_command.argtypes = [ctypes.c_int] * 3 + [ctypes.c_float] * 5
    lib.host_vehicle_step.argtypes = [ctypes.c_double, ctypes.c_float]
    lib.host_vehicle_read.argtypes = [ctypes.POINTER(ctypes.c_double)]
    return lib


def run_both(lib, script=SCRIPT) -> tuple[np.ndarray, np.ndarray, dict]:
    """シムとファームに同じ列を入れ、1ms ごとの `CHANNELS` を (n, 5) で返す。"""
    from sim.course import Course
    from sim.params import SimParams
    from sim.stm32 import VirtualStm32
    from sim.vehicle import VehicleSpec
    spec = VehicleSpec.load()
    course = Course(name="flat", path=Path("flat"), resolution=0.02, origin=(-1.0, -0.4),
                    start=(0.0, 0.0, 0.0), grid=np.zeros((40, 5000), dtype=bool))
    sim = VirtualStm32(spec, course, SimParams(), lidar=None)
    ctl = load_control_params()
    for key, val in ctl.items():
        if key in OVERRIDABLE:
            sim.apply_config(OVERRIDABLE[key], float(val))
    lib.host_vehicle_init(float(ctl["brake_decel_m_s2"]), float(spec.max_steer))
    enc = FrameEncoder()
    out = (ctypes.c_double * 12)()
    sim.start(T0)
    warned_prev, sim_warns = False, 0
    rows_sim, rows_fw = [], []
    end = script[-1][1]
    t = T0
    for k in range(int(round(end * 1000))):
        ts = k / 1000.0
        cmd = next((c for a, b, c in script if a <= ts < b), None)
        if cmd is not None and k % 10 == 0:
            pkt = command_from_cmd(cmd, allow_arm=True, max_speed=5.0, max_steer=float(spec.max_steer))
            sim.rx_bytes(enc.encode(pkt), t)
            sc = {k2: v[0] for k2, v in packets.Command.META.items()}
            lib.host_vehicle_command(pkt.mode, pkt.flags, pkt.flags2, pkt.target_speed * sc["target_speed"],
                                     pkt.target_steer * sc["target_steer"], pkt.accel_limit * sc["accel_limit"],
                                     pkt.steer_rate_limit * sc["steer_rate_limit"],
                                     pkt.brake_torque * sc["brake_torque"])
        t += MS
        sim.advance_to(t)
        for _ in range(2):                                # ファームの制御周期 500us
            lib.host_vehicle_step(0.0005, float(sim.vehicle.speed))
        lib.host_vehicle_read(out)
        v = sim.vehicle
        sim_warns += sim._arm_warned and not warned_prev
        warned_prev = sim._arm_warned
        powered = sim._drive_powered()
        rows_sim.append((v.cmd.armed and not v.cmd.brake, v.cmd.armed and v.cmd.brake and powered,
                         powered, not sim.uart_timeout, v.steer_ref))
        rows_fw.append((out[0] and not out[3], bool(out[3] and out[2] and out[5]), bool(out[5]),
                        bool(out[7]), out[6]))
    info = {"sim_arm_ignored": sim_warns, "fw_arm_ignored": int(out[8]), "fw_power_off_logs": int(out[9]),
            "sim_mode": sim.mode}
    return np.array(rows_sim, dtype=float), np.array(rows_fw, dtype=float), info


def mismatch_runs(a: np.ndarray, b: np.ndarray, tol: float = 0.5) -> list[tuple[int, int]]:
    """食い違っている区間 (始まり [ms], 長さ [ms]) の並び。"""
    bad = np.abs(a - b) > tol
    runs, i = [], 0
    while i < len(bad):
        if bad[i]:
            j = i
            while j < len(bad) and bad[j]:
                j += 1
            runs.append((i, j - i))
            i = j
        else:
            i += 1
    return runs


#: 状態の切り替わりのずれの許容 [ms]。COMMAND の取り込み（シムは受けた瞬間・ファームは次の周期）・
#: 途絶の判定（シムは > 100ms・ファームは ≥ 100ms）・停車の判定の車速（ファームは KF の車速）の差
SWITCH_TOL_MS = 12


@skip_unless_fw(*SOURCES, "src/vehicle/vehicle.h")
class TestVehicleLogicMatchesFirmware(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lib = _lib()
        cls.sim, cls.fw, cls.info = run_both(cls.lib)

    def test_the_script_exercises_every_state(self):
        fw = self.fw
        self.assertTrue(fw[:, 0].any() and fw[:, 1].any(), "走る・制動する場面がある")
        self.assertTrue((fw[:, 2] == 0).any() and (fw[:, 3] == 0).any())
        self.assertEqual(self.info["fw_power_off_logs"], 1, "長い途絶で駆動電源を 1 回切る")

    def test_boolean_states_match(self):
        for i, name in enumerate(CHANNELS[:4]):
            with self.subTest(channel=name):
                runs = mismatch_runs(self.sim[:, i], self.fw[:, i])
                long = [(s / 1000, n) for s, n in runs if n > SWITCH_TOL_MS]
                self.assertEqual(long, [], f"{name}: シムとファームが {SWITCH_TOL_MS}ms 超食い違う区間 (時刻 s, ms)")

    def test_steer_freeze_matches(self):
        """途絶・DISARM 中は舵角を凍結し、ARM し直すとそこからレート制限で追う。"""
        runs = mismatch_runs(self.sim[:, 4], self.fw[:, 4], tol=0.02)
        long = [(s / 1000, n) for s, n in runs if n > SWITCH_TOL_MS]
        self.assertEqual(long, [], "舵角の参照が 0.02rad 超食い違う区間 (時刻 s, ms)")

    def test_arm_ignored_log_count_matches(self):
        self.assertEqual(self.info["sim_arm_ignored"], self.info["fw_arm_ignored"])
        self.assertEqual(self.info["fw_arm_ignored"], 2)   # 途絶の後・電源断の後（起動直後は DISARM が先に流れる）

    def test_detects_a_broken_copy(self):
        """シムの写しをわざと壊すと食い違いが出る（この照合が測れていることの確かめ）。"""
        import sim.stm32 as st
        orig = st.COMMAND_TIMEOUT_NS
        try:
            st.COMMAND_TIMEOUT_NS = 300 * MS
            sim, fw, _ = run_both(self.lib)
        finally:
            st.COMMAND_TIMEOUT_NS = orig
        runs = mismatch_runs(sim[:, 3], fw[:, 3])
        self.assertTrue(any(n > SWITCH_TOL_MS for _, n in runs))


if __name__ == "__main__":
    unittest.main()
