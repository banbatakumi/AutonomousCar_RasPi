"""シムの駆動系（`sim/stm32.py`・`sim/vehicle.py` の Python の写し）と、実ファーム（`tools/fwsim`。
ファームをホストでコンパイルして車のモデルと閉ループ）の**ずれを見張る**。

**正は fwsim**（ファームそのもの）。シムの写しは TC/TV・ステアのリンクの換算を持たない（`sim/stm32.py` の
冒頭）ので完全には一致しない。ここでは、走りの判断に効く「車速の指令への追従」だけを、許容差つきで比べる。
同定（`vehicle.toml`）や制御を直してこのテストが落ちたら、シムの写しが実車から離れた合図——シム側を直すか、
許容差を見直した理由を書く。ファームのリポジトリ（`tools/fwsim/fw.FW_DIR`）と C コンパイラが無ければ飛ばす。

## 2 つの物差し（2026-12-08 のレビュー V-3）

- `TestSimFollowsFirmwareSpeedStep`: 目標 1.5m/s・accel 2.0 の段差。**ランプ律速**（目標の傾きで決まる）なので、
  これだけではシムの PI・FF がずれても気付けない（シムの PI のゲインを ×0.3〜×3 にしても通った）
- `TestSimSpeedLoopMatchesFirmware`: **PI が律速の条件**（accel_limit 20 で 0.05〜0.1m/s の小さな段差を上下に。
  目標の傾きは一瞬で、追従の速さは PI・FF・車で決まる）で、トレース全体の RMS を比べる。シム側は `VirtualStm32`
  に COMMAND を 100Hz で送り、`[control]` を CONFIG_SET で入れる（bench と同じ道）。ファームも同じ `[control]`。

**この RMS が見分けられるのは FF の取り違え（0 や 2 倍）まで。** PI のゲインを ×0.3〜×3 にしても RMS は 10〜14mm/s で、
既定の 10.8mm/s と区別が付かない。シムの車（`speed_plant_gain`×トルク・加速度の上限）と fwsim の車（MD の遅れ・
タイヤ）の違いが PI の差より大きいため（シムの方が速く立ち上がり 0.6m/s の段差で 4cm/s 行き過ぎる）。PI の写しを
直接比べるには、シムの車に MD の遅れを入れるか、fwsim の車をシムの形にしてから比べる必要がある（未着手）。
"""

from __future__ import annotations

import unittest

import numpy as np

from pathlib import Path

from raspi.core.control_params import OVERRIDABLE, load_control_params
from raspi.msgs import DriveCmd, command_from_cmd
from raspi.proto import FrameEncoder
from sim.course import Course
from sim.params import SimParams
from sim.stm32 import VirtualStm32
from sim.vehicle import DriveInput, VehicleModel, VehicleSpec
from tools.fwsim import scenarios as S
from tools.fwsim.fw import MODE_SPEED, OUT, firmware, skip_unless_fw
from tools.fwsim.plant import Plant


TARGET_M_S = 1.5
ACCEL_LIMIT = 2.0
DURATION_S = 3.0


def _t_reach(t: np.ndarray, v: np.ndarray, frac: float) -> float:
    idx = np.nonzero(v >= frac * TARGET_M_S)[0]
    return float(t[idx[0]]) if idx.size else float("inf")


def _sim_trace() -> tuple[np.ndarray, np.ndarray]:
    vm = VehicleModel(VehicleSpec.load(), (0.0, 0.0, 0.0))
    vm.apply(DriveInput(armed=True, target_speed=TARGET_M_S, accel_limit=ACCEL_LIMIT))
    dt = 0.001
    n = int(DURATION_S / dt)
    t = np.arange(1, n + 1) * dt
    v = np.empty(n)
    for i in range(n):
        vm.step(dt)
        v[i] = vm.speed
    return t, v


@skip_unless_fw("host/host_sim.c")
class TestSimFollowsFirmwareSpeedStep(unittest.TestCase):
    def test_speed_step_matches_within_tolerance(self):
        sc = S.Scenario("drift", "車速の段差", (S.Seg(DURATION_S, MODE_SPEED, TARGET_M_S, accel_limit=ACCEL_LIMIT),))
        res = S.run(firmware(), Plant.load(), sc)
        fw_t, fw_v = res.col("t"), res.col("speed")
        sim_t, sim_v = _sim_trace()
        # 1. 最後の 0.5s の平均車速（定常の追従）: 5% 以内
        fw_end = float(fw_v[fw_t >= DURATION_S - 0.5].mean())
        sim_end = float(sim_v[sim_t >= DURATION_S - 0.5].mean())
        self.assertAlmostEqual(sim_end, fw_end, delta=0.05 * TARGET_M_S,
                               msg=f"定常の車速 シム {sim_end:.3f} / ファーム {fw_end:.3f} m/s")
        # 2. 目標の 90% に届く時刻（加速の速さ）: 0.25s 以内
        fw_t90, sim_t90 = _t_reach(fw_t, fw_v, 0.9), _t_reach(sim_t, sim_v, 0.9)
        self.assertLess(abs(sim_t90 - fw_t90), 0.25,
                        msg=f"90% に届く時刻 シム {sim_t90:.3f} / ファーム {fw_t90:.3f} s")
        self.assertIn("speed", OUT)


#: PI が律速の場面: (秒, 目標車速, accel_limit)。最初の 1.5s はランプで 1.0m/s まで上げる（RMS に入れない）
PI_SEGS = ((1.5, 1.0, 2.0), (1.0, 1.0, 20.0), (0.8, 1.1, 20.0), (0.8, 1.0, 20.0), (0.8, 1.1, 20.0),
           (0.8, 0.95, 20.0), (0.8, 1.05, 20.0))
#: トレース全体の RMS の許容 [m/s]。2026-12-08 の実測: 揃えたとき 10.8mm/s、FF を 0 にすると 18.1・2 倍で 15.2
PI_RMS_TOL_M_S = 0.013


def _fw_pi_trace() -> tuple[np.ndarray, np.ndarray]:
    sc = S.Scenario("pi", "PI が律速", tuple(S.Seg(d, MODE_SPEED, v, accel_limit=a) for d, v, a in PI_SEGS))
    res = S.run(firmware(), Plant.load(), sc)
    return res.col("t"), res.col("speed")


def sim_pi_trace(control: dict[str, float] | None = None) -> tuple[np.ndarray, np.ndarray]:
    """`VirtualStm32` に `[control]`（＋`control` の上書き）を CONFIG_SET で入れ、COMMAND を 100Hz で送る。"""
    grid = np.zeros((40, 4000), dtype=bool)          # 80m の何も無い直線（壁に当たらない）
    course = Course(name="flat", path=Path("flat"), resolution=0.02, origin=(-1.0, -0.4),
                    start=(0.0, 0.0, 0.0), grid=grid)
    st = VirtualStm32(VehicleSpec.load(), course, SimParams(), lidar=None)
    for key, val in {**load_control_params(), **(control or {})}.items():
        pid = OVERRIDABLE.get(key)
        if pid is not None:
            st.apply_config(pid, float(val))
    enc = FrameEncoder()
    t = 1_000_000_000
    st.start(t)
    st.rx_bytes(enc.encode(command_from_cmd(DriveCmd(mode=0), allow_arm=True)), t)
    ts, vs = [], []
    for dur, v, acc in PI_SEGS:
        for _ in range(int(round(dur * 1000))):
            if (t // 1_000_000) % 10 == 0:
                cmd = DriveCmd(mode=2, arm=True, target_speed=v, accel_limit=acc)
                st.rx_bytes(enc.encode(command_from_cmd(cmd, allow_arm=True, max_speed=5.0)), t)
            t += 1_000_000
            st.advance_to(t)
            ts.append((t - 1_000_000_000) / 1e9)
            vs.append(st.vehicle.speed)
    return np.array(ts), np.array(vs)


def pi_rms(fw: tuple[np.ndarray, np.ndarray], sim: tuple[np.ndarray, np.ndarray]) -> float:
    ft, fv = fw
    m = ft > PI_SEGS[0][0]
    e = np.interp(ft, *sim) - fv
    return float(np.sqrt(np.mean(e[m] ** 2)))


@skip_unless_fw("host/host_sim.c")
class TestSimSpeedLoopMatchesFirmware(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fw = _fw_pi_trace()

    def test_pi_limited_steps_match(self):
        rms = pi_rms(self.fw, sim_pi_trace())
        self.assertLess(rms, PI_RMS_TOL_M_S, f"PI が律速の段差の RMS {rms * 1e3:.1f}mm/s")

    def test_detects_feedforward_mismatch(self):
        """わざとずらすと落ちる（この物差しが測れていることの確かめ）。"""
        ff = load_control_params()["speed_ff_nm_per_m_s2"]
        for k in (0.0, 2.0):
            with self.subTest(ff_scale=k):
                rms = pi_rms(self.fw, sim_pi_trace({"speed_ff_nm_per_m_s2": ff * k}))
                self.assertGreater(rms, PI_RMS_TOL_M_S, f"FF×{k} でも RMS {rms * 1e3:.1f}mm/s")


class TestSimTakesControlGains(unittest.TestCase):
    def test_config_set_speed_gains_reach_the_sim_pi(self):
        """`speed_kp`・`speed_ki` の CONFIG_SET がシムの PI に届く（前は値を持つだけで、[dynamics] のまま走った）。"""
        base = sim_pi_trace()[1]
        kp = load_control_params()["speed_kp"]
        self.assertGreater(float(np.abs(sim_pi_trace({"speed_kp": kp * 0.5})[1] - base).max()), 0.01)


if __name__ == "__main__":
    unittest.main()
