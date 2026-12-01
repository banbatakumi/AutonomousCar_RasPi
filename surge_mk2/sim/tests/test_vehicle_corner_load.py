"""`sim/vehicle.py` のコーナーの負荷の 2 つ: 横 G による舵の押し戻しと、後輪の横すべり。

どちらも実機 `surge_20261128_072613` で、カーブで外に膨らむ（中央 7.5cm）原因として見つけた。
シムに無いと、追従の改善をシムで確かめられない（シムでは膨らまない）。
"""

from __future__ import annotations

import math
import sys
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # surge_mk2/

from sim.vehicle import DriveInput, VehicleModel, VehicleSpec  # noqa: E402


def _spec(**over) -> VehicleSpec:
    base = VehicleSpec(mu=2.0, steer_servo_hysteresis_rad=0.0, steer_load_droop_rad_per_m_s2=0.0,
                       rear_slip_rad_per_m_s2=0.0, understeer_gradient=0.0, steer_rate_limit_rad_s=0.0,
                       yaw_relaxation_m=0.0, yaw_natural_freq_rad_s=0.0)
    return replace(base, **over)


def _circle(spec: VehicleSpec, steer: float = 0.25, speed: float = 2.0, t: float = 4.0) -> VehicleModel:
    """一定の舵・速度で回し続けた車（定常の旋回）。"""
    v = VehicleModel(spec, (0.0, 0.0, 0.0))
    v.speed = speed
    v.apply(DriveInput(armed=True, target_speed=speed, target_steer=steer))
    for _ in range(int(t / 0.005)):
        v.step(0.005)
    return v


def test_droop_stops_the_steer_short_by_lateral_accel():
    stiff = _circle(_spec())
    soft = _circle(_spec(steer_load_droop_rad_per_m_s2=0.003))
    ay = soft.speed * soft.yaw_rate
    assert ay > 2.0
    # 押し戻しのぶん中立側で止まる（横 G は舵が減ったぶん少し下がる）
    short = stiff.steer_actual - soft.steer_actual
    assert abs(short - 0.003 * ay) < 0.002
    assert soft.yaw_rate < stiff.yaw_rate


def test_droop_is_zero_when_not_turning():
    v = _circle(_spec(steer_load_droop_rad_per_m_s2=0.003), steer=0.2, speed=0.0, t=1.0)
    assert abs(v.steer_actual - 0.2 * v.spec.steer_servo_gain) < 1e-3   # 1次遅れの残りだけ


def test_rear_slip_moves_the_axle_outward_of_the_heading():
    v = _circle(_spec(rear_slip_rad_per_m_s2=0.0155), t=2.0)
    ay = v.speed * v.yaw_rate
    x0, y0, yaw0 = v.x, v.y, v.yaw
    v.step(0.005)
    course = math.atan2(v.y - y0, v.x - x0)
    beta = (course - v.yaw + math.pi) % (2 * math.pi) - math.pi     # 位置は回した後の向きで進める
    # 左旋回（横 G 正）で、進む向きが車体の向きより右（外）へ 0.0155 × 横 G
    assert ay > 2.0
    assert abs(beta + 0.0155 * ay) < 0.003


def test_no_slip_follows_the_heading():
    v = _circle(_spec(), t=2.0)
    x0, y0, yaw0 = v.x, v.y, v.yaw
    v.step(0.005)
    course = math.atan2(v.y - y0, v.x - x0)
    assert abs((course - v.yaw + math.pi) % (2 * math.pi) - math.pi) < 1e-6
