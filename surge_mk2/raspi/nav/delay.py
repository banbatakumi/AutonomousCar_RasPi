"""指令の遅れの見積もり（遅延補償の時間）。経路を追う planner（`slam2d_raceline`・`e2e_fusion`）が共通に使う。

以前は同じ式（`steer_delay_s + 通信の遅れ`・通信の遅れの既定 0.02・速度のリード時間
`0.5/CMD_HZ + 通信 + ff_filter`）が `slam2d_raceline.py` と `e2e_fusion.py` に書き写されていて、
片方だけ直ると見込む遅れがモードで食い違った（2026-12-08 のレビュー VC-4）。

**どれも同定値か既知の定数で、合わせ込む係数は無い。** 指令の周期 `cmd_hz` は `raspi/auto/base.CMD_HZ`
（唯一の定義）を呼び出し側が渡す（`raspi/nav` は `raspi/auto` を import しない）。
"""

from __future__ import annotations

__all__ = ["CMD_LATENCY_DEFAULT_S", "cmd_delay", "cmd_latency", "ref_lead", "steer_delay", "steer_delay_at",
           "steer_delay_slope"]

#: 通信の遅れが未同定（遅延試験をしていない）ときに見込む値 [s]
CMD_LATENCY_DEFAULT_S = 0.02


def cmd_latency(vehicle) -> float:
    """指令を送ってから STM32 が受理するまでの遅れ [s]（同定の遅延試験の `control_latency_s`。未同定なら 0.02）。"""
    return vehicle.control_latency_s if vehicle.control_latency_s > 1e-4 else CMD_LATENCY_DEFAULT_S


def steer_delay(vehicle) -> float:
    """舵の遅延補償の時間 [s] = 同定した舵・ヨーの遅れ（`Vehicle.steer_delay_s`）＋ 指令が届くまで。

    追従に使う姿勢は「今」へ進めてある（slam2d は車速とジャイロ、e2e 系は推測航法）ので、
    姿勢の古さの手当ては要らず、指令を出してから曲率に効くまでの遅れだけを見込む。
    """
    return max(0.0, vehicle.steer_delay_s + cmd_latency(vehicle))


def steer_delay_slope(vehicle) -> tuple[float, float, float]:
    """舵の遅延補償が車速で延びる分: `(傾き [s/(m/s)], 基準の車速 [m/s], 上限の車速 [m/s]（0 = なし）)`（`Vehicle.yaw_lag_*`）。

    舵→ヨーの遅れは車速とともに延びる（自転車モデルではヨー応答の固有角振動数が車速にほぼ反比例して下がる）。
    `steer_delay` は校正 3 の車速（1.0m/s）で測った値なので、それより速い所では足りない。
    """
    return max(0.0, vehicle.yaw_lag_s_per_m_s), vehicle.yaw_lag_ref_speed_m_s, max(0.0, vehicle.yaw_lag_max_speed_m_s)


def steer_delay_at(base_s: float, slope: float, ref_speed: float, v: float, max_speed: float = 0.0) -> float:
    """車速 `v` での舵の遅延補償の時間 [s] = `base_s + slope·(min(|v|, max_speed) − ref_speed)⁺`（`max_speed` 0 = 上限なし）。"""
    s = abs(v) if max_speed <= 0.0 else min(abs(v), max_speed)
    return base_s + slope * max(0.0, s - ref_speed)


def cmd_delay(vehicle, cmd_hz: float) -> float:
    """指令を決めてから STM32 が受理するまでの時間 [s]: 次の指令までの半周期 ＋ 通信（`cmd_latency`）。"""
    return 0.5 / cmd_hz + cmd_latency(vehicle)


def ref_lead(vehicle, cmd_hz: float) -> float:
    """指令を決めてからフィードフォワードのトルクに効くまでの時間 [s]: `cmd_delay` ＋ STM32 が
    目標車速の傾きに掛けるローパスの時定数（`Vehicle.speed_ff_filter_s`）。"""
    return cmd_delay(vehicle, cmd_hz) + vehicle.speed_ff_filter_s
