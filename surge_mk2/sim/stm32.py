"""仮想 STM32 ファーム — パケットを解釈し、車両モデルを回し、パケットを作る。

実機の STM32 が UART の向こうでやっていることを Python で真似る。**本物のバイト列**を
作って返すので、CRC・フレーミング・SEQ 追跡・スケール換算はすべて実機と同じコードが動く。

## 実機と意図的に違うところ

- **E-Stop は自動発動しない。** GPIO6 ハートビートが Mac に無いため（`--no-heartbeat`
  と同じ扱い）。代わりに `sim.gui` から手で発動できる
- **TC/TV は実装していない。** タイヤモデルが無いので介入する材料が無い
- **TELEMETRY の予約ビット `NO_HEARTBEAT`・`AUTO_STOP_BLIND` は常に 0。** ハートビートの線も
  超音波・LiDAR の不調も持たないので、立てる材料が無い
- **`steer_link_*`（ステアのリンク換算）は持たない。** シムの舵角は最初から路面舵角で、ファームの
  「停車・DISARM 中にだけ適用／`steer_link_cubic` の丸めを ACK に反映」は写していない
  （CONFIG_SET の値をそのまま ACK する）
- 自動停止（`_auto_stop_obstacle`）はファームの判定（実舵角の予想進路に LiDAR 3 点以上＋超音波）を
  写してある。違いは、LiDAR の点群を真値のレイキャストから直接読むこと（`VirtualLidar.last_scan`。
  UART の遅れ・欠落セクタは通らない）と、ビンの新旧を 300ms の生存だけで見ること
- 電流・温度・電圧は「それらしい」値。負荷に応じて緩く動くだけで物理的な根拠は無い

## 時計は Pi と独立にしてある

`t_us` は仮想 STM32 自身の時計で、起動オフセットとドリフト（既定 +3378ppm ＝ 実車の実測値）
を持つ。**Pi の時計をそのまま返すと時刻同期コードが仕事をしているか確認できない。**
"""

from __future__ import annotations

import dataclasses
import math
import random

import numpy as np

from raspi.core.control_params import disarm_brake_timeout_s
from raspi.msgs.convert import MAX_TARGET_TORQUE_NM as _MAX_TARGET_TORQUE_NM
from raspi.proto import UART_BAUD, FrameEncoder, FrameParser, packets
from raspi.proto.generated.packets import FRAME_OVERHEAD, P2S_TYPES, PROTOCOL_VERSION

from .params import SimParams
from .surface import Surface
from .vehicle import DRIVE_MAX_SPEED_M_S as _DRIVE_MAX_SPEED_M_S
from .vehicle import DriveInput, VehicleModel, VehicleSpec, brake_decel

__all__ = ["VirtualStm32", "FW_ID"]

NS = 1_000_000_000

#: 仮想であることが一目で分かる fw_id。実機のファームと衝突しない値にしてある
FW_ID = 0x51310000            # "S1M"

#: `UART_BAUD`（1000000 bps）8N1 = 10 bit/byte。1バイトの線上時間 [ns]。
#: **これを入れないと LiDAR とテレメトリが同時刻に到着し、実機より綺麗になりすぎる**
BYTE_NS = 10 * NS // UART_BAUD  # 10,000 ns（250000bps の頃は 40,000 ns）
#: TELEMETRY 1フレームの線上の時間（81B で 0.81ms）
TELEMETRY_WIRE_NS = (packets.Telemetry.LEN + FRAME_OVERHEAD) * BYTE_NS

TELEMETRY_HZ = packets.Telemetry.RATE_HZ  # 100Hz（ファームの RAS_TELEMETRY_INTERVAL_US）
STATS_HZ = 1

#: `COMMAND` がこれだけ途絶したら最大制動（`uart_protocol.md` §5.6、実機と同じ）
COMMAND_TIMEOUT_NS = 100 * 1_000_000
#: ★v0.19: 走行中に ARM が外れたとき、停車を待って制動を続ける上限は `disarm_brake_timeout_s`（ファームの
#: vehicle.c と同じ式。減速度は CONFIG_SET の `BRAKE_DECEL_M_S2`、★v0.29）。停車とみなす車速はファームの
#: `DRIVE_STANDSTILL_SPEED_M_S`（`tools/fwsim/tests/test_fw_constants.py` がファームと突き合わせる）
DISARM_BRAKE_STANDSTILL_M_S = 0.05
#: `COMMAND.steer_rate_limit` = 0 のときの既定 [rad/s]（ファームの `VEHICLE_DEFAULT_STEER_RATE_RAD_S`）
DEFAULT_STEER_RATE_RAD_S = 0.5

#: 自動停止（`vehicle.h` の `VEHICLE_AUTO_STOP_*`。**ファームと同じ値にすること**。
#: `tools/fwsim/tests/test_fw_constants.py` が突き合わせる）。
#: 停止距離 d_stop = v×遅延 + v²/(2a) + マージン（マージンは CONFIG_SET の `AUTO_STOP_MARGIN_CM`）。
#: 遅延 = LiDAR の1回転（10Hz、`VEHICLE_AUTO_STOP_SENSOR_DELAY_S`）＋MD のトルクの遅れ（CONFIG_SET の
#: `MD_TORQUE_LAG_S`）、減速度 = 制動の減速度（同 `BRAKE_DECEL_M_S2`）。★v0.29 から後の 2 つはファームが値を持たない
AUTO_STOP_SENSOR_DELAY_S = 0.1
#: LiDAR の予想進路の判定の間引き [s]（`VEHICLE_AUTO_STOP_LIDAR_PERIOD_S`。停止距離の遅れに足す）
AUTO_STOP_LIDAR_PERIOD_S = 0.005
#: CONFIG_SET が来る前の仮置き（ファームの `control_params.h` と同じく範囲の下限。上位が送るまで ARM しない）
BRAKE_DECEL_PLACEHOLDER_M_S2 = 0.5
MD_TORQUE_LAG_PLACEHOLDER_S = 0.0
AUTO_STOP_DIRECTION_DEADBAND_M_S = 0.05
#: LiDAR は今の実舵角のまま止まるまでに車体が掃く範囲（予想進路、ファームの `auto_stop_path.h`）で見る。
#: 片側の幅・車体の前後端・LiDAR の位置（base_link＝後車軸の中心）・ホイールベース・直進とみなす曲率と、
#: 障害物と確定する点数
AUTO_STOP_HALF_WIDTH_M = 0.15
AUTO_STOP_BODY_FRONT_X_M = 0.30
AUTO_STOP_BODY_REAR_X_M = -0.07
#: 車体の外形の半幅（`VEHICLE_BODY_HALF_WIDTH_M`）。外形の内側の点（車体に立てた支柱など）は数えない
AUTO_STOP_BODY_HALF_WIDTH_M = 0.09
AUTO_STOP_LIDAR_X_M = 0.07
AUTO_STOP_WHEELBASE_M = 0.23
AUTO_STOP_STRAIGHT_CURVATURE_1_M = 0.02
AUTO_STOP_LIDAR_MIN_POINTS = 3
#: LiDAR の結果に関わらず、超音波がこの距離（車体先端から）未満なら止める
AUTO_STOP_ULTRASONIC_NEAR_CM = 5.0
#: 超音波を測り直す周期 [ns]（ファームのトリガ周期 60ms）
US_PERIOD_NS = 60_000_000
#: 超音波から車体先端までの後退量 [cm]（しきい値に足す）
AUTO_STOP_ULTRASONIC_OFFSET_CM = {True: 4.0, False: 3.0}
#: `Lidar_IsOk` — この時間セクタが来なければ LiDAR 不調（超音波が代わりに停止距離で見る）
LIDAR_TIMEOUT_NS = 300 * 1_000_000
#: 自動停止の判定周期（ステップ数。1ms × 5 ＝ 200Hz。毎ステップ撃つほどではない）
_AUTO_STOP_EVERY_STEPS = 5

#: フェイルセーフで停車してから駆動電源を切るまで [s]（`VEHICLE_FAILSAFE_POWER_OFF_S`）と、
#: 停車とみなす車速・保持時間（`VEHICLE_BRAKE_HOLD_SPEED_M_S`・`VEHICLE_BRAKE_HOLD_DELAY_S`）
FAILSAFE_POWER_OFF_S = 30.0
BRAKE_HOLD_SPEED_M_S = 0.2
BRAKE_HOLD_DELAY_S = 0.3
#: ARM が外れてから LiDAR を止めるまで（`VEHICLE_LIDAR_IDLE_OFF_DELAY_S`）
LIDAR_IDLE_OFF_NS = 5 * NS

_AS_OFFSETS = np.arange(-89, 90)
#: 中心角（前 0・後 180）ごとの、自動停止が見る 1° ビン（車両角）の添字と、その向きの単位ベクトル
_AS_BINS = {True: (_AS_OFFSETS % 360), False: ((180 + _AS_OFFSETS) % 360)}
_AS_DIR = {fwd: (np.cos(np.deg2rad(b)), np.sin(np.deg2rad(b))) for fwd, b in _AS_BINS.items()}


def auto_stop_path_contains(x: np.ndarray, y: np.ndarray, forward: bool, curvature: float,
                            length_m: float) -> np.ndarray:
    """base_link の点 (x, y) [m] が予想進路に入るか（ファームの `AutoStopPath_Init`/`_Contains` と同じ式）。

    後車軸の中心が曲率 `curvature`（左が正）の円弧を進むとして、車体（±`AUTO_STOP_HALF_WIDTH_M`）が
    先端の中心が `length_m` 進むまでに掃く円環×角度。車体の横・後ろ（角度の下限）は見ない。"""
    w = AUTO_STOP_HALF_WIDTH_M
    lead = AUTO_STOP_BODY_FRONT_X_M if forward else -AUTO_STOP_BODY_REAR_X_M
    trail = -AUTO_STOP_BODY_REAR_X_M if forward else AUTO_STOP_BODY_FRONT_X_M
    x = np.asarray(x, dtype=float) if forward else -np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    k = abs(curvature)
    if k < AUTO_STOP_STRAIGHT_CURVATURE_1_M:
        return (x <= lead + length_m) & (np.abs(y) <= w)
    r = 1.0 / k
    r_in = r - w
    r_in_sq = r_in * r_in if r_in > 0.0 else 0.0
    r_out_sq = max(lead, trail) ** 2 + (r + w) ** 2
    r_corner_sq = lead * lead + r_in * r_in
    sweep = length_m / math.hypot(lead, r)
    toward = r - y * (1.0 if curvature >= 0.0 else -1.0)
    r_sq = x * x + toward * toward
    ring = (r_sq >= r_in_sq) & (r_sq <= r_out_sq)
    if sweep >= math.pi:
        return ring
    # 半径 r で最も先にある車体の点の角度 α_lead（r・cos と r・sin）。前端か、内側の側面の上
    # 外側の先端の角より外は外側の側面の上（後退で前端が振り出す分。α_lead < 0）
    r_far = r + w
    side_out = r_sq > lead * lead + r_far * r_far
    front = r_sq >= r_corner_sq
    lead_cos_r = np.where(side_out, r_far,
                          np.where(front, np.sqrt(np.maximum(r_sq - lead * lead, 0.0)), r_in))
    lead_sin_r = np.where(side_out, -np.sqrt(np.maximum(r_sq - r_far * r_far, 0.0)),
                          np.where(front, lead, np.sqrt(np.maximum(r_sq - r_in * r_in, 0.0))))
    cs, sn = math.cos(sweep), math.sin(sweep)
    # 上限の角度 b = α_lead + Φ（r・cos b、r・sin b）
    lim_cos = lead_cos_r * cs - lead_sin_r * sn
    lim_sin = lead_sin_r * cs + lead_cos_r * sn
    within = np.where(lim_sin >= 0.0, (x < 0.0) | (toward >= lim_cos),
                      np.where(lead_sin_r >= 0.0, True, lim_sin * toward - lim_cos * x >= 0.0))
    return ring & within


def auto_stop_inside_body(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """base_link の点 (x, y) [m] が車体の外形の内側か（ファームの `AutoStopPath_IsInsideBody`。境界は外）。"""
    return ((x > AUTO_STOP_BODY_REAR_X_M) & (x < AUTO_STOP_BODY_FRONT_X_M)
            & (np.abs(y) < AUTO_STOP_BODY_HALF_WIDTH_M))


#: ABS の旗を立てる下限の車速 [m/s]。v0.16 のファームはスリップ率の分母に下限を置いて低速でも働くが、
#: MD の制動が車輪の止まる手前で抜ける（約0.6m/s から）ので、低速で ABS が削る場面はほとんど無い
ABS_MIN_SPEED_M_S = 0.25

#: `LIMITS`(0x0A、★v0.11) が返す値。**実機 STM32 の固定定数
#: （`DRIVE_MAX_SPEED_M_S`/`DRIVE_MAX_ACCEL_M_S2`/`DRIVE_MAX_TORQUE_NM`）と
#: 一致させること。** `docs/uart_protocol.md` §5.12 に記載の値が正
DRIVE_MAX_SPEED_M_S = _DRIVE_MAX_SPEED_M_S
#: ★v0.22: STM32 は `accel_limit` に上限を掛けない。ワイヤ（u16×0.001）で表せる最大を返す
DRIVE_MAX_ACCEL_M_S2 = 65.535
#: 走行中の揺れ（`_vibration`）の減衰の時定数 [s]（100Hz で極の半径 0.75。実機の自己相関に合わせた）
_VIB_TAU_S = 0.035
#: 同じく車速の揺れ（100Hz で極の半径 0.5・中心 17Hz → 隣との相関 0.39・2 つ先 −0.07）
_VIB_SPEED_TAU_S = 0.0144
_VIB_SPEED_HZ = 17.0
DRIVE_MAX_TORQUE_NM = _MAX_TARGET_TORQUE_NM   # raspi/msgs/convert.py が唯一の定義

#: 積分の刻み。細かくしても運動学モデルでは意味が薄く、粗いと舵の遅れが崩れる
STEP_S = 0.001
#: `advance_to` の 1 回で進める上限 [s]。これより長く呼ばれなかった（ホストが止まった）分は捨てる
ADVANCE_MAX_S = 0.25

_CMD_SCALE = {k: v[0] for k, v in packets.Command.META.items()}
_TLM_SCALE = {k: v[0] for k, v in packets.Telemetry.META.items()}


def _q(name: str, si: float, lo: int, hi: int) -> int:
    """SI → `TELEMETRY` の整数生値。**必ず飽和させる**（struct.pack が例外を投げる）。"""
    return max(lo, min(hi, int(round(si / _TLM_SCALE[name]))))


class VirtualStm32:
    """:param course: レイキャストと衝突判定に使う。走行中に差し替えられる
    :param lidar: `sim.lidar.VirtualLidar`。None なら LIDAR_SECTOR を出さない
    """

    def __init__(self, spec: VehicleSpec, course, params: SimParams,
                 lidar=None, seed: int = 0) -> None:
        self.spec = spec
        self.course = course
        self.params = params
        self.lidar = lidar
        self.rng = random.Random(seed)
        self._np_rng = np.random.default_rng(seed)
        #: 走行中の揺れ（`_vibration`）。乱数は別に持つ（揺れを入れても LiDAR などの乱数列は変わらない）
        self._vib_rng = random.Random(seed + 7919)
        self._vib = {"t": 0, "x": [[0.0, 0.0] for _ in range(3)]}

        self.vehicle = VehicleModel(spec, course.start)
        self._body = course.body_samples(spec.footprint)

        self._parser = FrameParser(expect_types=P2S_TYPES)
        self._enc = FrameEncoder()
        self._tx: list[tuple[int, bytes]] = []
        self._wire_free_ns = 0

        self._t0 = 0
        self._now = 0
        self._acc = 0.0
        self._clock_offset_us = self.rng.randrange(0, 1_000_000)

        self._cmd_seq_echo = 0
        self._cmd_ns = -COMMAND_TIMEOUT_NS
        self._cmd_flags = 0
        self._cmd_flags2 = 0
        self._brake_lamp_on = False
        self._brake_lamp_until_ns = 0
        self._steer_cmd_echo = 0.0
        self._input = DriveInput()
        #: 舵角を凍結している間の保持値（`None` = 凍結していない）
        self._steer_freeze: float | None = None
        #: ARM ビットが一度 0 になるまで ARM を受け付けない（起動直後・E-Stop 解除後・途絶復帰後）
        self._arm_locked = True
        self._arm_warned = False
        #: ARM が外れたあと、停車を待って最大制動を続ける期限（★v0.19。0 = 制動していない）
        self._arm_requested = False
        self._disarm_brake_until = 0
        #: フェイルセーフで長く停車して駆動電源を切った（ARM し直すまで入れない）
        self._drive_power_cut = False
        self._failsafe_still_s = 0.0
        self._brake_still_s = 0.0
        #: 駆動電源が入った時刻（MD の起動待ち `SimParams.md_boot_s` の起点。None = 切れている）
        self._power_on_ns: int | None = None
        #: LiDAR の給電（`SimParams.lidar_power_gate` が 1 のときだけ意味を持つ）
        self._lidar_on = False
        self._lidar_idle_ns = 0
        self._as_tick = 0
        self._as_hit = False

        #: 路面の摩擦を場所と時刻で変える（`sim/surface.py`。`None` = `VehicleSpec` の値のまま）。
        #: コースの JSON に `"surface"` があればその床から始める
        self.surface = Surface.for_course(spec.mu, course)
        self.estop_active = False
        self.auto_stop_active = False
        self.side_brake_active = False
        self.abs_active = False
        self.uart_timeout = True
        self.mode = packets.Mode.DISARM

        self.us_front = 0.0
        self._us_next_ns = 0                 #: 次に超音波を測る時刻（`US_PERIOD_NS` ごと）
        self.us_rear = 0.0
        self._last_collision_check = (0.0, 0.0)

        self._next_tlm = 0
        self._next_stats = 0
        self._boot_versions = 3
        self._boot_limits = 3
        # AUTO_STOP_MARGIN_CM は STM32 実機の既定が15cm。0.0 も範囲内の値として
        # 有効なため他の bool 系パラメータと違って見た目上は不正にならないが、
        # 未初期化のまま「マージン0cm」で動くとsimと実機の既定が食い違うので揃えておく（★v0.12）
        self._config: dict[int, float] = {
            packets.Param.AUTO_STOP_MARGIN_CM: 15.0,
            packets.Param.ABS_ENABLE: 1.0,  # ★v0.15 実機の既定は有効
            # ★v0.19 実機の既定は有効。位置保持のモデルは持たないので、シムでは ON/OFF の
            # 設定が往復するだけ（止まった車は制動だけで動かない）
            packets.Param.BRAKE_HOLD_ENABLE: 1.0,
        }
        self._stats = packets.Stats()
        #: `advance_to` が 1 回の進みを `ADVANCE_MAX_S` で頭打ちにした回数と、それで消えたシム時間 [s]
        self.advance_clamps = 0
        self.advance_lost_s = 0.0

    # ── 時計 ──

    def start(self, t_ns: int) -> None:
        self._t0 = self._now = t_ns
        self._wire_free_ns = t_ns
        self._next_tlm = t_ns
        self._next_stats = t_ns

    def stm_us(self, t_ns: int | None = None) -> int:
        """仮想 STM32 の µs 時計。Pi の時計とはオフセットもレートも違う。"""
        t = self._now if t_ns is None else t_ns
        drift = 1.0 + self.params.stm_clock_ppm * 1e-6
        return int(((t - self._t0) * drift) / 1000 + self._clock_offset_us) & 0xFFFFFFFF

    # ── Pi からの受信 ──

    def rx_bytes(self, data: bytes, t_ns: int) -> None:
        for f in self._parser.feed(data):
            self._stats.rx_frame_ok += 1
            self._handle(f, t_ns)
        self._stats.rx_crc_error = self._parser.stats.crc_error
        self._stats.rx_len_error = self._parser.stats.len_error
        self._stats.rx_unknown_type = self._parser.stats.unknown_type

    def _handle(self, frame, t_ns: int) -> None:
        msg = frame.decode()
        if isinstance(msg, packets.Command):
            self._on_command(msg, frame.seq, t_ns)
        elif isinstance(msg, packets.Ping):
            # T2 = 受信時刻、T3 = 送信時刻。どちらも仮想 STM32 の時計で
            self._emit(packets.Pong(ping_id=msg.ping_id,
                                    t_ping_rx_us=self.stm_us(t_ns),
                                    t_pong_tx_us=self.stm_us(t_ns)), t_ns)
        elif isinstance(msg, packets.VersionReq):
            self._emit_version(t_ns)
        elif isinstance(msg, packets.LimitsReq):
            self._emit_limits(t_ns)
        elif isinstance(msg, packets.ConfigSet):
            known = self.apply_config(msg.param_id, msg.value)
            self._emit(packets.ConfigAck(
                param_id=msg.param_id, applied=msg.value,
                result=packets.ConfigResult.OK if known else packets.ConfigResult.UNKNOWN_ID), t_ns)
        elif isinstance(msg, packets.ConfigGet):
            self._emit(packets.ConfigAck(
                param_id=msg.param_id, applied=self._config.get(msg.param_id, 0.0),
                result=packets.ConfigResult.OK), t_ns)

    def _brake_decel(self) -> float:
        return self._config.get(packets.Param.BRAKE_DECEL_M_S2, BRAKE_DECEL_PLACEHOLDER_M_S2)

    def apply_config(self, param_id: int, value: float) -> bool:
        """`CONFIG_SET` の中身を適用する。知っている `param_id` なら True。

        車に効くのは発進を終える積分の初期値・速度 FF・車速 PI のゲインだけ（ほかの `[control]` は値を持つだけ。
        TC・ABS の ON/OFF は旗の出し方に効く）。`sim.bench` は io_node を通さないので、
        `[control]` をこれで入れる。"""
        self._config[param_id] = value
        if param_id == packets.Param.LAUNCH_EXIT_TORQUE_NM:
            self.vehicle.set_launch_exit_torque(value)
        elif param_id == packets.Param.SPEED_FF_NM_PER_M_S2:
            self.vehicle.set_speed_ff(nm_per_m_s2=value)
        elif param_id == packets.Param.SPEED_FF_RR_NM:
            self.vehicle.set_speed_ff(rr_nm=value)
        elif param_id == packets.Param.SPEED_KP:
            self.vehicle.set_speed_gains(kp=value)
        elif param_id == packets.Param.SPEED_KI:
            self.vehicle.set_speed_gains(ki=value)
        return param_id in vars(packets.Param).values()

    def lamps(self, t_ns: int) -> dict:
        """灯火の状態（シムの描画用）。`docs/uart_protocol.md` §5.6.1 の表に合わせる。

        前照灯・尾灯は明るさ 0..1。ブレーキランプは `brake` が立っている間、または実際の減速度が
        1.5m/s² を超えてから 0.5m/s² を下回るまで（最短 0.3s）。ウィンカーは `_flags` と同じ点滅。
        """
        mode = (self._cmd_flags & packets.CMD_FLG_LIGHT_MASK) >> packets.CMD_FLG_LIGHT_SHIFT
        head = {0: 0.0, 1: 0.1, 2: 1.0}.get(mode, 0.0)
        if self._cmd_flags & packets.CMD_FLG_PASSING:
            head = 1.0
        tail = 0.1 if mode in (1, 2) else 0.0
        decel = -self.vehicle.accel_x
        if decel > 1.5:
            self._brake_lamp_until_ns = max(self._brake_lamp_until_ns, t_ns + 300_000_000)
            self._brake_lamp_on = True
        elif decel < 0.5 and t_ns >= self._brake_lamp_until_ns:
            self._brake_lamp_on = False
        if (self._cmd_flags & packets.CMD_FLG_BRAKE) or self._brake_lamp_on:
            tail = 1.0
        blink = (t_ns // (NS // 2)) % 2 == 0
        return {"head": head, "tail": tail,
                "winker_left": blink and bool(self._cmd_flags2 & packets.CMD_FLG2_WINKER_LEFT),
                "winker_right": blink and bool(self._cmd_flags2 & packets.CMD_FLG2_WINKER_RIGHT),
                "winker_left_req": bool(self._cmd_flags2 & packets.CMD_FLG2_WINKER_LEFT),
                "winker_right_req": bool(self._cmd_flags2 & packets.CMD_FLG2_WINKER_RIGHT)}

    def _on_command(self, c: packets.Command, seq: int, t_ns: int) -> None:
        # COMMAND 途絶（100ms）からの復帰は、ARM を一度 0 に戻すまで ARM を受け付けない
        # （ファーム vehicle.c。起動直後も `_cmd_ns` が過去なのでここに入る）
        if (t_ns - self._cmd_ns) > COMMAND_TIMEOUT_NS:
            self._arm_locked = True
        self._cmd_ns = t_ns
        self._cmd_seq_echo = seq
        self._cmd_flags = c.flags
        self._cmd_flags2 = c.flags2
        # mode=3（予約）はファームと同じく現モードを保つ（DISARM にしない）
        if c.mode in (0, 1, 2):
            self.mode = c.mode

        arm_requested = bool(c.flags & packets.CMD_FLG_ARM)
        if not arm_requested:
            self._arm_locked = False
            self._arm_warned = False
        # ロック中の ARM は外れているのと同じに扱う（駆動電源も入れない。走っていれば停車まで制動する）
        if arm_requested and self._arm_locked:
            arm_requested = False
            if not self._arm_warned:
                self._arm_warned = True
                self._emit(packets.Log(
                    severity=packets.LogSeverity.WARN,
                    message=b"ARM ignored: disarm once to re-arm (after e-stop / COMMAND loss)"),
                    t_ns)
        armed = arm_requested and self.mode != packets.Mode.DISARM
        if self.estop_active:
            armed = False       # E-Stop 中は COMMAND が一切効かない（実機と同じ）
        else:
            # ★v0.19: 走行中に ARM が外れたら、止まるまで駆動電源を切らず最大制動する
            # （`vehicle.c` の `UpdateDisarmBraking`）
            was_powered = self._drive_powered()
            if arm_requested:
                self._disarm_brake_until = 0
            elif self._arm_requested and not self._drive_power_cut:
                self._disarm_brake_until = t_ns + round(disarm_brake_timeout_s(self._brake_decel()) * NS)
            self._arm_requested = arm_requested
            # 長い停車で切った電源は、ARM を要求し直す（ロックを通った ARM）まで入れない
            if arm_requested:
                self._drive_power_cut = False
            if self._drive_powered() and not was_powered:
                self._power_on_ns = t_ns
            elif not self._drive_powered():
                self._power_on_ns = None
            # MD は給電から約1秒指令を受け付けず、その間は走らせない（ファームの `md_started`）
            if (armed and self.params.md_boot_s > 0 and self._power_on_ns is not None
                    and (t_ns - self._power_on_ns) < self.params.md_boot_s * NS):
                armed = False

        self._steer_cmd_echo = c.target_steer * _CMD_SCALE["target_steer"]
        self._input = DriveInput(
            armed=armed,
            brake=bool(c.flags & packets.CMD_FLG_BRAKE),
            torque_mode=bool(c.flags & packets.CMD_FLG_TORQUE_MODE),
            # ファームは目標車速を ±DRIVE_MAX_SPEED_M_S に収める（Drive_SetTargetSpeed）
            target_speed=max(-DRIVE_MAX_SPEED_M_S, min(DRIVE_MAX_SPEED_M_S,
                                                      c.target_speed * _CMD_SCALE["target_speed"])),
            target_steer=self._steer_cmd_echo,
            accel_limit=c.accel_limit * _CMD_SCALE["accel_limit"],
            # ファームは steer_rate_limit=0 を既定の 0.5rad/s と読む（`vehicle.h` の
            # VEHICLE_DEFAULT_STEER_RATE_RAD_S）。DriveInput の 0 は「制限なし」なので読み替える
            steer_rate_limit=(c.steer_rate_limit * _CMD_SCALE["steer_rate_limit"]
                              if c.steer_rate_limit > 0 else DEFAULT_STEER_RATE_RAD_S),
            brake_torque=c.brake_torque * _CMD_SCALE["brake_torque"],
            target_torque=c.target_torque * _CMD_SCALE["target_torque"],
            launch=armed and bool(c.flags2 & packets.CMD_FLG2_LAUNCH),
        )

    # ── 進行 ──

    def advance_to(self, t_ns: int) -> None:
        """固定ステップで積分し、送るべきパケットをキューに積む。"""
        if self._t0 == 0:
            self.start(t_ns)
        if t_ns <= self._now:
            return
        # 一度に進めすぎない（デバッガで止めた後などに何万ステップも回さない）。**頭打ちにした分のシム時間は
        # 消える**（車が進まないまま時計だけ進む）ので、回数と消えた秒を数える（`sim.bench` が結果を無効にする）
        dt_total = (t_ns - self._now) / NS
        if dt_total > ADVANCE_MAX_S:
            self.advance_clamps += 1
            self.advance_lost_s += dt_total - ADVANCE_MAX_S
            dt_total = ADVANCE_MAX_S
        self._now = t_ns

        self._acc += dt_total
        # TELEMETRY はスナップショットを取った時刻に、その時刻の中身で送る（ファームは
        # `Telemetry_Update` が 100Hz でスナップショットを取り、その時刻を `t_us` に載せる）。
        # `t_ns` まで積分してから過去の時刻で送ると、中身が `t_us` より最大
        # `read_timeout`（5ms）新しくなり、遅延試験が小さく出る。積分を刻むたびに、
        # 境界を過ぎたらその場で取る
        t_state = t_ns - int(round(self._acc * NS))       # 積分済みの車両の状態の時刻
        while self._acc >= STEP_S:
            self._emit_due_telemetry(t_state)
            self._acc -= STEP_S
            self._substep(STEP_S)
            t_state += int(STEP_S * NS)
            self._poll_lidar(t_state)       # セクタの時刻を過ぎたら、その時点の姿勢で撃つ
        self._emit_due_telemetry(t_state)

        if self._boot_versions > 0:
            self._boot_versions -= 1
            self._emit_version(t_ns)
        if self._boot_limits > 0:
            self._boot_limits -= 1
            self._emit_limits(t_ns)

        while t_ns >= self._next_stats:
            self._stats.t_us = self.stm_us(self._next_stats)
            self._emit(self._stats, self._next_stats)
            self._next_stats += NS // STATS_HZ

        self._poll_lidar(t_ns)

    def _drive_powered(self) -> bool:
        """駆動電源が入っているか。ARM を要求している間と、外れたあと停車を待って制動している間。"""
        return (self._arm_requested or bool(self._disarm_brake_until)) and not self._drive_power_cut

    def _lidar_powered(self, t_ns: int) -> bool:
        """LiDAR が回っているか。ファームは ARM を要求している間（と外れて5秒）だけ給電する。"""
        if self.lidar is None:
            return False
        if self.params.lidar_power_gate <= 0:
            return True
        if self._arm_requested and not (self.uart_timeout or self.estop_active):
            self._lidar_on = True
            self._lidar_idle_ns = t_ns
        elif self._lidar_on and t_ns - self._lidar_idle_ns >= LIDAR_IDLE_OFF_NS:
            self._lidar_on = False
            self.lidar.power_off()
        return self._lidar_on

    def _poll_lidar(self, t_ns: int) -> None:
        if self.lidar is not None and self._lidar_powered(t_ns):
            for gen_ns, pkt in self.lidar.poll(t_ns, self.vehicle, self.stm_us):
                self._emit(pkt, gen_ns)

    def _emit_due_telemetry(self, t_state: int) -> None:
        """車両の状態が `t_state` まで進んだ時点で、スナップショットの時刻を過ぎた TELEMETRY を送る。"""
        while t_state >= self._next_tlm:
            self._emit(self._telemetry(self._next_tlm), self._next_tlm)
            self._next_tlm += NS // TELEMETRY_HZ

    def _substep(self, dt: float) -> None:
        v = self.vehicle
        cmd = self._input

        # COMMAND 途絶 → 最大制動（舵角は最後の値を保持する）
        self.uart_timeout = (self._now - self._cmd_ns) > COMMAND_TIMEOUT_NS
        if self.uart_timeout or self.estop_active:
            # 駆動電源が入っていれば最大制動（停車して30秒たつまでは電源を切らない）。
            # 入っていなければ（一度も ARM していない・DISARM 済み）制動する手段が無い
            powered = self._drive_powered()
            cmd = DriveInput(armed=powered, brake=powered, brake_torque=0.0,
                             target_steer=v.steer_actual)
            # 止まったまま長く保持し続けない（過熱・電池消耗）。切ったあとは ARM し直すまで入れない。
            # ファームと同じく「制動して止まった」（ブレーキホールドの条件 `_brake_still_s`）が成り立ってから
            # 数える。その条件は途絶の前の制動の指令から続いていてよい（`vehicle.c` の UpdateBrakeHold は
            # 上位の制動とフェイルセーフで同じタイマを使う。tools/fwsim/tests/test_vehicle_logic.py が照合）
            if powered and self._brake_still_s >= BRAKE_HOLD_DELAY_S:
                self._failsafe_still_s += dt
                if self._failsafe_still_s >= FAILSAFE_POWER_OFF_S:
                    self._drive_power_cut = True
                    self._disarm_brake_until = 0
                    self._failsafe_still_s = 0.0
            else:
                self._failsafe_still_s = 0.0
        else:
            self._failsafe_still_s = 0.0
        if not (self.uart_timeout or self.estop_active) and self._disarm_brake_until:
            # ★v0.19: ARM が外れたあとの停止待ち。止まるか時間切れで駆動電源を切る
            if abs(v.speed) < DISARM_BRAKE_STANDSTILL_M_S or self._now >= self._disarm_brake_until:
                self._disarm_brake_until = 0
            else:
                cmd = DriveInput(armed=True, brake=True, brake_torque=0.0,
                                 target_steer=v.steer_actual)

        # 途絶・E-Stop・DISARM 中は舵角を凍結する（ファームは `applied_steer_rad` を保持する）。
        # 駆動のフェイルセーフとは別。凍結の瞬間の参照舵角を保つ
        frozen = (self.uart_timeout or self.estop_active or not cmd.armed
                  or cmd is not self._input and self._disarm_brake_until != 0)
        if frozen:
            if self._steer_freeze is None:
                self._steer_freeze = v.steer_ref
            cmd = dataclasses.replace(cmd, target_steer=self._steer_freeze, steer_rate_limit=0.0,
                                      hold_steer=True)
        else:
            self._steer_freeze = None

        # サイドブレーキ。**個別車輪の位置制御モデルを持たないため、
        # 最大制動として近似する**（実車は速度に関わらず後輪を機械的に位置固定するが、
        # 運動学モデルでは表現できない）
        self.side_brake_active = bool(self._cmd_flags2 & packets.CMD_FLG2_SIDE_BRAKE) and cmd.armed
        if self.side_brake_active:
            cmd = DriveInput(armed=cmd.armed, brake=True, brake_torque=0.0,
                             target_steer=cmd.target_steer,
                             steer_rate_limit=cmd.steer_rate_limit, side_brake=True)

        # 超音波（前後 1 本ずつのレイキャスト）と auto_stop
        # 超音波は実物も約 60ms 周期でしか測れない（`ultrasonic.h`）。積分の刻みごとにレイを撃つと
        # シムの負荷の大半を占め、ホストが詰まって指令が途切れた
        if self._now >= self._us_next_ns:
            self._us_next_ns = self._now + US_PERIOD_NS
            self._update_ultrasonic()
        self.auto_stop_active = self._auto_stop_should_brake(cmd)
        if self.auto_stop_active:
            cmd = DriveInput(armed=cmd.armed, brake=True, brake_torque=0.0,
                             target_steer=cmd.target_steer,
                             steer_rate_limit=cmd.steer_rate_limit)

        # v0.15: ABS。制動の減速度がグリップで頭打ちになる場面（実機で ABS が制動を削る場面）に
        # 旗だけ立てる。車輪の回転を持たないモデルなので、ABS を切ったときのロックは表せない
        # （`sim/vehicle.py` の `brake_decel`）。低速（`ABS_MIN_SPEED_M_S` 未満）では立てない
        self.abs_active = (cmd.brake and cmd.armed and not self.side_brake_active
                           and self._config.get(packets.Param.ABS_ENABLE, 1.0) != 0.0
                           and abs(v.speed) >= ABS_MIN_SPEED_M_S
                           and brake_decel(v.spec, cmd, v.speed)[1])

        if self.surface is not None:
            v.grip_lat, v.grip_long = self.surface.scale(v.x, v.y, (self._now - self._t0) / NS)
        v.apply(cmd)
        v.step(dt)
        # ブレーキホールドの条件（制動していて 0.2m/s 未満が続いている時間。`vehicle.c` の UpdateBrakeHold）
        if cmd.armed and cmd.brake and abs(v.speed) < BRAKE_HOLD_SPEED_M_S:
            self._brake_still_s += dt
        else:
            self._brake_still_s = 0.0

        # 衝突判定は 1cm 動くごと。毎ステップ撃つ必要はない
        px, py = self._last_collision_check
        if (v.x - px) ** 2 + (v.y - py) ** 2 >= 1e-4:
            self._last_collision_check = (v.x, v.y)
            v.note_collision(self.course.collides(v.x, v.y, v.yaw, self._body))
        elif v.collided:
            v.note_collision(self.course.collides(v.x, v.y, v.yaw, self._body))

    def _update_ultrasonic(self) -> None:
        v = self.vehicle
        p = self.params
        for name, attr in (("us_front", "us_front"), ("us_rear", "us_rear")):
            sx, sy, syaw = self.spec.sensor_pose(name)
            c, s = math.cos(v.yaw), math.sin(v.yaw)
            wx, wy = v.x + sx * c - sy * s, v.y + sx * s + sy * c
            d = self.course.ray(wx, wy, v.yaw + syaw, p.us_max_range_m)
            if d > 0 and p.us_noise_sigma_m > 0:
                d = max(0.0, d + self.rng.gauss(0.0, p.us_noise_sigma_m))
            setattr(self, attr, d)

    def _auto_stop_should_brake(self, cmd: DriveInput) -> bool:
        """ファームの自動停止（`vehicle.c` の `IsAutoStopObstacleAhead` と保持）。

        一度作動したら、止まるまで解除しない（減速で停止距離が縮み「範囲外」になって再加速→再作動を
        繰り返すのを避ける）。止まってからは毎回判定し直す。"""
        if (self.uart_timeout or self.estop_active or not cmd.armed
                or not (self._cmd_flags & packets.CMD_FLG_AUTO_STOP)):
            return False
        v = self.vehicle
        moving = abs(v.speed_measured) > AUTO_STOP_DIRECTION_DEADBAND_M_S
        if self.auto_stop_active and moving:
            return True
        tick, self._as_tick = self._as_tick, (self._as_tick + 1) % _AUTO_STOP_EVERY_STEPS
        if tick == 0:
            inp = self._input
            want = inp.target_torque if inp.torque_mode else inp.target_speed
            self._as_hit = self._auto_stop_obstacle(want)
        return self._as_hit

    def _auto_stop_obstacle(self, desired_direction: float) -> bool:
        """進行方向（ほぼ静止なら指令の向き）の、停止距離以内に障害物があるか。逆方向は見ない。"""
        v = self.vehicle
        speed = v.speed_measured
        forward = (speed >= 0.0) if abs(speed) > AUTO_STOP_DIRECTION_DEADBAND_M_S \
            else (desired_direction >= 0.0)
        av = abs(speed)
        delay_s = (AUTO_STOP_SENSOR_DELAY_S + AUTO_STOP_LIDAR_PERIOD_S
                   + self._config.get(packets.Param.MD_TORQUE_LAG_S, MD_TORQUE_LAG_PLACEHOLDER_S))
        d_stop_cm = ((av * delay_s + av * av / (2.0 * self._brake_decel())) * 100.0
                     + self._config.get(packets.Param.AUTO_STOP_MARGIN_CM, 15.0))
        lidar_fresh = lidar_hit = False
        lid = self.lidar
        if lid is not None and lid.last_emit_ns and (self._now - lid.last_emit_ns) < LIDAR_TIMEOUT_NS:
            lidar_fresh = True
            d = lid.last_scan[_AS_BINS[forward]]                         # m。0 = 無効
            cx, cy = _AS_DIR[forward]
            curvature = math.tan(v.steer_actual) / AUTO_STOP_WHEELBASE_M
            px, py = AUTO_STOP_LIDAR_X_M + d * cx, d * cy
            inside = auto_stop_path_contains(px, py, forward, curvature, d_stop_cm / 100.0)
            n = int(np.count_nonzero((d > 0.0) & inside & ~auto_stop_inside_body(px, py)))
            lidar_hit = n >= AUTO_STOP_LIDAR_MIN_POINTS
        us_cm = (self.us_front if forward else self.us_rear) * 100.0
        off = AUTO_STOP_ULTRASONIC_OFFSET_CM[forward]
        us_valid = us_cm > 0.0
        us_near = us_valid and us_cm < AUTO_STOP_ULTRASONIC_NEAR_CM + off
        # LiDAR が使えないときだけ、超音波が停止距離で見る
        us_fallback = us_valid and not lidar_fresh and us_cm < d_stop_cm + off
        return lidar_hit or us_near or us_fallback

    # ── テレメトリ ──

    def _flags(self, t_ns: int) -> int:
        f = self.mode & packets.FLG_MODE_MASK
        if self._input.armed and not self.estop_active and not self.uart_timeout:
            f |= packets.FLG_ARMED
        # ★v0.19: 駆動電源。ARM を要求している間と、外れたあと停車を待って制動している間
        if self._drive_powered():
            f |= packets.FLG_DRIVE_POWER_ON
        if self.estop_active:
            f |= packets.FLG_ESTOP_ACTIVE
        if self.uart_timeout:
            f |= packets.FLG_UART_TIMEOUT
        if self.auto_stop_active:
            f |= packets.FLG_AUTO_STOP_ACTIVE
        if self.side_brake_active:
            f |= packets.FLG_SIDE_BRAKE_ACTIVE
        if self.abs_active:
            f |= packets.FLG_ABS_ACTIVE
        if self.vehicle.launching:
            f |= packets.FLG_LAUNCH_ACTIVE
        # ★ 作り物: このモデルは後輪の回転を持たないので TC そのものは無い。駆動の加速度が
        #   グリップの上限で頭打ちになっている間（実機なら TC が介入する場面）に旗だけ立てる。
        if (self.vehicle.accel_capped and self._input.armed
                and self._config.get(packets.Param.TC_ENABLE, 1.0) != 0.0):
            f |= packets.FLG_TC_ACTIVE
        # v0.14: ウィンカー。点滅周期は暫定 1Hz（0.5s ON / 0.5s OFF）。
        # **実際の周期は STM32 側の実装依存**なので、ここは GUI 配線の確認用の近似
        blink = (t_ns // (NS // 2)) % 2 == 0
        if blink and (self._cmd_flags2 & packets.CMD_FLG2_WINKER_LEFT):
            f |= packets.FLG_WINKER_LEFT_ACTIVE
        if blink and (self._cmd_flags2 & packets.CMD_FLG2_WINKER_RIGHT):
            f |= packets.FLG_WINKER_RIGHT_ACTIVE
        f |= packets.FLG_IMU_OK | packets.FLG_STEER_CENTER_VALID
        if self.lidar is not None:
            f |= packets.FLG_LIDAR_OK
        return f

    def _vibration(self, t_ns: int) -> list[float]:
        """走行中の揺れ 3 本（ヨーレート・車速・実舵角。それぞれ分散 1）。

        白色雑音を 2 次の共振（中心 `vib_hz`、減衰の時定数 `_VIB_TAU_S`）に通したもの。実機の
        雑音は隣の標本と 0.4〜0.8 の相関があり、3〜5 標本先で負になる（`sim/params.py` の
        `REAL_VIBRATION`）。白色のままだと、学習側の 30〜50ms のローパスでほとんど消えてしまう。
        """
        st = self._vib
        dt = (t_ns - st["t"]) / NS if st["t"] else 0.01
        st["t"] = t_ns
        if not 1e-4 < dt < 0.1:
            dt = 0.01
        out = []
        for k, x in enumerate(st["x"]):
            # 車速（k = 1）は相関が短い（実機: 隣 0.4〜0.6・2 つ先はほぼ 0）
            tau, hz = (_VIB_SPEED_TAU_S, _VIB_SPEED_HZ) if k == 1 else (_VIB_TAU_S, self.params.vib_hz)
            r = math.exp(-dt / tau)
            a1 = 2.0 * r * math.cos(2.0 * math.pi * hz * dt)
            a2 = -r * r
            # 出力の分散が 1 になる入力の大きさ（AR(2) の定常分散）
            gain = math.sqrt(max(1e-9, (1.0 + a2) * ((1.0 - a2) ** 2 - a1 * a1) / (1.0 - a2)))
            y = a1 * x[0] + a2 * x[1] + gain * self._vib_rng.gauss(0.0, 1.0)
            x[1], x[0] = x[0], y
            out.append(y)
        return out

    def _telemetry(self, t_ns: int) -> packets.Telemetry:
        v = self.vehicle
        p = self.params
        # ★ オドメトリと IMU の誤差。**ここを 0 にすると推測航法が完璧になり、
        #   SLAM を入れる意味がシミュレータ上で消える**（`sim/params.py` 参照）。
        #   距離は倍率誤差（タイヤの摩耗・スリップぶん）＋ノイズ、ヨーレートは bias（方位ドリフトの正体）
        odom = [d * (1.0 + p.odom_scale_err)
                + (self.rng.gauss(0.0, p.odom_noise_m) if p.odom_noise_m > 0 else 0.0)
                for d in v.odom_front]
        yaw_rate = v.yaw_rate_measured * (1.0 + p.gyro_scale_err) + math.radians(
            p.gyro_bias_dps
            + (self.rng.gauss(0.0, p.gyro_noise_dps) if p.gyro_noise_dps > 0 else 0.0))
        # 走行中の揺れ（`SimParams.vib_*`。既定 0 なら乱数も引かない＝今までと同じ結果）
        speed_meas, steer_meas = v.speed_measured * (1.0 + p.speed_scale_err), v.steer_actual
        if p.vib_gyro_dps_per_m_s > 0 or p.vib_speed_ratio > 0 or p.vib_steer_rad > 0:
            vib = self._vibration(t_ns)
            sp = abs(v.speed)
            yaw_rate += math.radians(p.vib_gyro_dps_per_m_s) * sp * vib[0]
            speed_meas += p.vib_speed_ratio * sp * vib[1]
            steer_meas += p.vib_steer_rad * min(1.0, sp / 0.5) * vib[2]
        load = abs(v.speed) / 3.0                       # 0..1 の目安
        # 1輪あたりの指令トルク（正=駆動 / 負=制動）。実機は TC・ABS 適用後の最終指令値を返す。
        # 縦加速度から `vehicle.brake_decel`/`next_speed` の式を逆算して求める（GUI の
        # 制動表示・トルクゲージが実機と同じ向きで動くように）
        if v.cmd.torque_mode:
            torque = v.cmd.target_torque
        else:
            sp = self.spec
            a = v.accel_x
            if a < 0 and sp.brake_decel_per_nm > 1e-6:
                # 実測の「制動トルク→減速度」（`brake_decel_per_nm`）の逆算。転がり抵抗ぶんは差し引く
                torque = -max(0.0, -a - sp.rolling_resistance) / sp.brake_decel_per_nm
            else:
                torque = a * sp.mass * sp.wheel_radius / max(1e-6, sp.drive_ratio)
            torque = max(-DRIVE_MAX_TORQUE_NM, min(DRIVE_MAX_TORQUE_NM, torque))
        cur = torque / max(1e-3, self.spec.wheel_radius) * 0.5
        vd = 11.2 - 1.6 * load - 0.05 * self.rng.random()
        vs = 8.2 - 0.1 * self.rng.random()
        temp = 25 + int(20 * load)

        return packets.Telemetry(
            t_us=self.stm_us(t_ns),
            flags=self._flags(t_ns),
            # 実機の speed はカルマンフィルタ（遅れ `VehicleSpec.speed_kf_lag_s`）、wheel_speed はローパス後（`speed_filter_s`、約10ms）
            speed=_q("speed", speed_meas, -32768, 32767),
            yaw_rate=_q("yaw_rate", yaw_rate, -32768, 32767),
            steer_actual=_q("steer_actual", steer_meas, -32768, 32767),
            # 実機の `steer_cmd_echo` は受理した指令そのものではなく、`steer_rate_limit`
            # でランプさせた参照舵角（`sim/vehicle.py` の `steer_ref`）。0.524rad の
            # ステップに約75ms（=0.524/7.0rad/s）かけて追従する様子が実機ログで見えている
            steer_cmd_echo=_q("steer_cmd_echo", v.steer_ref, -32768, 32767),
            wheel_speed=[_q("wheel_speed", w, -32768, 32767) for w in v.wheel_speed_measured],
            odom_dist=[_q("odom_dist", d, -(1 << 31), (1 << 31) - 1) for d in odom],
            # 機体座標系は X=前・Y=左・Z=上（前進加速で accel_x>0、左旋回で accel_y>0）。
            # ファームは `ChipToBody` でこの向きに直して出す
            accel_x=_q("accel_x", v.accel_x, -32768, 32767),
            accel_y=_q("accel_y", v.accel_lateral, -32768, 32767),
            accel_z=_q("accel_z", 9.81, -32768, 32767),
            pitch=0, roll=0,
            motor_current=[_q("motor_current", cur, -32768, 32767),
                           _q("motor_current", cur, -32768, 32767),
                           _q("motor_current", abs(v.steer_actual) * 0.4, -32768, 32767)],
            torque_cmd=[_q("torque_cmd", torque, -32768, 32767)] * 2,
            # TC/TV 未実装（タイヤモデルが無い）なので、スリップは常に0・上限は常に全開で返す
            slip=[0, 0],
            tc_limit_nm=[_q("tc_limit_nm", DRIVE_MAX_TORQUE_NM, -32768, 32767)] * 2,
            # ★v0.16: 絞る前の要求＝指令（絞らない）、ABS の上限は全開、TV は無い
            torque_req=[_q("torque_req", torque, -32768, 32767)] * 2,
            abs_limit_nm=_q("abs_limit_nm", DRIVE_MAX_TORQUE_NM, -32768, 32767),
            tv_ratio=0, tv_moment_nm=0,
            # ★v0.24: シムはカルマンフィルタを持たない。加速度は測った値、バイアス・ゲートは無し
            accel_kf=_q("accel_x", v.accel_x, -32768, 32767),
            accel_bias_kf=0, kf_gated=0,
            kf_z_rms_dist=0, kf_z_rms_accel=0, kf_rho_dist=0, kf_rho_accel=0,
            front_angle=[0, 0],
            temp=[temp, temp, 25 + int(10 * abs(v.steer_actual)), 40],
            batt_voltage_drive=_q("batt_voltage_drive", vd, 0, 255),
            batt_voltage_signal=_q("batt_voltage_signal", vs, 0, 255),
            batt_current_drive=_q("batt_current_drive", abs(cur) * 2, 0, 255),
            batt_current_signal=_q("batt_current_signal", 0.6, 0, 255),
            us_front=_q("us_front", min(self.us_front, 5.1), 0, 255),
            us_rear=_q("us_rear", min(self.us_rear, 5.1), 0, 255),
            md_status=[packets.MDS_RUNNING | packets.MDS_COMM_OK | packets.MDS_LIMIT_SYNCED] * 3,
            cmd_seq_echo=self._cmd_seq_echo,
        )

    def _emit_version(self, t_ns: int) -> None:
        self._emit(packets.Version(protocol_version=PROTOCOL_VERSION,
                                   fw_id=FW_ID, build_epoch=0), t_ns)

    def _emit_limits(self, t_ns: int) -> None:
        """★v0.11。`VERSION` と同じタイミングで自動送信 + `LIMITS_REQ` への応答。"""
        self._emit(packets.Limits(
            max_speed_m_s=DRIVE_MAX_SPEED_M_S,
            max_accel_m_s2=DRIVE_MAX_ACCEL_M_S2,
            max_torque_nm=DRIVE_MAX_TORQUE_NM,
            max_steer_rad=self.spec.max_steer), t_ns)

    # ── 送信キュー ──

    def _emit(self, packet, gen_ns: int) -> None:
        """パケットを線上に載せる。**UART の直列化時間ぶん詰まる。**

        1000000bps では TELEMETRY(81B) が 0.81ms、LIDAR_SECTOR(76B) が 0.76ms かかる。
        TELEMETRY 100Hz・LiDAR 120Hz で合計約17.6kB/s ＝ 帯域の約18%（250000bps・TELEMETRY 50Hz の頃は
        51% で、実際に順番待ちが起きていた）。
        ここを無視すると「全部が同時刻に届く」不自然に綺麗なシムになる。
        """
        frame = self._enc.encode(packet)
        if self.params.uart_bit_error_rate > 0:
            frame = self._corrupt(frame)
        start = max(self._wire_free_ns, gen_ns)
        end = start + len(frame) * BYTE_NS
        self._wire_free_ns = end
        self._tx.append((end, frame))

    def _corrupt(self, frame: bytes) -> bytes:
        p = self.params.uart_bit_error_rate
        if self.rng.random() >= p * len(frame) * 8:
            return frame
        buf = bytearray(frame)
        i = self.rng.randrange(len(buf))
        buf[i] ^= 1 << self.rng.randrange(8)
        return bytes(buf)

    def due_bytes(self, t_ns: int) -> bytes:
        """到着時刻を過ぎたフレームをまとめて返す。"""
        if not self._tx:
            return b""
        out = bytearray()
        keep = []
        for arrive, frame in self._tx:
            if arrive <= t_ns:
                out += frame
            else:
                keep.append((arrive, frame))
        self._tx = keep
        return bytes(out)

    def next_due_ns(self) -> int | None:
        """次にフレームが到着する時刻。`SimLink.poll()` が「何秒寝てよいか」に使う。

        まだ積んでいない次の TELEMETRY（スナップショット＋線上の時間）も含める。含めないと、
        線上に何も無い間は `read_timeout` まるごと寝て、スナップショットの時刻を寝過ごした。"""
        nxt = [a for a, _ in self._tx]
        if self._next_tlm:
            nxt.append(self._next_tlm + TELEMETRY_WIRE_NS)
        return min(nxt, default=None)

    def flush_tx(self) -> None:
        """Pi 側の `reset_input_buffer()` に対応。線上のものを捨てる。"""
        self._tx.clear()

    # ── sim.gui からの操作 ──

    def set_course(self, course) -> None:
        self.course = course
        self._body = course.body_samples(self.spec.footprint)
        self.surface = Surface.for_course(self.spec.mu, course)
        self.vehicle.grip_lat = self.vehicle.grip_long = 1.0     # 前のコースの床を持ち越さない
        self.vehicle.reset(course.start)
        if self.lidar is not None:
            self.lidar.course = course

    def reset_pose(self) -> None:
        self.vehicle.reset(self.course.start)

    def set_estop(self, active: bool) -> None:
        if self.estop_active and not active:
            self._arm_locked = True          # 解除後は ARM を一度 0 にするまで受け付けない
        self.estop_active = active
