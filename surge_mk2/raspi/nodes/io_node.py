"""io_node — STM32 との UART 送受信ノード。

    .venv/bin/python -m raspi.nodes.io_node                # ライブ状態表示＋バス配信
    .venv/bin/python -m raspi.nodes.io_node --duration 10  # 10秒で終了
    .venv/bin/python -m raspi.nodes.io_node --quiet        # 表示なし（統計のみ最後に）
    .venv/bin/python -m raspi.nodes.io_node --log          # logs/ に .sfl を記録
    .venv/bin/python -m raspi.nodes.io_node --no-bus       # バスを使わない（診断用）
    .venv/bin/python -m raspi.nodes.io_node --allow-arm    # ★ モータを回せる状態にする
    .venv/bin/python -m raspi.nodes.io_node --sim          # Mac 上のシミュレータに繋ぐ（`sim/`）

やること:
- 起動時に VERSION_REQ → VERSION を照合（protocol_version が一致するまで ARM しない）、
  LIMITS_REQ → LIMITS で車両の物理的な上限値を取得（★v0.11。速度・舵角クランプに使う）
- PING を 5Hz（最初の3秒は 20Hz）で送り、PONG から時刻同期を推定
- COMMAND を 100Hz で送る（STM32 の COMMAND タイムアウトを防ぐハートビートを兼ねる）
- TELEMETRY / STATS / PONG / VERSION / LIDAR を受信・集計
- リンク健全性（TELEMETRY 途絶 100ms=警告 / 200ms=FAULT）を判定
- **バスへ配信**: `vehicle_state`(100Hz) / `scan`(10Hz) / `diag/link`(10Hz) / `hb/io`(10Hz)
- **バスから購読**: `cmd`（走行指令）、`log/ctrl`（`.sfl` 記録の開始/停止）
- 送受信フレームを生のまま `.sfl` に記録（`--log` で起動時から、または `log/ctrl`
  でセッション中いつでも GUI から開始/停止できる。§後述）

## COMMAND の安全設計 — 独立した条件が全部そろわないとモータは回らない

1. **`--allow-arm` が無ければ DISARM 固定。** GUI・WS・バスに何が流れていようと
   ここで断つ。判断を1箇所に閉じないと「どこかで解禁されていた」が起きる。
   **STM32 と話が合っていない間も同じく DISARM 固定**（`_arm_block_reason`）:
   `protocol_version` が一致しない・未確認、`vehicle.toml` の `[control]`（ステアのリンクの
   換算を含む）が STM32 に入っていない
   **E-Stop・駆動電源ラッチ・STM32 の再起動・GUI の E-Stop（`ui/event`）の後は、人が ARM を
   入れ直すまで DISARM 固定**（`_update_rearm_latch`）。STM32 は E-Stop を解除した次の周期から
   指令をそのまま実行するので、ARM 付きの指令を流し続けていると、車のそばでボタン2を押した瞬間に
   走り出す。「入れ直した」に数えるのは人の `arm=False` だけ（デッドマンなど `SYSTEM_CMD_SOURCES` は数えない）。
   **GPIO6 を開けずハートビートを出せていない間も DISARM 固定**（`--no-heartbeat` を明示したときを除く）
2. **`cmd` が 150ms 途絶したら止める。** publish 側（GUI や planning_node）が死んだ＝
   上位が落ちた。**走っていたなら、まず最大制動を送り、止まってから DISARM に落とす**
   （`_failsafe_packet`）。いきなり DISARM を送ると STM32 は駆動電源を切り、モータドライバごと
   落ちて制動できずに惰行する（v0.19 の STM32 は自分でも止まるまで電源を切らないが、
   上位が壊れたときに下位だけが守る構造にしない）。`TELEMETRY` の途絶・telemetry_node の
   デッドマンも同じ扱い。**どれもラッチはしない**: 原因が収まれば、ARM のまま届いている `cmd` を
   ARM の入れ直し無しでそのまま通して走行を再開する（仕様。`_command_packet` のコメント）
3. **Pi 側でも速度・舵角を上限でクランプする。** STM32 にも上限はあるが、
   下位だけが守る構造にしない。上限は STM32 から取得した `LIMITS`（★v0.11・
   車両の物理的な上限）を使う。**`LIMITS` を受け取るまでは ARM を通さない**（`_arm_block_reason`。
   VERSION と同じ扱い）。`--max-speed`/`--max-steer` は ARM していない間の表示用の既定で、
   走行の上限には使われない（`_command_packet`）

さらに GPIO6 ハートビート（第1層）と STM32 の COMMAND タイムアウト（第2層）が
下にある。ここは第3層（`docs/system_overview.md` §8）。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import sys
import threading
import time

from dataclasses import dataclass
from pathlib import Path


from raspi.core.bus_bridge import BusBridge
from raspi.core.control_params import ControlParamSync, disarm_brake_timeout_s, load_control_params
from raspi.core.stereo_obs import scan_to_obs
from raspi.core.steer_guard import GIVE_UP, PAUSE, RESUME, SteerGuard
from raspi.core.link_tracker import (
    LinkState,
    LinkTracker,
    format_status,
    write_status,
)
from raspi.io.gpio import (
    PIN_BUZZER,
    PIN_HEARTBEAT,
    PIN_LED_GREEN,
    PIN_LED_RED,
    MELODY_BOOT,
    MELODY_GUI_CONNECT,
    Buzzer,
    Heartbeat,
    Indication,
    StatusIndicator,
    open_output,
    open_tone,
)
from raspi.io.heartbeat_native import NativeHeartbeat
from raspi.io.serial_link import SerialLink
from raspi.msgs import SPEED_DEADBAND_MPS, DriveCmd, Heartbeat as HbMsg, command_from_cmd
from raspi.msgs.types import (
    CMD_SOURCE_DEADMAN,
    SYSTEM_CMD_SOURCES,
    TOPIC_CMD,
    TOPIC_HB_PREFIX,
    TOPIC_LOG_CTRL,
    TOPIC_SCAN_STEREO,
    TOPIC_UI_EVENT,
)
from raspi.proto import UART_BAUD, packets
from raspi.proto.generated.packets import PROTOCOL_VERSION
from raspi.rec.framelog import AsyncFrameLog, FrameLogWriter, default_log_path
from raspi.rec import logclean
from raspi.core.atomic import atomic_write_text
from raspi.core.cleanup import quiet_close
from raspi.core.vehicle import Vehicle
from raspi.core.log import get_logger, setup_logging

_log = get_logger("io")

__all__ = ["IoNode", "LinkState"]

NS = 1_000_000_000
COMMAND_HZ = 100
#: ループ1周の待ちの上限 [s]（何も来なくても起きてハートビートの kick・定期送信を回す。
#: `SerialLink` の `read_timeout` と同じ）
LINK_WAIT_S = 0.005
PING_HZ = 5
PING_WARMUP_HZ = 20
WARMUP_S = 3.0
LINKSTATS_HZ = 1
DIAG_HZ = 10
HB_HZ = 10

#: 異常系（`cmd` 途絶・`TELEMETRY` 途絶・デッドマン）で、DISARM に落とす前に最大制動を続ける時間の上限は、
#: 最高速からでも止まり切れる長さ（STM32 の DISARM 後の制動と同じ式 `disarm_brake_timeout_s`、減速度は toml の
#: `brake_decel_m_s2`。`IoNode.failsafe_brake_max_ns`）。`TELEMETRY` が見えていれば停止を確認した時点で切り上げる。
#: 見えていなければここまで続ける。toml を読めないとき（ARM は通らない）は減速度の下限で見積もる
FAILSAFE_BRAKE_DECEL_FALLBACK_M_S2 = 0.5
#: 停止（|車速| < `SPEED_DEADBAND_MPS`）がこれだけ続いたら「止まった」とみなして DISARM に落とす
FAILSAFE_STOPPED_NS = 300_000_000
#: telemetry_node がデッドマン（GUI の指令の途絶）で流す `cmd` の発行元
DEADMAN_SOURCE = CMD_SOURCE_DEADMAN

#: STM32 が「ARM を入れ直して」と言ってきた `LOG` の書き出し（`_on_stm_log`）
STM_LOG_ARM_IGNORED = "ARM ignored"
#: 再 ARM ラッチ（`IoNode._rearm_reason`）の理由。立てた後に `cmd.arm` が一度 False になるまで ARM を通さない
REARM_STM_RESTART = "stm_restart"
REARM_LINK_LOST = "stm_link_lost"
REARM_STEER_STUCK = "steer_stuck"
REARM_GUI_ESTOP = "gui_estop"
#: ラッチを立てたとき、走っていたなら最大制動で止めてから DISARM に落とす理由（`_command_packet`）。
#: **Pi が自分で決めて止めるもの**だけ。STM32 はまだ ARM のまま指令に従っているので、いきなり DISARM だけを
#: 送ると、止めるのを STM32 の DISARM 時の制動（v0.19〜）に任せることになる——上位が決めた停止を下位だけに
#: 守らせる構造にしない（docstring の 2. と同じ方針）。
#: それ以外（E-Stop・駆動電源ラッチ・STM32 の再起動・"ARM ignored"）は **STM32 が先に止まっている**
#: （ARM を受け付けない状態）ので、ARM 付きの制動を送っても効かない。そのまま DISARM を送る
_REARM_BRAKE_FIRST = frozenset({REARM_STEER_STUCK, REARM_GUI_ESTOP})
#: ラッチの原因が収まった後に `arm_inhibit_reason` へ出す文（GUI にそのまま出る）
_REARM_MESSAGES = {
    "E-Stop": "E-Stop は解除されました。ARM を一度外してから入れ直してください",
    "駆動電源ラッチ": "駆動電源ラッチは解除されました。ARM を一度外してから入れ直してください",
    REARM_STM_RESTART: "STM32 が再起動しました。ARM を一度外してから入れ直してください",
    REARM_LINK_LOST: "STM32 が通信途絶から復帰しました。ARM を一度外してから入れ直してください",
    REARM_STEER_STUCK: ("舵が指令に追従しないまま直らなかったので止めました。ステアの機構と MD を点検してから"
                        "ARM を一度外して入れ直してください"),
    REARM_GUI_ESTOP: "GUI の E-Stop で止めました。ARM を一度外してから入れ直してください",
}
#: GUI の設定（`ui/event` の `kind`）→ STM32 の `ConfigSet` の param_id（`_on_ui_event`）
_UI_CONFIG_PARAMS: dict[str, int] = {
    "tc_enable": packets.Param.TC_ENABLE,
    "tv_enable": packets.Param.TV_ENABLE,
    "wheel_lift_guard_enable": packets.Param.WHEEL_LIFT_GUARD_ENABLE,
    "abs_enable": packets.Param.ABS_ENABLE,
    "brake_hold_enable": packets.Param.BRAKE_HOLD_ENABLE,
    "auto_stop_margin_cm": packets.Param.AUTO_STOP_MARGIN_CM,
}
#: 上のうち値が連続値（`UiEvent.float_value`）のもの。ほかは ON/OFF（`UiEvent.value`）
_UI_FLOAT_KINDS = frozenset({"auto_stop_margin_cm"})
#: GUI の E-Stop を io_node に伝える `ui/event` の `kind`（telemetry_node の `_ctl_estop` が出す）
UI_EVENT_ESTOP = "estop"

#: 自発の VERSION（STM32 の起動バースト。100ms 間隔×3回）を再起動の合図として数える窓。
#: `VERSION_REQ` の応答は数えない（`_version_req_expect`）。バースト3回で1回だけ処理する
BOOT_BURST_WINDOW_NS = 1_000_000_000
#: `VERSION_REQ` を出してから、その応答として受け取る VERSION を待つ最長時間
VERSION_REPLY_WINDOW_NS = 1_500_000_000

#: `handshake()` で `LIMITS` を取り損ねた場合（STM32 の起動burstを取り逃した、
#: 応答が1回ノイズで落ちた等）に `LIMITS_REQ` を再送する間隔。
#: `state.limits` が一度埋まれば以降は送らない（実行時に変化しない値のため）
LIMITS_RETRY_S = 1.0

#: `CMD_TIMEOUT_NS`: `cmd` がこれだけ途絶したら DISARM に落とす。
#: **値は `config/vehicle.toml` の `[safety]` が正**（`docs/system_overview.md` §8.2）。
#: telemetry_node も同じ判定を独立に持つ（片方が死んでも成立させるための冗長）が、
#: **数字そのものは1箇所**にしてある。
#: （import の時点では読まない。`IoNode.cmd_timeout_ns` が正で、このモジュール属性は表示・テスト用の
#: 既定値。`__getattr__` が初めて引かれたときに1回だけ読む。A-5）

#: Pi 側のクランプ既定値。**STM32 から `LIMITS`（★v0.11・車両の物理的な上限）を
#: まだ受信していない間だけ使うフォールバック。** 受信済みならそちらを無条件に使う
#: ので、実車の挙動を変えたいときはここではなく STM32 側の固定定数を直すこと
#: （`IoNode._send_command` 参照。GUI 側の `effectiveRange()` と方針統一）
DEFAULT_MAX_SPEED = 1.0        # m/s
DEFAULT_MAX_STEER = 0.35       # rad（約 20°）
#: `--max-steer` に掛ける上限は `vehicle.toml` の最大路面舵角（`main` が読んだ `Vehicle.max_steer`）。
#: `LIMITS` を受け取る前のフォールバックが、車の切れる角度より大きい値で丸めないように


_default_vehicle: Vehicle | None = None


def _vehicle() -> Vehicle:
    """`IoNode` に `vehicle` を渡さなかったとき（テスト）と、下のモジュール属性が使う `vehicle.toml`。
    1プロセスで1回だけ読む。"""
    global _default_vehicle
    if _default_vehicle is None:
        _default_vehicle = Vehicle.load()
    return _default_vehicle


def __getattr__(name: str):
    """`CMD_TIMEOUT_NS`・`VEHICLE_MAX_STEER` を初めて引いたときに `vehicle.toml` から作る（PEP 562）。
    import の時点で読まない（読むのは `main` の1回。A-5）が、`from io_node import CMD_TIMEOUT_NS` は今までどおり使える。"""
    if name == "CMD_TIMEOUT_NS":
        return int(_vehicle().cmd_deadman_ms * 1_000_000)
    if name == "VEHICLE_MAX_STEER":
        return _vehicle().max_steer
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

#: 総走行距離（`odom_center` の起点）を永続化する場所。**`.gitignore` 済み**
#: （機体ごとの実測値なのでコミットしない、`config/auto.json` 等と同じ理由）
REPO_ROOT = Path(__file__).resolve().parents[2]
ODOM_CONF = REPO_ROOT / "config" / "odometer.json"
#: 保存の間引き条件（両方満たしたときだけ書く）。**単調増加の値なので
#: 停止中は書かない**（SDカードの消耗を避ける）
ODOM_SAVE_INTERVAL_S = 30.0
ODOM_SAVE_MIN_DELTA_M = 1.0

#: 記録先パーティションの空き容量チェック間隔。`surge-logclean.timer`（毎時、
#: `install_services.sh`）とは別に、**今まさに書いているプロセス自身**が
#: 早期に気づけるようにする（`raspi/rec/logclean.py`）。1Hz のリンク統計ほど
#: 頻繁である必要はない（`shutil.disk_usage` は軽いが、削除まで進むと
#: ディレクトリ走査が絡むため）ので、`ODOM_SAVE_INTERVAL_S` と同じ間引きにする
DISK_CHECK_INTERVAL_S = 30.0
#: `--log` を指定していない・記録中でない間に見るディレクトリ
#: （記録中は実際に書いている `self._log.path.parent` を優先して見る）
DEFAULT_LOG_DIR = REPO_ROOT / "logs"


def _load_odometer_base() -> float:
    """`ODOM_CONF` から総走行距離を読む。無い・壊れている・負値なら 0.0（初回起動と同じ扱い）"""
    try:
        v = float(json.loads(ODOM_CONF.read_text()).get("total_m", 0.0))
        return v if math.isfinite(v) and v >= 0 else 0.0
    except FileNotFoundError:
        return 0.0
    except Exception as e:
        print(f"[io] 総走行距離（{ODOM_CONF.name}）を読めない。0 から数える: {e!r}", flush=True)
        return 0.0


def _save_odometer_base(v: float) -> None:
    """total_m を書く。**単調増加であるべき値**なので、書き込み中の電源断で
    壊れないよう原子的に置き換える（`core/atomic.py`）"""
    try:
        atomic_write_text(ODOM_CONF, json.dumps({"total_m": v}))
    except Exception as e:
        print(f"[io] 総走行距離を保存できない（走行は続ける）: {e!r}", flush=True)


class _QuietStream:
    """書けなくても例外を出さない stdout/stderr。

    unit の出力先は `logs/surge-io.out`（ディスク上のファイル）なので、ディスクが埋まると
    `print` が `OSError(ENOSPC)` を投げる。メインループの中の `print`（E-Stop・STM32 の LOG・
    ディスクの警告）でそれが出ると io_node ごと落ち、ハートビートが止まって E-Stop がラッチする。
    表示が出ないことより、走行を続けることを取る。
    """

    def __init__(self, stream) -> None:
        self._stream = stream

    def write(self, text) -> int:
        try:
            return self._stream.write(text)
        except OSError:
            return len(text)

    def flush(self) -> None:
        try:
            self._stream.flush()
        except OSError:
            pass

    # print・traceback・logging が stdout/stderr に使うもの（明示的に委ねる。`__getattr__` の丸投げはしない）
    @property
    def encoding(self) -> str:
        return self._stream.encoding

    @property
    def errors(self):
        return self._stream.errors

    @property
    def buffer(self):
        return self._stream.buffer

    def fileno(self) -> int:
        return self._stream.fileno()

    def isatty(self) -> bool:
        return self._stream.isatty()


@dataclass
class _Schedule:
    """メインループの「次に行う時刻」[ns]（`IoNode.run`）。"""

    cmd: int
    ping: int
    status: int
    linkstats: int
    diag: int
    hb: int
    limits_retry: int
    odom_save: int
    disk_check: int
    cmd_period: int = NS // COMMAND_HZ

    @classmethod
    def starting_at(cls, t: int) -> "_Schedule":
        return cls(cmd=t, ping=t, status=t, linkstats=t + NS // LINKSTATS_HZ, diag=t, hb=t,
                   limits_retry=t, odom_save=t + int(ODOM_SAVE_INTERVAL_S * NS), disk_check=t)


class IoNode:
    """:param log: 生フレームログの Writer。None なら記録しない（起動時点の状態）。
    :param log_meta: `log/ctrl` で動的に記録を開始したときに使うメタデータ
        （`port`/`baud`/`protocol_version` など）。`--log` を付けなかった場合でも
        GUI から開始できるよう、常に渡しておく。

    記録は「回っている限り必ず残る」ことが価値なので、ログ書き込みで例外が出ても
    ループは止めない（記録が壊れても走行は続けられるべき）。
    """

    def __init__(self, link: SerialLink, on_telemetry=None,
                 log: FrameLogWriter | AsyncFrameLog | None = None,
                 log_meta: dict | None = None,
                 heartbeat: Heartbeat | NativeHeartbeat | None = None,
                 indicator: StatusIndicator | None = None,
                 buzzer: Buzzer | None = None,
                 pub=None, sub=None, *,
                 allow_arm: bool = False,
                 max_speed: float = DEFAULT_MAX_SPEED,
                 max_steer: float = DEFAULT_MAX_STEER,
                 control_params: dict[str, float] | None = None,
                 control_params_error: str = "",
                 heartbeat_error: str = "",
                 vehicle: Vehicle | None = None) -> None:
        self.link = link
        #: 車両の定数（`vehicle.toml`）。`main` が1回だけ読んで渡す。省略時（テスト）はモジュールの既定（A-5）
        vehicle = vehicle if vehicle is not None else _vehicle()
        #: `cmd` がこれだけ途絶したら止める（`CMD_TIMEOUT_NS` と同じ値の出どころ）
        self.cmd_timeout_ns = int(vehicle.cmd_deadman_ms * 1_000_000)
        #: E-Stop のハートビート（GPIO6）を出したかったのに開けなかった理由（空 = 開けた／`--no-heartbeat` で
        #: 承知の上で出していない）。`heartbeat is None` だけでは「意図して無効」と「壊れて開けない」を
        #: 見分けられないので別に持つ。空でなければ `--allow-arm` でも ARM を封印する（`_arm_block_reason`、B-2）
        self.heartbeat_error = heartbeat_error
        #: 足回りの制御の調整パラメータ（`vehicle.toml` の `[control]`）を STM32 に入れて保つ
        self.control_sync = ControlParamSync(control_params or {}, link.send)
        self.failsafe_brake_max_ns = round(disarm_brake_timeout_s(
            (control_params or {}).get("brake_decel_m_s2", FAILSAFE_BRAKE_DECEL_FALLBACK_M_S2)) * NS)
        #: STM32 の `LOG` の直近の警告・エラー（新しい順。`diag/link` に載せる）
        self.stm_log: list[str] = []
        #: `[control]` が読めなかった理由（空 = 読めた）。`LinkDiag` に出す
        self.control_params_error = control_params_error
        #: 舵が指令に追従しないことの見張り（`_check_steer`）
        self.steer_guard = SteerGuard()
        self.bridge = BusBridge(pub, base_m=_load_odometer_base())
        #: 直近に保存した総走行距離。周期保存の間引き判定（1m以上動いたか）に使う
        self._last_saved_odom = self.bridge.state_builder.odom_center
        self.tracker = LinkTracker(
            on_telemetry=self._on_telemetry_chain(on_telemetry),
            on_frame=self._on_frame,
            on_latch=self._on_latch,
            on_time_reset=self._on_time_reset)
        # 受信状態と時刻同期の実体は tracker が持つ。ここは同じ物への別名。
        self.state = self.tracker.state
        self.sync = self.tracker.sync
        # LiDAR セクタの時刻を STM32 の `t_start_us` から換算する（`BusBridge._sector_start_ns`）
        self.bridge.to_pi_ns = self.sync.to_pi_ns
        self.heartbeat = heartbeat
        self.indicator = indicator
        #: GUI 接続音などのメロディ再生に使う。`indicator` の内部（`StatusIndicator.buzzer`）
        #: と同じ物理ブザーを指す（`--no-leds` なら両方 None）
        self.buzzer = buzzer
        self.pub = pub
        self.sub = sub
        self.allow_arm = allow_arm
        self.max_speed = max_speed
        self.max_steer = max_steer
        #: 直前に処理した `ui/event` の `seq` と `t_pub`。同じ組なら二重処理しない
        self._ui_event_seq = 0
        self._ui_event_t_pub = 0

        #: 直近に受け取った走行指令と、その受信時刻。**古くなったら使わない**
        self.cmd: DriveCmd | None = None
        self._cmd_ns = 0
        self.cmd_stale = True
        #: `_recv_cmd` が新しい `cmd` を受けたか（run が中身の変化を見て即座に送る）
        self._cmd_arrived = False
        #: 最後に送った COMMAND の中身（エンコード済み）。変化の判定に使う
        self._last_command_bytes: bytes | None = None
        #: `cmd` 途絶で DISARM に落とした回数。1回でも起きたら GUI 側を疑う
        self.cmd_timeouts = 0
        #: 最後に送った「ARM している通常の COMMAND」。異常系で制動に切り替えるとき、モードと
        #: 舵角を引き継ぐ。ARM していなかった／制動を終えて DISARM に落とした後は None
        self._last_armed_pkt: packets.Command | None = None
        #: 異常系の制動を始めた時刻と、停止が続いている起点（どちらも制動していなければ None）
        self._failsafe_since_ns: int | None = None
        self._failsafe_still_ns: int | None = None
        #: 異常系で制動に入った回数（統計・テスト用）
        self.failsafe_brakes = 0
        #: `[control]` が STM32 に入ったことを一度確かめたか。同定の試験が一時的な上書きを
        #: 入れ替える間は `control_sync.status` が `pending` に戻るので、状態そのものではなく
        #: 「STM32 の起動以来、一度そろったか」を覚える（STM32 の再起動で落とす）
        self._control_synced = False
        #: `control_sync.drift_count` の既知の値。増えたら STM32 の値が勝手に変わっている
        self._control_drift_seen = 0
        #: 「止まった後は ARM を入れ直させる」ラッチの理由（空 = 掛かっていない）。E-Stop・駆動電源
        #: ラッチ・STM32 の再起動で立ち、**それが収まった後に `cmd.arm` が一度 False になるまで**
        #: ARM を通さない（`_update_rearm_latch`）。STM32 は E-Stop を解除した次の周期から指令を
        #: そのまま実行するので、ARM 付きの指令が流れ続けていると、車のそばでボタン2を押した
        #: 瞬間に走り出す
        self._rearm_reason = ""
        #: 直近に受けた GUI の設定（`ui/event`。`ConfigSet` の param_id → 値）。STM32 は Flash に
        #: 持たず再起動で既定へ戻るので、再起動を検出したら送り直す（`_on_time_reset`）
        self._ui_settings: dict[int, float] = {}
        if vehicle.lidar_intensity:
            # LD06 の強度も送らせる（`[sensors.lidar] intensity`）。STM32 は Flash に持たないので、GUI の設定と
            # 同じく再起動のたびに送り直す（`_resend_ui_settings`）
            self._ui_settings[packets.Param.LIDAR_FORMAT] = 1.0
        #: 自発の VERSION（STM32 の起動バースト）と `VERSION_REQ` の応答を見分ける。最後に
        #: `VERSION_REQ` を送った時刻と、直近に再起動として処理した時刻
        self._version_req_ns = 0
        self._boot_seen_ns = -BOOT_BURST_WINDOW_NS

        self._log = log
        self._log_meta = log_meta
        self._log_errors = 0
        #: 直近のディスク空き容量チェックの結果 [%]。診断・終了時の要約に使う
        self._disk_free_pct: float | None = None
        #: ディスク空き容量チェック（`logclean.check_disk`）を実行中のスレッド。
        #: **同期削除が最大数百msかかりうる**（issue #5）ため、メインループから
        #: 切り離して別スレッドで回す。None なら実行中のものは無い
        self._disk_check_thread: threading.Thread | None = None
        #: ワーカースレッドが書き込む結果置き場。`_poll_disk_check`（メインスレッド）
        #: が引き取ってから `_log_event`/print する。**`self._log` への書き込みは
        #: 単一スレッド専用**（`FrameLogWriter` docstring）なので、結果の処理自体は
        #: 必ずメインスレッドで行う
        self._disk_check_result = None
        #: 総走行距離の非同期保存（mkstemp+replace）を実行中のスレッド
        self._odom_save_thread: threading.Thread | None = None
        #: 直近の `_log_linkstats` 期間内での、メインループ1周の最大所要時間 [ns]。
        #: kick 途絶（`KICK_TIMEOUT_S`=100ms）にどれだけ近づいたかを見るための指標
        #: （issue #5）。`_log_linkstats` の呼び出しごとにリセットする
        self._loop_max_ns = 0
        #: 診断（`LinkDiag.loop_max_ms`）用の同じ指標。**上とは別に持つ**（あちらは `.sfl` の
        #: 記録が読むたびに消す）。1秒の窓で最大を取り、直前の窓と今の窓の大きい方を出す
        #: ——10Hz の `diag/link` を GUI がさらに間引いても、跳ねた1周を取りこぼさない
        self._diag_loop_max_ns = 0
        self._diag_loop_prev_ns = 0
        self._diag_loop_window_end_ns = 0
        self._ping_seq = 0
        self._running = False
        self._t_start = 0
        #: UART とバスをまとめて待つ poller（`run` が作る。`_make_poller`）と、そこに載せた UART の fd
        self._poller = None
        self._uart_fd = -1
        self._pollerr = 0
        #: 直前の `_poll_link` で読めると分かったバスのソケット（None = 分からない。`_recv_cmd` が自分で覗く）
        self._bus_ready: set | None = None
        link.on_tx = self._on_tx

    def _on_telemetry_chain(self, extra):
        """バスへの配信を必ず通しつつ、呼び出し側のコールバックも呼ぶ。"""
        def _cb(t, t_pi_ns):
            self._check_steer(t, t_pi_ns)
            self.bridge.on_telemetry(t, t_pi_ns)
            if extra is not None:
                extra(t, t_pi_ns)
        return _cb

    def _check_steer(self, t: packets.Telemetry, t_pi_ns: int) -> None:
        """舵が指令に追従しない（`raspi/core/steer_guard.py`）なら、ARM のままその場で止めて待つ。

        STM32 は舵の位置制御が追従しなくても何も言わない（会場の試走 `surge_20261031_062217` で、舵が
        動かないまま 1.4 秒まっすぐ走って壁に当たった）。見つけたら最大制動で止め、舵の指令を見つけた時の
        値で据え置く（`_command_packet`）。舵がそれに追従したら通常の指令へ戻す（走行は続く。本番で
        DISARM すると人が ARM を入れ直すまで走れない）。直らなければ DISARM して、人が ARM を入れ直す
        まで通さない（`_update_rearm_latch`）。
        """
        armed = bool(t.flags & packets.FLG_ARMED)
        if not armed:
            self.steer_guard.reset()
            self.bridge.steer_hold = False
            return
        meta = packets.Telemetry.META
        g = self.steer_guard
        ev = g.update(
            t_pi_ns, armed, t.steer_cmd_echo * meta["steer_cmd_echo"][0],
            t.steer_actual * meta["steer_actual"][0],
            t.motor_current[2] * meta["motor_current"][0],
            t.speed * meta["speed"][0])
        if ev == PAUSE:
            self._log_event("steer_pause", {"reason": g.message, "trips": g.trips})
            self._push_stm_log("W", f"Pi: {g.message}。止めて待つ")
            print(f"\n!! {g.message}。止めて舵が戻るのを待つ", file=sys.stderr, flush=True)
        elif ev == RESUME:
            self._log_event("steer_resume", {"trips": g.trips})
            self._push_stm_log("W", "Pi: 舵が指令に追従したので走行を再開")
            print("\n!! 舵が指令に追従したので走行を再開", file=sys.stderr, flush=True)
        elif ev == GIVE_UP:
            self._rearm_reason = REARM_STEER_STUCK
            self._log_event("steer_stuck", {"reason": g.reason})
            self._push_stm_log("E", f"Pi: {g.reason}")
            print(f"\n!! {g.reason}。ARM を外した", file=sys.stderr, flush=True)
        self.bridge.steer_hold = g.paused

    def _push_stm_log(self, level: str, text: str) -> None:
        """`diag/link` の `stm_log`（新しい順・4 件）に Pi の判断を載せる。"""
        self.stm_log.insert(0, f"{time.strftime('%H:%M:%S')} {level} {text}")
        del self.stm_log[4:]

    # ── LED 表示 ──

    def _indication(self) -> Indication:
        """`LinkState` から LED に出す状態を作る。

        `armed` と低電圧は毎フレーム変わるのでラッチ扱いにせず、ここで読む。
        """
        t = self.state.telemetry
        flags = t.flags if t else 0
        undervolt = (packets.FLG_FAULT_DRIVE_UNDERVOLTAGE
                     | packets.FLG_FAULT_SIGNAL_UNDERVOLTAGE)
        return Indication(
            health=self.state.health,
            armed=bool(flags & packets.FLG_ARMED),
            estop=self.state.estop_active,
            power_locked=self.state.drive_power_locked,
            warning=bool(flags & undervolt),
        )

    # ── ラッチ系フラグ ──

    def _on_latch(self, name: str, value: bool, t_ns: int) -> None:
        """E-Stop / 駆動電源ラッチの変化。**必ず記録して人間に見せる。**

        どちらも人間が物理操作しないと戻らないので、気づかないまま
        「なぜ動かないのか」を探す時間が一番もったいない。
        """
        self._log_event("latch", {"flag": name, "value": value})
        if name == "estop_active" and value:
            print("\n!! E-STOP 発動 — 車両のボタン2を押すまで解除されません。"
                  "この間 COMMAND は一切効きません", file=sys.stderr)
        elif name == "estop_active":
            print("\n#  E-STOP 解除を確認", file=sys.stderr)
        elif name == "drive_power_locked" and value:
            print("\n!! 駆動電源ラッチ — 電源を入れ直すまで復帰しません", file=sys.stderr)

    def _on_stm_log(self, msg: packets.Log) -> None:
        """STM32 の `LOG`。**STM32 が自分の判断で止めた理由はここにしか載らない**ので必ず見せる。

        例: `MD rear-left stopped: overcurrent`（走行中に MD が使えなくなり、STM32 が両後輪を制動して
        ラッチした。ARM を外すまで戻らない）。「固定されて動かない」の原因が Pi から分かるよう、
        警告・エラーは `diag/link` の `stm_log` にも残す。
        """
        text = msg.message.decode("ascii", errors="replace").strip()
        level = "DIWE"[msg.severity] if 0 <= msg.severity <= 3 else "?"
        self._log_event("stm32_log", {"severity": msg.severity, "message": text})
        print(f"\n# STM32 LOG [{level}] {text}", file=sys.stderr, flush=True)
        if msg.severity >= packets.LogSeverity.WARN:
            self.stm_log.insert(0, f"{time.strftime('%H:%M:%S')} {level} {text}")
            del self.stm_log[4:]
        if text.startswith(STM_LOG_ARM_IGNORED):
            # STM32 は起動直後・E-Stop 解除後・COMMAND 途絶からの復帰後、ARM ビットが一度 0 になるまで
            # ARM を受け付けない。こちらも ARM を入れ直させないと、GUI は ARM のつもりなのに車だけ
            # 動かない状態が続く。人が押し直せば 0 → 1 が STM32 にも届いて揃う
            self._rearm_reason = REARM_LINK_LOST

    def _on_frame(self, rx_ns: int, pkt_type: int, seq: int, msg) -> None:
        if isinstance(msg, packets.ConfigAck):
            self.control_sync.on_ack(msg)
        elif isinstance(msg, packets.Log):
            self._on_stm_log(msg)
        elif isinstance(msg, packets.Version):
            self._on_version(rx_ns)
        self.bridge.on_frame(rx_ns, pkt_type, seq, msg)

    def _on_version(self, rx_ns: int) -> None:
        """VERSION を受けた。**こちらが `VERSION_REQ` を出していないのに来たら STM32 の起動バースト**
        （稼働1秒未満の再起動は `t_us` の後退では見えない）。再起動として扱う。"""
        if rx_ns - self._version_req_ns < VERSION_REPLY_WINDOW_NS:
            return          # 要求の応答
        if rx_ns - self._boot_seen_ns < BOOT_BURST_WINDOW_NS:
            return          # 同じバーストの2回目以降
        self._boot_seen_ns = rx_ns
        self._on_time_reset(rx_ns)

    def _on_time_reset(self, t_ns: int) -> None:
        """STM32 の再起動を検出（`TimeSync.observe_stm_us` が `t_us` の大きな後退を
        見た）。**時刻同期に依存する状態を合わせてリセットする**（issue #9）。
        しないと `StateBuilder.odom_center` が旧時代の差分から巨大なジャンプを
        作り、`ScanAssembler` は新旧の時刻が同居した周を出す。
        """
        self.bridge.state_builder.reset()
        self.bridge.scans.reset()
        # STM32 は調整パラメータを Flash に持たない。再起動で既定値に戻ったので送り直す
        # （入り直すまで ARM も通さない）
        self.control_sync.reset()
        self._control_synced = False
        # 再起動の前に入っていた ARM をそのまま引き継がせない（人が入れ直す）
        self._rearm_reason = REARM_STM_RESTART
        self._requery_config()
        self._resend_ui_settings()
        # STM32 の SEQ は 0 から振り直される。基準を捨てないと、追いつくまでの差を欠落として数える
        # （シムの link には無いので getattr）
        getattr(self.link, "reset_seq", lambda: None)()
        self._log_event("time_reset", {})
        print("\n!! STM32 の再起動を検出 — 時刻同期をやり直します（オドメトリ・"
              "LiDAR組み立てをリセット）", file=sys.stderr)

    # ── ログ ──

    def _on_tx(self, t_ns: int, pkt_type: int, seq: int, payload: bytes) -> None:
        """送信フック。記録と、エンドツーエンド遅延の測定に使う。

        送信 SEQ はエンコーダ内部にしか無く呼び出し側から見えないので、
        `COMMAND` を送った時刻の記録はここでしかできない。
        """
        if pkt_type == packets.Command.TYPE:
            self.bridge.note_command_tx(seq, t_ns)
        if self._log is None:
            return
        try:
            self._log.write_tx(t_ns, pkt_type, seq, payload)
        except Exception:
            self._log_errors += 1

    def _log_event(self, name: str, data: dict | None = None) -> None:
        if self._log is None:
            return
        try:
            self._log.write_event(time.monotonic_ns(), name, data)
        except Exception:
            self._log_errors += 1

    def _set_log_active(self, active: bool) -> None:
        """`log/ctrl`（GUI の記録ボタン）に従って `.sfl` を開始/停止する。

        **`self._log is not None` が現在の記録状態そのもの。** 呼び出し側
        （`_log_rx`/`_on_tx`/`_log_event` 等）は既にこれを None チェックしているので、
        ここで差し替えるだけで他のコードは変更しなくてよい。書き込み例外と同じ理由で、
        開始に失敗してもループは止めない（走行は記録より優先する）。
        """
        if active == (self._log is not None):
            return
        if active:
            try:
                path = default_log_path()
                # 開く・書く・fsync は専用スレッド（SD が詰まってもループを止めない）
                self._log = AsyncFrameLog(path, meta=self._log_meta)
            except Exception as e:
                print(f"\n!! .sfl 記録を開始できない: {e}", file=sys.stderr)
                return
            print(f"\n# .sfl 記録開始: {path}", file=sys.stderr)
            self._log_event("record_start", {"path": str(path)})
        else:
            # 開くのは専用スレッドなので、同名があって連番が付くと開始時に表示した名前と変わりうる
            # （`open_exclusive`）。実際に書いた名前は止めるときに出す
            self._log_event("record_stop", {"path": str(self._log.path)})
            log, self._log = self._log, None
            try:
                log.close()
            except Exception:
                self._log_errors += 1
            print(f"\n# .sfl 記録停止: {log.path}", file=sys.stderr)

    def _log_linkstats(self, now_ns: int) -> None:
        """1Hz のリンク健全性スナップショット。

        CRC エラーや再同期バイト数は「捨てたフレーム」なので RX レコードには
        残らない。数字として別に残さないと、後から再生しても異常が見えない。
        ハートビートの実測も同じ理由でここに入れる（GPIO はログに現れない）。
        """
        hb = self.heartbeat
        self._log_event("linkstats", {
            "health": self.state.health,
            "rx": self.link.stats.as_dict(),
            "hb": ({"alive": hb.alive, **hb.stats.as_dict()} if hb else None),
            "sync": {
                "n": self.sync.n_samples,
                "offset_ns": self.sync.offset_ns,
                "best_delay_ns": self.sync.best_delay_ns,
                "drift_ppm": self.sync.drift_ppm,
            },
            # メインループ1周の最大所要時間（直近 `_log_linkstats` 期間内）。
            # kick 途絶（`gpio.KICK_TIMEOUT_S`=100ms）にどれだけ近づいたかの指標
            # （issue #5）。ここで読んだ後にリセットする
            "loop_max_ms": round(self._loop_max_ns / 1e6, 3),
        })
        self._loop_max_ns = 0

    def _check_disk_space(self) -> None:
        """記録先パーティションの空き容量チェックを**別スレッドで**起こす。

        `surge-logclean.timer`（毎時、`install_services.sh`）の隙間を埋める
        （最大1時間の遅れがある・合計サイズではなく空き容量そのものを見る、
        の2点。理由は `raspi/rec/logclean.py` のモジュール docstring）。

        **issue #5: 空き容量5%未満での `.sfl`/`.mcap` 同期 unlink は、SD上の
        ext4で巨大ファイルだと数十〜数百msかかりうる。** メインループで直接
        呼ぶとその間 `heartbeat.kick()`/`COMMAND` 送信が止まり、E-Stop
        ハートビートが誤ラッチしうる。削除を伴う実処理は `logclean.check_disk`
        ごとワーカースレッドへ渡し、メインループは`_poll_disk_check`で完了を
        拾うだけにする。**`_log_event`/print はここ（ワーカースレッド）からは
        呼ばない**（`FrameLogWriter` は単一スレッド専用）。
        """
        if self._disk_check_thread is not None:
            return  # 前回がまだ終わっていない（巨大ファイルの削除中等）。次回に回す
        log_dir = self._log.path.parent if self._log is not None else DEFAULT_LOG_DIR
        if not log_dir.exists():
            return
        protect = {self._log.path} if self._log is not None else set()

        def _worker() -> None:
            self._disk_check_result = logclean.check_disk(log_dir, protect=protect)

        self._disk_check_thread = threading.Thread(
            target=_worker, name="io-disk-check", daemon=True)
        self._disk_check_thread.start()

    def _poll_log_open_error(self) -> None:
        """専用スレッドが `.sfl` を開けなかったら、記録中の扱いをやめて理由を出す。"""
        err = getattr(self._log, "open_error", "")
        if err:
            print(f"\n!! .sfl 記録を開始できない: {err}", file=sys.stderr)
            self._log = None

    def _poll_disk_check(self) -> None:
        """`_check_disk_space` が起こしたチェックが終わっていれば、結果をメインスレッドで処理する。

        毎ループ呼ぶが `Thread.is_alive()` は軽い（ロック待ちなし）ので実害は無い。
        """
        t = self._disk_check_thread
        if t is None or t.is_alive():
            return
        t.join()
        status, self._disk_check_result = self._disk_check_result, None
        self._disk_check_thread = None
        self._handle_disk_status(status)

    def _handle_disk_status(self, status: logclean.DiskStatus) -> None:
        """`check_disk` の結果を GUI/人間へ出す（**メインスレッド専用**）。

        GUI へは（新しいバストピックを増やさず）このプロセス自身の stderr と、
        記録中なら `.sfl` の EVENT として残す——**新しい通知経路を作るより、
        既存の「診断は `.sfl` の EVENT に残す」パターンに素直に乗せる**方針
        （`_log_linkstats`/`_on_latch` と同じ）。
        """
        if status.error is not None:
            return      # 空き容量すら取れない環境（テスト等）では何もしない
        self._disk_free_pct = status.free_pct
        if status.deleted:
            names = ", ".join(status.deleted[:5])
            if len(status.deleted) > 5:
                names += f" 他{len(status.deleted) - 5}件"
            print(f"\n!! ディスク空き {status.free_pct:.1f}% のため "
                  f"古いログ{len(status.deleted)}件を自動削除: {names}", file=sys.stderr)
            self._log_event("disk_clean", {
                "free_pct": round(status.free_pct, 1),
                "deleted": status.deleted,
                "freed_bytes": status.freed_bytes,
            })
        elif status.warned:
            print(f"\n!! ディスク空き {status.free_pct:.1f}%"
                  f"（残り{status.free_bytes / 1e9:.2f}GB）— 記録容量が逼迫しています",
                  file=sys.stderr)
            self._log_event("disk_warn", {
                "free_pct": round(status.free_pct, 1),
                "free_bytes": status.free_bytes,
            })

    def _save_odometer_async(self, v: float) -> None:
        """総走行距離の永続化を別スレッドで行う（issue #5）。

        `mkstemp` + `os.replace` は通常軽いが、SD の書き込み待ちで詰まる余地を
        メインループから排除しておく。前回の保存がまだ終わっていなければ
        今回は諦める（30秒後にまた呼ばれる。単調増加の値なので取りこぼしても
        安全側にしか効かない）。
        """
        t = self._odom_save_thread
        if t is not None and t.is_alive():
            return
        self._odom_save_thread = threading.Thread(
            target=_save_odometer_base, args=(v,), name="io-odom-save", daemon=True)
        self._odom_save_thread.start()

    # ── 起動時の VERSION / LIMITS 照合 ──

    def handshake(self, timeout_s: float = 1.0) -> packets.Version | None:
        """`VERSION_REQ`/`LIMITS_REQ` を送り、両方の応答を待つ（★v0.11: `LIMITS` 追加）。

        `LIMITS` は読み取り専用・実行時に変化しない値なので、ここで一度取得できれば
        以降は `state.limits` をそのまま使い回してよい（`_send_command` 参照）。
        STM32 は起動直後に `VERSION`/`LIMITS` をどちらも自動送信するが、Pi の再起動・
        再接続時はその窓を過ぎている可能性があるため、明示的に `_REQ` を送って揃える。
        `LIMITS` が届かなくても（旧ファームウェア等）通信自体は継続する。
        """
        self.link.reset_input()
        self._version_req_ns = time.monotonic_ns()
        self.link.send(packets.VersionReq())
        self.link.send(packets.LimitsReq())
        deadline = time.monotonic() + timeout_s
        version = None
        while time.monotonic() < deadline:
            for rx in self.link.poll():
                if self._log is not None:
                    self._log_rx(rx)
                # 待っている間に届いた TELEMETRY・PONG・CONFIG_ACK・LOG も捨てずに通常の受信と同じ経路へ
                # 通す（ラッチ・時刻同期・E-Stop の表示・`vehicle_state` の配信。B-9）。`VERSION`・`LIMITS` は
                # `tracker.feed` が `state` に入れる
                msg = self.tracker.feed(rx.rx_ns, rx.type, rx.seq, rx.payload)
                if isinstance(msg, packets.Version):
                    version = msg
                    self._log_event("handshake", {
                        "protocol_version": msg.protocol_version,
                        "expected": PROTOCOL_VERSION,
                        "match": msg.protocol_version == PROTOCOL_VERSION,
                        "fw_id": msg.fw_id,
                    })
                elif isinstance(msg, packets.Limits):
                    self._log_event("limits", {
                        "max_speed_m_s": msg.max_speed_m_s,
                        "max_accel_m_s2": msg.max_accel_m_s2,
                        "max_torque_nm": msg.max_torque_nm,
                        "max_steer_rad": msg.max_steer_rad,
                    })
            if version is not None and self.state.limits is not None:
                return version
        if version is None:
            self._log_event("handshake", {"match": False, "reason": "timeout"})
        return version

    def _log_rx(self, rx) -> None:
        try:
            self._log.write_rx(rx.rx_ns, rx.type, rx.seq, rx.payload)
        except Exception:
            self._log_errors += 1

    # ── 送信 ──

    def _send_ping(self) -> None:
        self._ping_seq = (self._ping_seq + 1) & 0xFFFFFFFF
        t1 = self.link.send(packets.Ping(ping_id=self._ping_seq))
        self.tracker.note_ping_sent(self._ping_seq, t1)

    @staticmethod
    def _disarm_command() -> packets.Command:
        """DISARM。mode=DISARM, arm=0, 速度・舵角ゼロ。

        STM32 は ARM が外れると駆動電源を切る（v0.19 からは止まるまで自分で制動してから切る）。
        それでも、**Pi が自分の判断で止める異常系**（`cmd`・`TELEMETRY` の途絶、デッドマン、舵の不追従、
        GUI の E-Stop）では、走っていたかもしれないので先に `_failsafe_packet` の制動を通す——止めるのを
        STM32 の DISARM 時の制動だけに任せない（上位が決めた停止を下位だけに守らせない。モジュールの
        docstring の 2.）。STM32 が自分で先に止まっている理由（E-Stop・駆動電源ラッチ・再起動・
        "ARM ignored"）では ARM 付きの制動は効かないので、これをそのまま送る（`_REARM_BRAKE_FIRST`）。
        """
        return packets.Command(
            mode=packets.Mode.DISARM, flags=0,
            target_speed=0, target_steer=0,
            accel_limit=0, steer_rate_limit=0, brake_torque=0)

    def _arm_block_reason(self) -> str:
        """ARM を通してよくない理由（空なら通してよい）。`diag/link` にも出す。

        `--allow-arm` に加えて、**STM32 と話が合っていること**を条件にする。`protocol_version` が
        違えば舵角・フラグの意味が食い違う（v0.18 で舵角が「モータ角×0.5」から路面舵角に変わった
        ときは、片側だけ入れ替えると最大約 2.4° ずれた）。`[control]` が入っていなければ、ステアの
        リンクの換算・TC・ABS が STM32 の既定値のまま走ることになる。

        E-Stop・駆動電源ラッチ・STM32 の再起動・GUI の E-Stop の後は、人が ARM を入れ直すまで通さない
        （`_update_rearm_latch`）。GPIO6 を開けずにハートビートを出せていなければ通さない（`heartbeat_error`）。

        **副作用がある**（`_update_rearm_latch` がラッチを立て・外す）。1回の判断で1回だけ呼ぶ。
        """
        if not self.allow_arm:
            return "--allow-arm が付いていません"
        rearm = self._update_rearm_latch()
        if rearm:
            return rearm
        if self.heartbeat_error:
            # 出すつもりだったハートビートを出せていない（lgpio が壊れた・権限が変わった等）。STM32 は一度も
            # ハートビートを見ていない間 E-Stop を出さないので、io_node が固まっても車は止まらない。
            # 承知の上の `--no-heartbeat`（`heartbeat_error` は空）とは分けて、こちらは ARM を封印する（B-2）
            return self.heartbeat_error
        ver = self.state.version
        if ver is None:
            return "STM32 の protocol_version を確認できていません"
        if ver.protocol_version != PROTOCOL_VERSION:
            return (f"protocol_version が違います（STM32 0x{ver.protocol_version:04X} / "
                    f"Pi 0x{PROTOCOL_VERSION:04X}）。両方を同じ版に入れ替えてください")
        if self.state.limits is None:
            return "STM32 の LIMITS（速度・舵角の上限）を受信できていません"
        # E-Stop の層（GPIO6 のハートビート）が STM32 に見えていなければ、止める手段が一つ欠けている。
        # --no-heartbeat で動かすときは、ハートビートを出さないと承知の上なので封印しない
        if self.heartbeat is not None and self.state.no_heartbeat:
            return "STM32 がハートビートを検出していません（E-Stop が効きません。GPIO6 の配線を確認）"
        if self.control_params_error:
            return self.control_params_error
        status = self.control_sync.status
        if status == "unsupported":
            return "STM32 が [control] の項目に対応していません（ファームが古い）"
        if not self._control_synced:
            if status == "mismatch":
                return "[control] の値が STM32 の範囲外で丸められました"
            return "[control] を STM32 へ送っている途中です"
        return ""

    def _update_rearm_latch(self) -> str:
        """E-Stop・駆動電源ラッチ・STM32 の再起動・GUI の E-Stop（`ui/event`）の後と、STM32 が ARM を
        受け付けなかったと言ってきた（`LOG` "ARM ignored"）後は、ARM を入れ直すまで通さない。理由を返す。

        ラッチが立っている間はもちろん、**収まった後も人の `cmd.arm` が一度 False になるまで**続ける。
        収まる前に外した ARM は数えない（E-Stop 中に外して入れ直してあると、解除した瞬間に走る）。
        `cmd` が届いていない間（途絶）も外したことにはしない——誰も「外す」と言っていない。
        **telemetry_node が自分の判断で流す `arm=False`（デッドマン・E-Stop 保持・終了時など
        `SYSTEM_CMD_SOURCES`）も数えない**。デッドマンは stale にならずに届き続けるので、数えると
        「GUI が切れていただけ」でラッチが外れ、ARM を保持した GUI が戻った瞬間に走る（B-1）。
        `cmd` 途絶のデッドマンそのものはここでラッチしない（指令が戻れば元どおり通る）。
        """
        if self.state.estop_active:
            self._rearm_reason = "E-Stop"
            return "E-Stop が発動中です（車両のボタン2で解除）"
        if self.state.drive_power_locked:
            self._rearm_reason = "駆動電源ラッチ"
            return "駆動電源がラッチ中です（電源を入れ直してください）"
        if not self._rearm_reason:
            return ""
        if (self.cmd is not None and not self.cmd_stale and not self.cmd.arm
                and self.cmd.source not in SYSTEM_CMD_SOURCES):
            self._rearm_reason = ""
            return ""
        return _REARM_MESSAGES[self._rearm_reason]

    def _send_command_disarm(self) -> None:
        self.link.send(self._disarm_command())

    def _requery_config(self) -> None:
        """`ControlParamSync` が管理しない設定（機能の ON/OFF・自動停止のマージン）を STM32 に聞き直す。

        どれも STM32 は Flash に持たず、再起動で既定値へ戻る。聞き直すまでは「分からない」
        （None）に戻しておく——前の値を出し続けると、GUI は 30cm と表示しているのに実際は
        既定の 15cm で動く、という食い違いになる。
        """
        st = self.state
        st.tc_enabled = st.tv_enabled = st.wheel_lift_guard_enabled = None
        st.abs_enabled = st.brake_hold_enabled = None
        st.auto_stop_margin_cm = None
        for param in (packets.Param.TC_ENABLE, packets.Param.TV_ENABLE,
                      packets.Param.WHEEL_LIFT_GUARD_ENABLE, packets.Param.ABS_ENABLE,
                      packets.Param.BRAKE_HOLD_ENABLE, packets.Param.AUTO_STOP_MARGIN_CM):
            self.link.send(packets.ConfigGet(param_id=param))

    def _resend_ui_settings(self) -> None:
        """再起動で既定へ戻った GUI の設定（自動停止のマージン・ブレーキホールド等）を入れ直す。
        `_requery_config` の読み戻しの後ろに送るので、`state` は最後に入れ直した値に落ち着く。"""
        for param, value in self._ui_settings.items():
            self.link.send(packets.ConfigSet(param_id=param, value=value))

    def _send_ui_setting(self, param: int, value: float) -> None:
        self._ui_settings[param] = value
        self.link.send(packets.ConfigSet(param_id=param, value=value))

    def _recv_cmd(self, now_ns: int) -> None:
        """バスから走行指令・`.sfl` 記録の意思（`log/ctrl`）・GUI イベントを取り込む。"""
        if self.sub is not None:
            # poller で待っていれば、どのソケットが読めるかは分かっている（`_poll_link`）。読めるものが無い周は
            # 呼ばない。poller が無い構成（シム・テストの偽物）は今までどおりここで覗く
            ready, self._bus_ready = self._bus_ready, None
            if ready is None:
                msgs = self.sub.poll(0)
            elif ready:
                msgs = self.sub.poll(0, ready=ready)
            else:
                msgs = []
            for topic, msg in msgs:
                if topic == TOPIC_CMD:
                    self.cmd = msg
                    self._cmd_ns = now_ns
                    self._cmd_arrived = True
                elif topic == TOPIC_LOG_CTRL:
                    self._set_log_active(msg.active)
                elif topic == TOPIC_UI_EVENT:
                    self._on_ui_event(msg)
                elif topic == TOPIC_SCAN_STEREO:
                    self._forward_stereo(msg, now_ns)
        stale = self.cmd is None or (now_ns - self._cmd_ns) > self.cmd_timeout_ns
        if stale and not self.cmd_stale and self.cmd is not None:
            self.cmd_timeouts += 1
            self._log_event("cmd_timeout", {"source": self.cmd.source})
        self.cmd_stale = stale

    def _forward_stereo(self, scan, now_ns: int) -> None:
        """`scan/stereo` を点列にして STM32 へ送る（自動停止の入力。判定は STM32、`raspi/core/stereo_obs.py`）。
        照合できなかった周期・古い `Scan` は送らない（STM32 は届かなければ LiDAR・超音波だけで判定する）。"""
        obs = scan_to_obs(scan, now_ns)
        if obs is not None:
            self.link.send(obs)

    def _on_ui_event(self, msg) -> None:
        """`ui/event`（GUI 側の単発イベント）。直前に処理したものと同じなら二重処理しない。

        同じかどうかは `seq` と `t_pub` の組で見る。`seq` は `Publisher`（telemetry_node）が
        トピックごとに持つ連番で、**発行元の再起動で 1 から振り直される**ので、「既知の番号より
        大きいか」では見ない: 大小で見ると再起動後のイベントを捨て続け、後退だけを再起動と
        みなしても、再起動の前に1件だけ処理していた場合の最初の1件（`seq` がどちらも 1）を落とす。
        `t_pub` は同じ Pi の単調時刻なので、再起動をまたいでも重ならない
        """
        if msg.seq == self._ui_event_seq and msg.t_pub == self._ui_event_t_pub:
            return
        self._ui_event_seq = msg.seq
        self._ui_event_t_pub = msg.t_pub
        if msg.kind == "gui_connect" and self.buzzer is not None:
            self.buzzer.play(MELODY_GUI_CONNECT)
        elif msg.kind == UI_EVENT_ESTOP:
            self._on_gui_estop()
        elif msg.kind in _UI_CONFIG_PARAMS:
            value = msg.float_value if msg.kind in _UI_FLOAT_KINDS else (1.0 if msg.value else 0.0)
            if self.control_sync.manages(msg.kind):
                # `[control]` の同期が持つ項目: 望む値を差し替えれば `tick` が送って読み戻す。ここで直接も
                # 送ると同じ ConfigSet が2回出る（VC-4）。再起動の後の送り直しも `ControlParamSync` に任せる
                self.control_sync.set_wanted(msg.kind, value)
            else:
                self._send_ui_setting(_UI_CONFIG_PARAMS[msg.kind], value)

    def _on_gui_estop(self) -> None:
        """GUI の E-Stop（telemetry_node の `_ctl_estop` が `ui/event` で伝える）。人が ARM を外して入れ直すまで
        ARM を通さない。telemetry_node の `_estop_hold` と同じ意味だが、あちらはメモリにしか無く
        telemetry_node の再起動で消える。ラッチは io_node に集める（A-2）。走っていれば制動してから
        DISARM（`_REARM_BRAKE_FIRST`）。"""
        self._rearm_reason = REARM_GUI_ESTOP
        self._log_event("gui_estop", {})
        self._push_stm_log("W", "Pi: GUI の E-Stop。ARM の入れ直しまで止める")
        print("\n!! GUI の E-Stop — ARM を一度外して入れ直すまで止める", file=sys.stderr, flush=True)

    def _send_command(self, pkt: packets.Command | None = None,
                       encoded: bytes | None = None) -> None:
        """今この瞬間送るべき `COMMAND` を決めて送る。

        **ARM を通せない条件（`_arm_block_reason`）があれば必ず DISARM。`cmd` が古ければ
        制動してから DISARM（`_failsafe_packet`）。**
        分岐をここ1箇所に集めてある（判断が散ると、どこかで解禁されていたが起きる）。

        速度・舵角・加速度・トルクの上限は、STM32 から受け取った `LIMITS`（★v0.11。
        車両の物理的な上限）を無条件に使う（GUI 側の `effectiveRange()` と方針を合わせた）。
        **`LIMITS` を受け取るまでは ARM を通さない**（`_arm_block_reason`）ので、ここへ来る
        ARM 付きの指令は必ず `LIMITS` を持っている。`self.max_speed`/`self.max_steer`
        （CLI の `--max-speed`/`--max-steer`）は ARM していない間の既定値でしかない。
        RC（MANUAL）・自律走行（AUTO）どちらの `cmd` もこの1箇所を通るため、モードを問わず
        同じ上限が効く。

        `pkt`/`encoded` は変化判定（呼び出し側）で `_command_packet()`/`encode()`
        を既に済ませている場合の使い回し用（issue #21、二重エンコード回避）。
        省略時はここで組み立てる（定期送信はこちら）。
        """
        if pkt is None:
            pkt = self._command_packet()
        if encoded is None:
            encoded = pkt.encode()
        self._last_command_bytes = encoded
        self.link.send(pkt)

    def _command_packet(self) -> packets.Command:
        """`_send_command` の中身（送る COMMAND を決めるだけ）。即時送信の変化の判定にも使う。"""
        # `state.health` は TELEMETRY 受信間隔だけで決まる（`LinkTracker.update_health`）。
        # FAULT（200ms 途絶）は「受信（STM32→Pi）だけが切れている」状態を含み、この場合
        # STM32 は Pi からの COMMAND を受け取れてしまうため UART タイムアウトが効かない
        # （docs/uart_protocol.md §13、issue #11）。Pi がステートも LiDAR も見えていない
        # 以上、盲目に速度指令を送り続けるべきではないので止める。
        # `cmd_stale` と同じ「安全側へ倒す」判断なので、誤検知しても起きるのは早めの停止だけ
        # （危険側には振れない）
        if self._arm_block_reason():
            if self._rearm_reason in _REARM_BRAKE_FIRST and self._last_armed_pkt is not None:
                # 舵が追従しない（`_check_steer`）・GUI の E-Stop。Pi が自分で決めた停止で、STM32 はまだ ARM の
                # まま。走っていたなら最大制動で止めてから DISARM に落とす（止めるのを STM32 の DISARM 時の
                # 制動だけに任せない。`_REARM_BRAKE_FIRST`）。E-Stop など STM32 が先に止まっている理由は
                # ARM 付きの制動が効かないので、下でそのまま DISARM
                return self._failsafe_packet(time.monotonic_ns())
            self._last_armed_pkt = None
            self._failsafe_since_ns = None
            return self._disarm_command()
        if (self.steer_guard.paused and self._last_armed_pkt is not None
                and self.cmd is not None and not self.cmd_stale and self.cmd.arm):
            # 舵が追従しない（`_check_steer`）。ARM のまま最大制動で止め、舵は見つけた時の指令で据え置く
            # （`_last_armed_pkt` を更新しない。実舵角がこれに追従したら `_check_steer` が再開する）。
            # ARM を外した・指令が途絶えたなら下の通常の処理へ
            return self._brake_packet(self._last_armed_pkt)
        # 同じ「安全側へ倒す」でも、走っていたかもしれないので DISARM の前に制動を通す。
        # telemetry_node のデッドマン（GUI の指令の途絶）は `cmd` 自体は届き続けるので、
        # 発行元で見分ける。
        # **この3つはどれもラッチしない（仕様。B-3）**: 原因が収まれば（指令が戻る・`TELEMETRY` が戻る＝
        # health が OK）、ARM のまま届いている `cmd` を ARM の入れ直し無しでそのまま通し、走行を再開する。
        # `TELEMETRY` の途絶（FAULT）は「STM32→Pi の受信だけが切れた」場合を含み、STM32 はその間も
        # こちらの COMMAND（制動→DISARM）を受けて ARM を保ったまま止まっている。人は GUI で ARM を
        # 保持しており（GUI の途絶はデッドマンが別に止める）、本番で一瞬の受信の途切れのたびに人が
        # ARM を入れ直さないと走れないのを避ける。両方向とも切れて STM32 が自分で COMMAND の途絶を
        # 検出した場合は、STM32 が ARM を受け付けなくなり "ARM ignored" を返すので `REARM_LINK_LOST`
        # でラッチする（`_on_stm_log`）。2026-12-08 バンビの判断で自動復帰を維持
        if (self.cmd_stale or self.state.health == "FAULT"
                or self.cmd.source == DEADMAN_SOURCE):
            return self._failsafe_packet(time.monotonic_ns())
        self._failsafe_since_ns = None
        lim = self.state.limits
        max_speed = lim.max_speed_m_s if lim else self.max_speed
        max_steer = lim.max_steer_rad if lim else self.max_steer
        pkt = command_from_cmd(
            self.cmd, allow_arm=True,
            max_speed=max_speed, max_steer=max_steer,
            max_accel=lim.max_accel_m_s2 if lim else None,
            max_torque=lim.max_torque_nm if lim else None)
        armed = bool(pkt.flags & packets.CMD_FLG_ARM) and pkt.mode != packets.Mode.DISARM
        self._last_armed_pkt = pkt if armed else None
        return pkt

    def _failsafe_packet(self, now_ns: int) -> packets.Command:
        """異常系で送る COMMAND。**ARM していたなら最大制動、止まったら（または時間切れで）DISARM。**

        制動中は ARM を立てたまま `brake`・`brake_torque=0`（STM32 の最大）を送る。モードと舵角は
        最後の通常の指令のまま（直進へ戻すと車体が予期しない方向へ動く。STM32 のフェイルセーフと
        同じ方針）。止まったかは `TELEMETRY` の車速で見る。`TELEMETRY` 自体が途絶している
        （`health == "FAULT"`）ときは見えないので、`failsafe_brake_max_ns` いっぱい制動する。
        """
        last = self._last_armed_pkt
        if last is None:
            return self._disarm_command()
        if self._failsafe_since_ns is None:
            self._failsafe_since_ns = now_ns
            self._failsafe_still_ns = None
            self.failsafe_brakes += 1
            self._log_event("failsafe_brake", {
                "cmd_stale": self.cmd_stale, "health": self.state.health,
                "source": self.cmd.source if self.cmd else ""})

        t = self.state.telemetry
        stopped = False
        if (t is not None and self.state.health != "FAULT"
                and abs(t.speed * packets.Telemetry.META["speed"][0]) < SPEED_DEADBAND_MPS):
            if self._failsafe_still_ns is None:
                self._failsafe_still_ns = now_ns
            stopped = now_ns - self._failsafe_still_ns >= FAILSAFE_STOPPED_NS
        else:
            self._failsafe_still_ns = None

        if stopped or now_ns - self._failsafe_since_ns >= self.failsafe_brake_max_ns:
            # 以後は指令が戻るまで DISARM（`_last_armed_pkt` を消すので制動へは戻らない）
            self._log_event("failsafe_disarm", {
                "stopped": stopped,
                "brake_ms": round((now_ns - self._failsafe_since_ns) / 1e6)})
            self._last_armed_pkt = None
            self._failsafe_since_ns = None
            return self._disarm_command()

        return self._brake_packet(last)

    @staticmethod
    def _brake_packet(last: packets.Command) -> packets.Command:
        """ARM のまま最大制動（`brake_torque=0` は STM32 の最大）。モードと舵角は `last` のまま。"""
        return packets.Command(
            mode=last.mode,
            flags=(packets.CMD_FLG_ARM | packets.CMD_FLG_BRAKE
                   | (last.flags & packets.CMD_FLG_LIGHT_MASK)),
            target_speed=0, target_steer=last.target_steer,
            accel_limit=0, steer_rate_limit=last.steer_rate_limit, brake_torque=0)

    # ── メインループ ──

    def _make_poller(self):
        """UART の受信とバス（`/cmd` 等）を**同じ待ち**で待つ poller。

        `link.poll()` だけで待つと UART の1バイトを `read_timeout`（5ms）まで待たないと
        `_recv_cmd` が回らず、「即時」の指令の中継が最大5ms（DISARM・LiDAR 停止中）止まる。UART の fd とバスのソケットを1つの `zmq.Poller`
        に載せれば、どちらが来ても起きる。fd を持たないリンク（シム・テストの偽物）とバスの
        無い構成では None（`link.poll()` が待つ）。"""
        fileno = getattr(self.link, "fileno", None)
        socks = getattr(self.sub, "socks", None)
        if fileno is None or not socks:
            return None
        import zmq
        poller = zmq.Poller()
        self._pollerr = zmq.POLLERR
        self._uart_fd = fileno()
        poller.register(self._uart_fd, zmq.POLLIN)
        for sock in socks.values():
            poller.register(sock, zmq.POLLIN)
        return poller

    def _poll_link(self, now_ns: int, due_ns: int) -> list:
        """UART の受信を読む。poller があれば UART かバスが来るまで（上限は `LINK_WAIT_S` と
        次の定期送信の時刻の早い方）待ってから、来ている分だけ読む。

        **フレームが揃うまではここで待ち続ける。** UART のドライバは1フレーム（TELEMETRY で
        ペイロード 102＋枠 7 = 109バイト）を十数バイトずつに分けて渡すので、1フレームにつき数回起こされる。起こされる
        たびにループ1周（指令の判定・健全性・表示の更新）を回していた頃は、何も変わっていない
        周が全体の6割を占め、それだけで CPU を使っていた（実機 DISARM で毎秒約620周のうち、
        フレームの完成・指令の到着・定期送信は約250周）。途中までしか届いていない間は残りを
        待つだけにする。バスに何か届いたとき・定期送信の時刻が来たときは今までどおりすぐ返す。
        """
        if self._poller is None:
            return self.link.poll()
        deadline_ns = min(due_ns, now_ns + int(LINK_WAIT_S * NS))
        while True:
            wait_ms = max(0.0, (deadline_ns - now_ns) / 1e6)
            events = self._poller.poll(math.ceil(wait_ms))
            # UART が切断・エラー（USB シリアルが抜けた等）だと fd は読めない状態のまま起こし続け、
            # 空読みで CPU を回す。プロセスごと落として systemd の再起動に任せる
            # （ハートビートが止まり STM32 が E-Stop。`os.read` の EIO が `SerialException` で落ちるのと同じ）
            if any(sock == self._uart_fd and (ev & self._pollerr) for sock, ev in events):
                raise OSError("UART の fd がエラー状態です（切断？）")
            frames = self.link.poll(block=False)
            # 読めるバスのソケット。`_recv_cmd` がこれを `Subscriber.poll(ready=...)` に渡し、
            # 同じ周で zmq の poll をもう一度呼ばない（P-6）
            self._bus_ready = {sock for sock, _ in events if sock != self._uart_fd}
            # フレームが揃った・時間切れ・バス（`cmd` など）に届いた、のどれかなら1周回す
            if frames or self._bus_ready or not events:
                return frames
            now_ns = time.monotonic_ns()
            if now_ns >= deadline_ns:
                return frames

    def run(self, duration_s: float | None = None, status_cb=None) -> None:
        """メインループ。1周で 受信 → 再送 → 指令の受け取り → 調整パラメータ → 送信 → 健全性 → 配信 → 保守。"""
        self._running = True
        self._poller = self._make_poller()
        self._t_start = time.monotonic()
        sch = _Schedule.starting_at(time.monotonic_ns())
        #: 「ループ1周」の所要時間を測る基準時刻（issue #5・`_log_linkstats` 参照）
        prev_loop_ns = sch.cmd

        while self._running:
            now = time.monotonic_ns()
            self._note_loop_time(now - prev_loop_ns)
            prev_loop_ns = now

            # 「メインループは生きている」の申告。これが途切れるとハートビートが
            # 自分で波形を止め、STM32 が E-Stop に入る（フリーズ検出）
            if self.heartbeat is not None:
                self.heartbeat.kick()

            self._receive(now, sch)
            self._retry_handshake(now, sch)
            self._recv_cmd(now)
            self._sync_control_params(now)
            self._send_due(now, sch)
            self._update_health(now, sch)
            self._publish_status(now, sch, status_cb)
            self._housekeeping(now, sch)

            if duration_s is not None and time.monotonic() - self._t_start >= duration_s:
                break

    # ── メインループの各段（`run` から順に呼ぶ。`sch` は次に行う時刻の表） ──

    def _note_loop_time(self, loop_dt: int) -> None:
        if loop_dt > self._loop_max_ns:
            self._loop_max_ns = loop_dt
        if loop_dt > self._diag_loop_max_ns:
            self._diag_loop_max_ns = loop_dt

    def _receive(self, now: int, sch: "_Schedule") -> None:
        """UART から受けたフレームを記録・解釈する（次の送信の時刻まで待つ）。"""
        had_limits = self.state.limits is not None
        for rx in self._poll_link(now, min(sch.cmd, sch.ping)):
            if self._log is not None:
                self._log_rx(rx)
            self.tracker.feed(rx.rx_ns, rx.type, rx.seq, rx.payload)
        if self.state.limits is not None and not had_limits:
            lim = self.state.limits
            _log.info(f"STM32 LIMITS 受信（handshake 後の再送で取得）: "
                  f"速度{lim.max_speed_m_s:.2f}m/s 加速度{lim.max_accel_m_s2:.2f}m/s² "
                  f"トルク{lim.max_torque_nm:.3f}N·m 舵角±{math.degrees(lim.max_steer_rad):.1f}°")
            self._log_event("limits", {
                "max_speed_m_s": lim.max_speed_m_s,
                "max_accel_m_s2": lim.max_accel_m_s2,
                "max_torque_nm": lim.max_torque_nm,
                "max_steer_rad": lim.max_steer_rad,
                "via": "retry",
            })

    def _retry_handshake(self, now: int, sch: "_Schedule") -> None:
        # `handshake()` が LIMITS・VERSION を取り損ねていたら定期的に再送する。
        # STM32 起動時の3回burstを取り逃した／応答が1回落ちた場合の保険。
        # 一度受け取れば `state.limits`/`state.version` が埋まるので、以降は送らなくなる。
        # **VERSION が無い間は ARM を通さない**（`_arm_block_reason`）ので、取り直せないと走れない
        if now >= sch.limits_retry and (self.state.limits is None
                                          or self.state.version is None):
            if self.state.limits is None:
                self.link.send(packets.LimitsReq())
            if self.state.version is None:
                self._version_req_ns = now
                self.link.send(packets.VersionReq())
            sch.limits_retry = now + int(LIMITS_RETRY_S * NS)

    def _sync_control_params(self, now: int) -> None:
        # 調整パラメータの送信・読み戻し。同定の試験が指令に載せた一時的な上書き
        # （`DriveCmd.fw_overrides`）は、指令が届いている間だけ入れる（途絶えたら元へ戻す）
        self.control_sync.set_overrides(
            self.cmd.fw_overrides if (self.cmd is not None and not self.cmd_stale) else {})
        prev_ctrl = self.control_sync.status
        self.control_sync.tick(now)
        if self.control_sync.drift_count != self._control_drift_seen:
            # 読み戻しが食い違った＝STM32 の値が勝手に変わった（気づけなかった再起動など）。
            # 入り直すまで ARM を通さない
            self._control_drift_seen = self.control_sync.drift_count
            self._control_synced = False
        if self.control_sync.status in ("ok", "none"):
            self._control_synced = True
        if self.control_sync.status != prev_ctrl:
            self._log_event("control_params", {"status": self.control_sync.status,
                                               "problems": self.control_sync.problems})

    def _send_due(self, now: int, sch: "_Schedule") -> None:
        """COMMAND（変わったら即座に・変わらなければ周期で）と PING。"""
        elapsed = (now - int(self._t_start * NS)) / NS
        # **指令の中身が変わったらその場で送る**。100Hz の定期送信を待つと
        # 平均5ms・最大10ms遅れていた。telemetry_node は同じ中身を50Hzで繰り返すので、
        # エンコードした中身が前回と同じなら送らない（定期送信に任せる）。送る中身は
        # 定期送信と同じ `_command_packet()`（DISARM の判断・上限のクランプを含む）
        changed = False
        pkt = encoded = None
        if self._cmd_arrived:
            self._cmd_arrived = False
            pkt = self._command_packet()
            encoded = pkt.encode()
            changed = encoded != self._last_command_bytes
        if changed or now >= sch.cmd:
            self._send_command(pkt, encoded)
            sch.cmd = now + sch.cmd_period if changed else sch.cmd + sch.cmd_period
            if now - sch.cmd > sch.cmd_period * 5:   # 大きく遅れたら追いつきをやめる
                sch.cmd = now + sch.cmd_period

        if now >= sch.ping:
            self._send_ping()
            hz = PING_WARMUP_HZ if elapsed < WARMUP_S else PING_HZ
            sch.ping = now + NS // hz

    def _update_health(self, now: int, sch: "_Schedule") -> None:
        prev_health = self.state.health
        changed = self.tracker.update_health(now)
        if self.indicator is not None:
            self.indicator.update(self._indication())
        if self._log is not None:
            if changed is not None:
                self._log_event("health", {"from": prev_health, "to": changed})
            if now >= sch.linkstats:
                self._log_linkstats(now)
                sch.linkstats = now + NS // LINKSTATS_HZ

    def _publish_status(self, now: int, sch: "_Schedule", status_cb) -> None:
        """ライブ表示・`diag/link`・`hb/io`。"""
        if status_cb and now >= sch.status:
            status_cb(self)
            sch.status = now + NS // 2      # 2Hz 更新

        if now >= sch.diag:
            if now >= self._diag_loop_window_end_ns:
                self._diag_loop_prev_ns = self._diag_loop_max_ns
                self._diag_loop_max_ns = 0
                self._diag_loop_window_end_ns = now + NS
            # `_arm_block_reason` はラッチを立て・外す副作用を持つので1回だけ呼ぶ（B-9）
            block = self._arm_block_reason()
            self.bridge.publish_diag(
                self.state, self.sync, self.link.stats,
                heartbeat=self.heartbeat,
                arm_inhibited=bool(block),
                arm_inhibit_reason=block,
                stm_log=self.stm_log,
                cmd_source=self.cmd.source if self.cmd else "",
                cmd_stale=self.cmd_stale,
                expected_version=PROTOCOL_VERSION,
                control_sync=self.control_sync,
                control_params_error=self.control_params_error,
                loop_max_ms=max(self._diag_loop_max_ns,
                                self._diag_loop_prev_ns) / 1e6,
                cmd_timeouts=self.cmd_timeouts,
                disk_free_pct=self._disk_free_pct,
                log_errors=self._log_errors,
                # シミュレータの link だけがこれを持つ（`sim/link.py`）。
                # GUI に SIM バッジを出す唯一の根拠。**実機の link には何も足さない**
                sim=getattr(self.link, "is_sim", False))
            sch.diag = now + NS // DIAG_HZ

        if self.pub is not None and now >= sch.hb:
            self.pub.send(TOPIC_HB_PREFIX + "io",
                          HbMsg(node="io", pid=os.getpid(),
                                detail=self.state.health))
            sch.hb = now + NS // HB_HZ

    def _housekeeping(self, now: int, sch: "_Schedule") -> None:
        """ディスクの空き・記録の開き直しの結果・総走行距離の保存（重い処理はワーカースレッド）。"""
        # 前回起こしたディスクチェックが終わっていれば結果を処理する
        # （実処理はワーカースレッド。issue #5）
        self._poll_disk_check()
        self._poll_log_open_error()
        if now >= sch.disk_check:
            sch.disk_check = now + int(DISK_CHECK_INTERVAL_S * NS)
            self._check_disk_space()

        # 総走行距離の永続化。**両方満たしたときだけ書く**——止まっている間は
        # 30秒経っても書かない（SDカードの消耗を避ける、バンビ指定）。
        # 書き込み自体はワーカースレッドに逃がす（issue #5）
        if now >= sch.odom_save:
            sch.odom_save = now + int(ODOM_SAVE_INTERVAL_S * NS)
            current_odom = self.bridge.state_builder.odom_center
            if abs(current_odom - self._last_saved_odom) >= ODOM_SAVE_MIN_DELTA_M:
                self._save_odometer_async(current_odom)
                self._last_saved_odom = current_odom

    def stop(self) -> None:
        self._running = False


# ── ライブ表示 ──

def _status_line(node: IoNode) -> None:
    write_status(format_status(node.state, node.sync, node.link.stats))


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/serial0")
    ap.add_argument("--baud", type=int, default=UART_BAUD)
    ap.add_argument("--duration", type=float, default=None, help="秒で自動終了")
    ap.add_argument("--quiet", action="store_true", help="ライブ表示なし")
    ap.add_argument("--log", nargs="?", const="logs", default=None, metavar="PATH",
                    help="起動直後から生フレームログを記録。値なしで logs/ に自動命名、"
                         "*.sfl でファイル指定、それ以外はディレクトリ扱い。"
                         "付けなくても log/ctrl（GUI の記録ボタン）でいつでも開始できる")
    ap.add_argument("--no-heartbeat", action="store_true",
                    help="GPIO6 の E-Stop ハートビートを出さない（診断用）")
    ap.add_argument("--require-gpio", action="store_true",
                    help="GPIO を開けなければ起動しない")
    ap.add_argument("--no-leds", action="store_true", help="LED/ブザーを使わない")
    ap.add_argument("--no-bus", action="store_true",
                    help="ZeroMQ に配信しない（pyzmq 無しでも動かせる診断モード）")
    ap.add_argument("--allow-arm", action="store_true",
                    help="★ バスの cmd を実際に STM32 へ通す。"
                         "付けない限り COMMAND は DISARM 固定")
    ap.add_argument("--max-speed", type=float, default=DEFAULT_MAX_SPEED,
                    help=f"Pi 側の速度クランプ [m/s]（既定 {DEFAULT_MAX_SPEED}）。"
                         "STM32 から LIMITS を受信すればそちらが使われる。LIMITS を受信するまでは"
                         "ARM 自体を通さないので、これが走行の上限になることは無い（表示用の既定）")
    ap.add_argument("--max-steer", type=float, default=DEFAULT_MAX_STEER,
                    help=f"Pi 側の舵角クランプ [rad]（既定 {DEFAULT_MAX_STEER}）。"
                         "同上（LIMITS 未受信の間は ARM しないので走行の上限にはならない）。"
                         "vehicle.toml の max_steer より大きい値はそこで頭打ち")
    ap.add_argument("--sim", action="store_true",
                    help="UART の相手を Mac 上のシミュレータにする（`sim/` 参照）。"
                         "実機では使わない")
    ap.add_argument("--course", default="normal",
                    help="--sim のときのコース。名前（`normal`）か sim/courses の PNG・JSON のパス（sim.run と同じ）")
    return ap.parse_args(argv)


def _open_link(args: argparse.Namespace):
    """UART（`--sim` ならシミュレータ）を開く。開けなければ None。"""
    try:
        if args.sim:
            # **遅延 import。** Pi にはこのパッケージを配らないので、
            # --sim を付けない限り評価されてはいけない
            from sim.link import create_sim_link
            from sim.run import resolve_course
            link = create_sim_link(resolve_course(args.course))
        else:
            link = SerialLink(args.port, args.baud)
    except Exception as e:
        _log.warning(f"ポートを開けない: {e}")
        return None

    return link


def _open_bus(args: argparse.Namespace):
    """`(pub, sub)`。バス無しで続けるなら `(None, None)`。**二重起動なら例外**（`RuntimeError`）。"""
    pub = sub = None
    if not args.no_bus:
        try:
            from raspi.bus import LATEST, RELIABLE, Publisher, Subscriber
            pub = Publisher("io")
            # UiEvent は「今起きた単発イベント」の列であって「現在の状態」ではない
            # （`msgs/types.py` の UiEvent docstring参照）。LATEST(CONFLATE=1) だと、
            # 例えば tc_enable と tv_enable を短時間に連続 publish したとき片方が
            # 消費前に上書きされて消える。
            # 取りこぼしてはいけないので RELIABLE にする
            sub = Subscriber({TOPIC_CMD: LATEST, TOPIC_LOG_CTRL: LATEST,
                               TOPIC_UI_EVENT: RELIABLE, TOPIC_SCAN_STEREO: LATEST})
            _log.info(f"バス配信 {pub.endpoint} "
                  f"(vehicle_state / scan / diag/link / hb/io)")
        except ImportError as e:
            _log.warning(f"pyzmq/msgspec が無いのでバス無しで動く: {e}")
        except RuntimeError:
            raise                              # 二重起動（`main` が起動を断る）
        except Exception as e:
            _log.warning(f"バスを開けない（バス無しで続行）: {e}")

    return pub, sub


def _open_gpio(args: argparse.Namespace):
    """`(heartbeat, indicator, buzzer, heartbeat_error)`。`--require-gpio` なのに開けなければ None。

    `heartbeat_error` は「出すつもりだったハートビートを開けなかった」理由（空 = 開けた／`--no-heartbeat`）。
    io_node は起動し続けて監視・表示は続けるが、`--allow-arm` でも ARM を封印する（`IoNode.heartbeat_error`、B-2）。
    """
    heartbeat = indicator = None
    heartbeat_error = ""
    if not args.no_heartbeat:
        # まず C 版（GIL に縛られない。`raspi/io/heartbeat_native.py`）。使えなければ Python 版に戻る。
        # Python 版はメインスレッドが GIL を握る間（GC など）トグルが止まり、50ms を超えると
        # 止まっている車でも E-Stop に入る（2026-12-11）。無いよりはよいので戻り先として残す
        try:
            heartbeat = NativeHeartbeat(PIN_HEARTBEAT)
        except OSError as e:
            _log.warning(f"ハートビートの C 版を使えない（Python 版で続ける。GC などで E-Stop に入りうる）: {e}")
            heartbeat = None
        pin = None if heartbeat is not None else open_output(PIN_HEARTBEAT)
        if heartbeat is not None:
            _log.info(f"E-Stop ハートビート GPIO{PIN_HEARTBEAT} {heartbeat.hz}Hz・C のスレッド"
                      f"（kick 途絶 {heartbeat.kick_timeout_s}s で停止）")
            _log.info("注意: 一度出し始めたら、止めた時点で STM32 が E-Stop をラッチする。"
                      "　解除には車両のボタン2を押す必要がある（--no-heartbeat で回避）")
        elif pin is None:
            msg = f"GPIO{PIN_HEARTBEAT} を開けない（E-Stop ハートビートなし）"
            if args.require_gpio:
                _log.warning(msg)
                return None
            heartbeat_error = (f"GPIO{PIN_HEARTBEAT}（E-Stop ハートビート）を開けませんでした。io_node のログを見て"
                               "lgpio・権限を直し、io_node を再起動してください（承知の上で動かすなら --no-heartbeat）")
            _log.warning(f"{msg}。ARM は封印する（監視は続ける）。--require-gpio なら起動を止める")
        else:
            heartbeat = Heartbeat(pin)
            _log.info(f"E-Stop ハートビート GPIO{PIN_HEARTBEAT} "
                  f"{heartbeat.hz}Hz（kick 途絶 {heartbeat.kick_timeout_s}s で停止）")
            _log.info("注意: 一度出し始めたら、止めた時点で STM32 が E-Stop をラッチする。"
                  "　解除には車両のボタン2を押す必要がある（--no-heartbeat で回避）")
    else:
        # STM32 はハートビートを一度も見ていない間は E-Stop を発動しない。
        # ベンチ診断で E-Stop をラッチさせたくないときはこちら
        _log.info("ハートビート無効（ベンチ診断用）。STM32 は未接続扱いのまま")

    buzzer = None
    if not args.no_leds:
        green_pin = open_output(PIN_LED_GREEN)
        red_pin = open_output(PIN_LED_RED)
        tone_dev = open_tone(PIN_BUZZER)
        if tone_dev is not None:
            buzzer = Buzzer(tone_dev)
        if any(p is not None for p in (green_pin, red_pin, buzzer)):
            indicator = StatusIndicator(green_pin, red_pin, buzzer)
        if buzzer is not None:
            # 起動音。STM32 側（C5→E5→G5 の上昇）と被らない下降アルペジオ
            buzzer.play(MELODY_BOOT)
            _log.info(f"起動音 GPIO{PIN_BUZZER}")

    return heartbeat, indicator, buzzer, heartbeat_error


def _print_stats(node: "IoNode", link, heartbeat, duration_s: float | None) -> None:
    """終了時の統計（人が読む報告なので print）。"""
    st = link.stats
    print("\n\n=== 終了時の統計 ===")
    print(f"frames_ok={st.frame_ok} crc_err={st.crc_error} len_err={st.len_error} "
          f"loss={st.packet_loss} reordered={st.reordered} dup={st.duplicate} "
          f"unknown={st.unknown_type} resync={st.resync_bytes}B")
    print(f"time sync: n={node.sync.n_samples} "
          f"offset={node.sync.offset_ns} ns best_delay={node.sync.best_delay_ns} ns "
          f"drift={node.sync.drift_ppm} ppm")
    if node.state.lidar_sectors:
        print(f"lidar sectors seen: {len(node.state.lidar_sectors)}/12")
    b = node.bridge
    print(f"bus: vehicle_state={b.vehicle_states} scan={b.published_scans} "
          f"lidar_sectors_lost={b.scans.sectors_lost} "
          f"cmd_rtt={'—' if b.cmd_rtt_ms is None else f'{b.cmd_rtt_ms:.1f}ms'} "
          f"cmd_timeout={node.cmd_timeouts}回 "
          f"odom_center={b.state_builder.odom_center:.3f}m "
          f"(jump={b.state_builder.odom_jumps})")
    if heartbeat is not None:
        st = heartbeat.stats
        hz = st.edges / 2 / duration_s if duration_s else None
        print(f"heartbeat: edges={st.edges}"
              + (f" ({hz:.1f}Hz)" if hz else "")
              + f" 最大遅れ={st.max_late_ns / 1e6:.2f}ms "
                f"停止={st.stalls}回 skip={st.skipped} {st.late_hist}")
    if node._log is not None:
        lg = node._log
        mb = lg.stats.bytes_written / 1e6
        # `node._log_errors` は io_node 側（`_log_rx`/`_on_tx`/`_log_event`）で
        # 捕まえた例外の数、`lg.stats.write_errors` は `FrameLogWriter._write` が
        # OSError（ENOSPC 等）を捕まえて数えた分。前者はもう後者を含まない
        # （`_write` が例外を投げなくなったため）ので両方出す
        errs = node._log_errors + lg.stats.write_errors + getattr(lg, "dropped", 0)
        print(f"log: {lg.path} rx={lg.stats.rx} tx={lg.stats.tx} "
              f"events={lg.stats.events} {mb:.1f}MB"
              + (f" !! 書き込みエラー {errs} 回"
                 f"（{lg.last_write_error or 'ディスク以外'}）" if errs else ""))
    if node._disk_free_pct is not None:
        print(f"disk: 空き {node._disk_free_pct:.1f}%")


def main(argv: list[str] | None = None) -> int:
    setup_logging("io")
    args = parse_args(argv)
    sys.stdout, sys.stderr = _QuietStream(sys.stdout), _QuietStream(sys.stderr)

    link = _open_link(args)
    if link is None:
        return 2
    try:
        pub, sub = (None, None) if args.no_bus else _open_bus(args)
    except RuntimeError as e:
        # 同じ名前の Publisher が既にいる＝io_node の二重起動（`zbus._lock_endpoint`）。バス無しで
        # 続けると、1本の UART に2つの io_node が COMMAND を書き込むことになる
        _log.warning(str(e))
        link.close()
        return 2

    # **`args.log` 無しでも常に用意しておく。** `log/ctrl`（GUI の記録ボタン）で
    # セッション中に記録を始めるとき、同じメタデータで書けるようにするため
    # `args.port` ではなく `link.port` を書く。--sim のとき記録に "/dev/serial0" と
    # 残ると、後からログを見て実機の記録と区別がつかなくなる
    log_meta = {"node": "io_node", "port": link.port, "baud": link.baud,
                "protocol_version": PROTOCOL_VERSION, "sim": args.sim}
    log = None
    if args.log is not None:
        path = Path(args.log) if args.log.endswith(".sfl") else default_log_path(args.log)
        log = AsyncFrameLog(path, meta=log_meta)
        _log.info(f"記録: {path}")

    gpio = _open_gpio(args)
    if gpio is None:
        link.close()
        return 2
    heartbeat, indicator, buzzer, heartbeat_error = gpio

    # 足回りの制御の調整パラメータ。読めなくても io_node は止めない（STM32 の既定値で
    # 走れる）が、黙って無視もしない——`LinkDiag.control_params_status` が `invalid` になる
    control_params: dict[str, float] = {}
    control_params_error = ""
    try:
        control_params = load_control_params()
    except (OSError, ValueError) as e:
        control_params_error = f"vehicle.toml の [control] を読めません: {e}"
        _log.warning(f"{control_params_error}（STM32 の既定値のまま走ります）")

    # `vehicle.toml` はここで1回だけ読んで渡す（import の時点では読まない。A-5）
    vehicle = _vehicle()
    node = IoNode(link, log=log, log_meta=log_meta, heartbeat=heartbeat,
                  indicator=indicator, buzzer=buzzer, pub=pub, sub=sub, allow_arm=args.allow_arm,
                  max_speed=args.max_speed,
                  max_steer=min(args.max_steer, vehicle.max_steer),
                  control_params=control_params, control_params_error=control_params_error,
                  heartbeat_error=heartbeat_error, vehicle=vehicle)

    def _shutdown(*_):
        node.stop()

    # SIGINT だけでなく SIGTERM も拾う（`systemctl stop`/`--restart-io` は SIGTERM を
    # 送るため。拾わないと即死して finally が走らず、.sfl の close イベント・
    # 直近走行距離・heartbeat_stop・終了時 DISARM が失われる。`planning_node.py`
    # と同じパターン）
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, _shutdown)

    _log.info(f"io_node port={link.port} baud={link.baud} 期待 v{PROTOCOL_VERSION:#06x}")
    ver = node.handshake()
    if ver is None:
        _log.warning("VERSION 応答なし。STM32 が繋がっていない可能性。受信は続行する。")
    else:
        ok = "✓" if ver.protocol_version == PROTOCOL_VERSION else "✗ 不一致! ARM を通しません"
        _log.info(f"STM32 protocol_version=0x{ver.protocol_version:04X} "
              f"fw=0x{ver.fw_id:08X} {ok}")
        # 機能の ON/OFF・自動停止のマージンは GUI の操作を待たずに一度聞いておく（STM32 は Flash に
        # 持たないので、GUI を触る前でも STM32 の実際の状態を出せるように）
        node._requery_config()
        node._resend_ui_settings()          # 起動時に決めた設定（LiDAR の強度付きの形式）

    # ★v0.11: 車両の物理的な上限値。RC/AUTO 問わず _send_command が毎回これで
    # クランプする。受信済みなら無条件にこちらを使う（--max-speed/
    # --max-steer との「小さい方」から変更。詳細は _send_command）
    lim = node.state.limits
    if lim is not None:
        _log.info(f"STM32 上限値(LIMITS): 速度{lim.max_speed_m_s:.2f}m/s "
              f"加速度{lim.max_accel_m_s2:.2f}m/s² トルク{lim.max_torque_nm:.3f}N·m "
              f"舵角±{math.degrees(lim.max_steer_rad):.1f}°")
    else:
        _log.warning("LIMITS 応答なし。受信できるまで ARM は通さない（LIMITS_REQ を再送し続ける）")

    if args.allow_arm:
        eff_speed = lim.max_speed_m_s if lim else args.max_speed
        eff_steer = lim.max_steer_rad if lim else node.max_steer
        source = "LIMITS" if lim else "未受信（受信するまで ARM は通らない）"
        print("#\n#  ★★ --allow-arm 指定。バスの cmd が STM32 に届く＝モータが回りうる。")
        _log.info(f"実効クランプ: 速度 ±{eff_speed:.3f} m/s / 舵角 ±{eff_steer:.3f} rad（出所: {source}）")
        _log.info(f"cmd が {node.cmd_timeout_ns // 1_000_000}ms 途絶したら最大制動 → 停止後に DISARM")
        _log.info("protocol_version の一致と [control] の同期が済むまで ARM は通らない")
        _log.info("車輪を浮かせるか、周囲に人と物が無いことを確認すること")
    else:
        _log.info("COMMAND は常に DISARM（安全）。--allow-arm で解禁。Ctrl-C で停止。")
    if heartbeat is not None:
        node._log_event("heartbeat_start", {"pin": PIN_HEARTBEAT, "hz": heartbeat.hz})
        heartbeat.start()
        # スレッドが自分を SCHED_FIFO にするのを待って結果を出す（立ち上がりは数 ms）
        heartbeat.rt_ready.wait(1.0)
        if heartbeat.rt:
            _log.info(f"ハートビートのスレッドは SCHED_FIFO（優先度 {heartbeat.rt_priority}・"
                      f"{'C' if isinstance(heartbeat, NativeHeartbeat) else 'Python'}）")
        elif heartbeat.rt is False:
            _log.warning(f"ハートビートのスレッドを実時間にできない: {heartbeat.rt_error}。"
                         "CPU が混むと止まっている車が E-Stop に入りうる")
        node._log_event("heartbeat_rt", {"rt": heartbeat.rt, "error": heartbeat.rt_error})
    try:
        node.run(duration_s=args.duration,
                 status_cb=None if args.quiet else _status_line)
    finally:
        # 終了時にも DISARM を一発
        # UART が既に死んでいれば送れないが、**その場合 STM32 側は
        # `uart_timeout` で自力で DISARM に落ちる**ので、ここで止まる必要は無い
        with quiet_close("終了時の DISARM 送信"):
            node._send_command_disarm()
        # 総走行距離の最終保存。**間引き条件（1m以上）を無視して無条件に書く**——
        # 正常終了の取りこぼし（直近30秒未満の差分）をここで拾う
        _save_odometer_base(node.bridge.state_builder.odom_center)
        if heartbeat is not None:
            # 波形を止める＝E-Stop を掛けて終わる。正常終了でもそうする。
            # Pi が監視をやめた以上、車両を止めておくのが正しい
            heartbeat.stop()
            node._log_event("heartbeat_stop", heartbeat.stats.as_dict())
            print("\n!! ハートビート停止 → STM32 は 50ms 後に E-STOP をラッチする。"
                  "\n   次に走らせる前に車両のボタン2を押して解除すること")
        if indicator is not None:
            indicator.close()
        # **`log` ではなく `node._log` を見る。** `log/ctrl` で記録が途中から
        # 始まった／途中で止められた場合、起動時の `log` 変数はもう最新ではない
        if node._log is not None:
            node._log_linkstats(time.monotonic_ns())
            # 専用スレッドが残りを書き切るのを少し待つ（SD が詰まっていても数秒で諦める）
            node._log.close(wait_s=3.0)
        link.close()
        if sub is not None:
            sub.close()
        if pub is not None:
            pub.close()

    _print_stats(node, link, heartbeat, args.duration)
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
