"""`/cmd` に出す指令を1つに決める（`docs/system_overview.md` §4「指令の発行元は `cmd` 1本」・§8・§10.4）。

**バスにも WebSocket にも依存しない。** 入力（GUI の操縦指令と受信時刻・自律の指令 `auto/cmd`・
E-Stop・操縦権の取得と解放・`vehicle_state` の速さと古さ・時刻）を受け取り、出す `DriveCmd` と、
それに伴って呼び元がすべきこと（engage を落とす・GUI へ状態を配り直す）を返す。
`TelemetryServer`（`telemetry_node.py`）はこれを呼んで、結果をバスに出すだけにしてある（レビュー A-1）。

以前はこの判断が `TelemetryServer` の中に、HTTP・カメラ・ファン・地図と同じ可変状態を共有して
入っていた。安全の要（デッドマン・自律の合流・解除の受け渡し・E-Stop の保持・`vehicle_state` の途絶）は
いちばん小さく・純粋で・単体で試せるべき部分なので、ここに閉じる。時刻は全部引数で受け取る
（`time` を読まない）ので、同じ入力列には必ず同じ出力列を返す。

## 決め方（優先順。`decide`）

1. GUI の指令が途絶（`cmd_deadman_ns`。自律走行中だけ `auto_link_grace_ns`）→ **デッドマン**（DISARM）。
   自律走行中の途絶なら engage も落とす（回線が戻った瞬間に人の操作なしで走り出さない）
2. `vehicle_state` が古い（`VS_STALE_NS`）→ ARM を落として中継（状態の見えない車を走らせない）
3. GUI の E-Stop のあと人が ARM を入れ直していない → ARM を落として中継
4. engage 中 → GUI の指令の速度・舵・制動を `auto/cmd` で差し替える（`merge_auto`）
5. 自律を外した直後で車が走っている → 止める指令に替える（`_handover` / `_handover_cmd`）
6. それ以外 → GUI の指令のまま

デッドマン・`vs_stale`・E-Stop の保持で出す指令の発行元は `raspi/msgs/types.py` の `SYSTEM_CMD_SOURCES`
（io_node はこれらの `arm=False` を「人が外した」に数えない。B-1）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import msgspec

from raspi.auto.base import RELEASE_STOP_TAG
from raspi.msgs import DriveCmd
from raspi.msgs.types import (
    CMD_SOURCE_DEADMAN,
    CMD_SOURCE_ESTOP_HOLD,
    CMD_SOURCE_VS_STALE,
)

__all__ = [
    "ArbiterLimits", "CmdArbiter", "Decision", "GuiCmdVerdict",
    "CMD_CLOCK_DRIFT_MS_PER_S", "CMD_LATE_RELEASE_NS", "CMD_SPARSE_GAP_NS", "VS_STALE_NS",
    "HANDOVER_STILL_M_S", "HANDOVER_DECEL_MIN_M_S2", "HANDOVER_DECEL_M_S2", "HANDOVER_BRIDGE_NS",
    "HANDOVER_STEER_INPUT_RAD",
]

NS = 1_000_000_000

#: 解除の受け渡し（`_handover`）で「止まった」とみなす車速 [m/s]。これより速く走っている間に
#: 解除されたら、人がアクセルを入れるまで最大制動で止める
HANDOVER_STILL_M_S = 0.1
#: 受け渡しで planner の舵を借りて止めるときの減速度の下限 [m/s²]（`_handover_cmd`）
HANDOVER_DECEL_MIN_M_S2 = 1.0
#: 解除が planning_node に届いて release stop の指令が来るまでのつなぎの減速度 [m/s²]と、つなぐ最長 [ns]
HANDOVER_DECEL_M_S2 = 2.0
HANDOVER_BRIDGE_NS = 200_000_000
#: 受け渡し中に「人が舵を切った」とみなす舵の指令 [rad]（GUI は無操作で 0 を送る）
HANDOVER_STEER_INPUT_RAD = 0.01
#: GUI の時計と Pi の時計の進みの差として見込む量 [ms/s]（`lateness_ms`）。
#: 水晶のずれ（0.1ms/s 未満）より十分大きく、溜まっていた指令の遅れ（秒単位）より十分小さい
CMD_CLOCK_DRIFT_MS_PER_S = 1.0
#: 遅れた「走れ」を捨て続けて（`lateness_ms`）これだけ経ったら、遅れが一時的な溜まりではなく
#: 恒常的な増加（回線の遅延が増えたまま）とみなして**操縦権を外す**。基準は操縦権を取るたびに
#: 測り直すので、人が取り直せば新しい遅延で再開できる（放っておくと基準が追いつく最大約50秒、
#: 走れないまま待たされる）。まとめて届く溜まりは数百ms で流れ切るので、それより十分長く
CMD_LATE_RELEASE_NS = 2 * NS
#: 操縦者の指令の間隔がこれより開いたあとの**最初の**「走れ」は通さない。バックグラウンドで 1Hz に
#: 間引かれた GUI が、1発ごとに「変化あり」で即時中継されて 150ms ずつ走るのを止める
#: （50Hz で再開すれば次の1発（20ms 後）から通る）。デッドマン（150ms）より十分長く
CMD_SPARSE_GAP_NS = 300_000_000
#: `vehicle_state` の `t_pub` がこれより古ければ「古い」（io_node が止まった・バスが詰まった）。
#: io_node は `TELEMETRY` が届くたび（100Hz）に出す。`TELEMETRY` の途絶は io_node 自身が 200ms で FAULT にして
#: 止めるので、それより長く取り、io_node より先には効かせない。古い間は GUI の操縦の ARM を落として中継する
#: （`decide`。状態の見えない車を走らせない）・`/ws/telemetry` に古さを載せる（`TelemetryServer._snapshot`。A-3）
VS_STALE_NS = 500_000_000


@dataclass(frozen=True)
class ArbiterLimits:
    """`config/vehicle.toml` の `[safety]` から来る閾値（A-5: 読むのは `main` の1回。ここへは注入する）。"""

    #: 操縦クライアントからの指令がこれだけ途絶したら DISARM に落とす（§8.2）。
    #: io_node の `CMD_TIMEOUT_NS` と**同じ値**（別々に判定するが数字は1つ）
    cmd_deadman_ms: float
    #: **自律走行中だけ**、GUI の指令の途絶をここまで待つ（`auto_link_grace_ms`）。`cmd_deadman` より短くはしない
    auto_link_grace_ms: float
    #: `auto/cmd` がこれだけ古ければ中継しない（＝制動に落とす）。planning_node は 50Hz で出しているので 10 発ぶんの猶予
    auto_cmd_stale_ms: float
    #: 自律の加速度の上限の頭打ち [m/s²]（`[safety] cmd_accel_limit_m_s2`。`Vehicle.speed_ramp_max_m_s2`）
    speed_ramp_max_m_s2: float

    @classmethod
    def from_vehicle(cls, v) -> ArbiterLimits:
        return cls(cmd_deadman_ms=v.cmd_deadman_ms, auto_link_grace_ms=v.auto_link_grace_ms,
                   auto_cmd_stale_ms=v.auto_cmd_stale_ms, speed_ramp_max_m_s2=v.speed_ramp_max_m_s2)

    @property
    def cmd_deadman_ns(self) -> int:
        return int(self.cmd_deadman_ms * 1_000_000)

    @property
    def auto_link_grace_ns(self) -> int:
        return max(self.cmd_deadman_ns, int(self.auto_link_grace_ms * 1_000_000))

    @property
    def auto_cmd_stale_ns(self) -> int:
        return int(self.auto_cmd_stale_ms * 1_000_000)


@dataclass(frozen=True, slots=True)
class Decision:
    """`decide` の結果。呼び元は `cmd` をバスに出し、`disengage` なら engage を落として `auto/ctrl` を流し、
    `status` なら GUI へ状態を配り直す。"""

    cmd: DriveCmd
    #: 自律走行中に GUI の指令が途絶えた（デッドマン）。engage を落とすこと
    disengage: bool = False
    #: 診断に出す数（デッドマン・自律の途絶・受け渡し）が変わった
    status: bool = False


@dataclass(frozen=True, slots=True)
class GuiCmdVerdict:
    """`accept_gui_cmd` の結果。"""

    #: 中身が変わったので、定期送信を待たずに `/cmd` へ出すこと（`decide` を呼んで送る）
    relay: bool = False
    #: 遅れた「走れ」が `CMD_LATE_RELEASE_NS` 続いた。操縦権を外して人に取り直させること
    release: bool = False


class CmdArbiter:
    """指令の決定に要る状態を全部持つ。**1プロセスに1つ**（`TelemetryServer` が持つ）。

    操縦権を持つ接続が誰か（`controller`）・engage しているか（`auto_engaged`）・選ばれた planner
    （`auto_mode`）は `TelemetryServer` の持ち物（GUI の操作・保存と絡むため）で、呼ぶたびに引数で受ける。
    """

    def __init__(self, limits: ArbiterLimits) -> None:
        self.limits = limits
        # ── GUI の操縦指令 ──
        #: 最後に受け付けた操縦者の指令と、その受信時刻（デッドマンの起点）
        self.last_cmd: DriveCmd | None = None
        self.last_cmd_ns = 0
        #: 前回の `decide` で「操縦者が居た」と判断したか（デッドマンの切れ目を数える）
        self.cmd_was_live = False
        #: デッドマンが働いて DISARM に落とした回数
        self.deadman_trips = 0
        #: GUI の E-Stop を受けたあと、**操縦者から `arm=False` の指令が一度届くまで True**。
        #: その間は ARM 付きの指令を通さない（`decide`）。止めた直後に、ARM を保持したままの
        #: GUI が操縦権を取り直しただけで走り出すのを防ぐ（人が ARM を入れ直すことを求める）
        self.estop_hold = False
        #: 直前に見た `diag/link.estop_active`（立ち上がりで engage を落とす。`estop_rising`）
        self.last_estop_active = False
        # ── 遅れ・間引きの守り（`accept_gui_cmd`） ──
        #: GUI の時刻 → Pi の受信時刻の差の最小値 [ms] と、それを更新した時刻。操縦権ごとに測り直す
        self.clock_base_ms: float | None = None
        self.clock_base_ns = 0
        #: 遅れた「走れ」を捨て続けている最初の時刻（捨てていなければ None。`CMD_LATE_RELEASE_NS`）
        self.late_since_ns: int | None = None
        #: 操縦者の直前の指令の到着時刻（捨てたものも含む。0 = 操縦権を取って最初）
        self.prev_cmd_arrival_ns = 0
        #: 遅れて届いたので捨てた「走れ」の指令の数
        self.stale_cmds = 0
        #: 間隔が開いたあとの最初の「走れ」として通さなかった指令の数（`CMD_SPARSE_GAP_NS`）
        self.sparse_cmds = 0
        # ── 自律の合流（`merge_auto`） ──
        #: engage したまま `auto/cmd` が途絶して制動に落とした回数
        self.auto_stalls = 0
        self.auto_was_fresh = True
        #: planner が最後に出した舵角 [rad]。`auto/cmd` が途絶えて制動に落とす間、これを保持する
        self.auto_last_steer = 0.0
        #: 最後に見た `auto/cmd` の中身（`auto_changed`）
        self.last_auto_key: tuple | None = None
        # ── 解除の受け渡し（`_handover`） ──
        #: 直前に出した `/cmd` が自律の指令だったか（解除の瞬間を見つける）
        self.relayed_auto = False
        #: 解除の受け渡しで止めている間の舵（自律が最後に出した値）。止めていなければ None
        self.handover_steer: float | None = None
        #: 受け渡しを始めた時刻。release stop が届くまでのつなぎ（`_handover_cmd`）に使う
        self.handover_t0 = 0
        #: 解除の受け渡しで止めた回数
        self.handover_stops = 0
        #: 今の呼び出しで診断の数が変わったか（`take_status`）
        self._status = False

    # ── 操縦権・E-Stop・engage ──

    def reset_operator(self) -> None:
        """操縦権が替わった（取った・外れた）。前の操縦者の指令と遅れの基準を捨てる。"""
        self.clock_base_ms = None    # 遅れの基準は操縦権を取るたびに測り直す
        self.late_since_ns = None
        self.prev_cmd_arrival_ns = 0
        self.last_cmd = None
        self.last_cmd_ns = 0

    def estop(self) -> None:
        """GUI の E-Stop（**誰であっても止められる**）。次の操縦者が ARM を入れ直す（`arm=False` を
        一度送る）まで ARM を通さない。"""
        self.last_cmd = None
        self.last_cmd_ns = 0
        self.estop_hold = True

    def estop_rising(self, active: bool) -> bool:
        """STM32 の `estop_active` を渡す。立ち上がった周だけ True（呼び元は engage を落とす）。

        物理ボタンや STM32 側の判断で止まったときも、GUI の E-Stop と同じ扱いにする。
        engage を残すと、E-Stop を解除して ARM し直した瞬間に、人が engage していないのに
        planner の指令で走り出す。
        """
        rising = active and not self.last_estop_active
        self.last_estop_active = active
        return rising

    def engaged(self) -> None:
        """人が engage した。前の走行の途絶の数え・舵を持ち越さない。"""
        self.auto_stalls = 0
        self.auto_was_fresh = True
        self.auto_last_steer = 0.0     # 前の走行の舵を持ち越さない

    # ── GUI の操縦指令 ──

    def lateness_ms(self, t_client, now_ns: int) -> float:
        """この指令が**いつもよりどれだけ遅れて届いたか** [ms]。時計合わせは要らない。

        GUI は指令に自分の時計（`performance.now()` [ms]）を載せる。「Pi の受信時刻 −
        GUI の時刻」は「時計の差 ＋ 届くまでの時間」で、**その最小値がいちばん速く届いた
        ときの値**。今回の値がそこからどれだけ大きいかが遅れになる。2つの時計の進みの差で
        基準がずれないよう、最小値は `CMD_CLOCK_DRIFT_MS_PER_S` ずつ緩めていく。

        `t` を載せない古い GUI は 0（判定しない）。
        """
        if not isinstance(t_client, (int, float)) or isinstance(t_client, bool) \
                or not math.isfinite(t_client):
            return 0.0
        sample = now_ns / 1e6 - float(t_client)
        base = self.clock_base_ms
        if base is not None:
            base += (now_ns - self.clock_base_ns) / 1e9 * CMD_CLOCK_DRIFT_MS_PER_S
        if base is None or sample < base:
            base = sample
        self.clock_base_ms = base
        self.clock_base_ns = now_ns
        return sample - base

    def accept_gui_cmd(self, cmd: DriveCmd, t_client, now_ns: int) -> GuiCmdVerdict:
        """操縦者の指令（復号済み）を受け付ける。`t_client` は GUI が載せた送信時刻（無ければ None）。

        **遅れて届いた「走れ」は捨てる**。Wi-Fi が詰まると GUI の指令はブラウザと TCP に溜まり、
        復帰した瞬間にまとめて届く。受信時刻だけで鮮度を見ると、何十秒も前の ARM でデッドマンが
        「生きている」に戻り、人の操作なしに走り出す。**止める指令（DISARM・`arm=false`）は遅れていても通す**。
        """
        if not cmd.arm:
            # 人が ARM を外した。E-Stop 後の「ARM を入れ直すまで通さない」をここで解く
            self.estop_hold = False
        late_ms = self.lateness_ms(t_client, now_ns)
        gap_ns = now_ns - self.prev_cmd_arrival_ns if self.prev_cmd_arrival_ns else 0
        self.prev_cmd_arrival_ns = now_ns
        go = cmd.arm and cmd.mode != 0
        if late_ms > self.limits.cmd_deadman_ms and go:
            self.stale_cmds += 1
            if self.late_since_ns is None:
                self.late_since_ns = now_ns
            elif now_ns - self.late_since_ns >= CMD_LATE_RELEASE_NS:
                # 遅れが続いている＝基準が古い。操縦権を外して人に取り直させる（測り直す）
                return GuiCmdVerdict(release=True)
            return GuiCmdVerdict()
        if go:
            self.late_since_ns = None
        if go and gap_ns > CMD_SPARSE_GAP_NS:
            # 間引かれた指令（バックグラウンドの 1Hz 等）や途絶明けの最初の1発では走らせない。
            # 到着は記録したので、続けて 50Hz で届けば次の指令から通る
            self.sparse_cmds += 1
            return GuiCmdVerdict()
        # **中身が変わったらその場で `/cmd` へ**。50Hz の定期送信を待つと
        # GUI の 50Hz と非同期で平均10ms・最大20ms遅れ、人のブレーキも同じだけ遅れた。
        # 同じ中身の繰り返し（スティックを保持中）は送らない——デッドマンの鮮度だけ更新し、
        # 定期送信に任せる。Wi-Fi の詰まりでまとめて届いても、変化したものだけが順に出る
        # （時間で間引くと、まとめて届いたブレーキが次の定期送信まで遅れる）
        changed = cmd != self.last_cmd or not self.cmd_was_live
        self.last_cmd = cmd
        self.last_cmd_ns = now_ns
        return GuiCmdVerdict(relay=changed)

    # ── 自律の指令 ──

    def auto_changed(self, auto: DriveCmd) -> bool:
        """`auto/cmd` の中身が前回から変わったか（変わっていたら呼び元は `/cmd` をその場で出す）。

        中身が同じ `auto/cmd`（planning_node の50Hzの繰り返し）では送らない——定期送信に任せる。"""
        # 指令の中身で STM32 に効くものは全部キーに入れる（入れ忘れると、その変化だけ次の定期送信まで最大 20ms 遅れる）
        key = (auto.mode, auto.arm, auto.brake, auto.brake_torque, auto.target_speed, auto.target_steer,
               auto.accel_limit, auto.launch, auto.passing, auto.winker_left, auto.winker_right,
               auto.torque_mode, auto.target_torque, tuple(sorted(auto.fw_overrides.items())))
        if key == self.last_auto_key:
            return False
        self.last_auto_key = key
        return True

    # ── 決定 ──

    def take_status(self) -> bool:
        """前回から診断の数が変わったか（読むと下ろす）。"""
        s, self._status = self._status, False
        return s

    def decide(self, now: int, *, auto_mode: str, auto_engaged: bool, auto: DriveCmd | None,
               vs_speed: float | None, vs_age_ns: int) -> Decision:
        """今この瞬間の `/cmd` を1つ決める。定期送信と即時送信（自律の判断の変化・人の操作）が
        **この1箇所**を通る。

        `auto` は最新の `auto/cmd`（無ければ None）、`vs_speed` は最新の `vehicle_state.speed`
        （無ければ None）、`vs_age_ns` はその古さ（測れなければ -1）。
        """
        self._status = False
        disengage = False
        last = self.last_cmd
        # **自律走行中は GUI の指令の途絶を長く待つ**。走らせているのは planner で、
        # GUI の指令は「人が ARM したまま」を伝えているだけ。Wi-Fi の瞬断で止める理由が無い。
        # planner の指令が古くなれば `merge_auto` が制動に読み替えるのは変わらない
        riding_auto = (last is not None and last.mode == 2 and last.arm
                       and auto_engaged and bool(auto_mode))
        limit = self.limits.auto_link_grace_ns if riding_auto else self.limits.cmd_deadman_ns
        live = last is not None and (now - self.last_cmd_ns) <= limit
        if live and last.arm and vs_age_ns > VS_STALE_NS:
            # `vehicle_state` が古い（io_node が止まった等）。車の状態が見えないまま走らせない。
            # ARM を落として中継する（`estop_hold` と同じ形。io_node はこれを「人が外した」に数えない）
            cmd = msgspec.structs.replace(
                last, arm=False, target_speed=0.0, target_torque=0.0, launch=False,
                source=CMD_SOURCE_VS_STALE)
        elif live and self.estop_hold and last.arm:
            # E-Stop のあと、人が ARM を入れ直していない。**ARM を落として中継する**
            # （灯火などはそのまま通す。自律の指令も混ぜない）
            cmd = msgspec.structs.replace(
                last, arm=False, target_speed=0.0, target_torque=0.0, launch=False,
                source=CMD_SOURCE_ESTOP_HOLD)
        elif live:
            cmd = last
            if cmd.mode == 2 and auto_engaged and auto_mode:
                cmd = self.merge_auto(cmd, now, auto_mode=auto_mode, auto=auto)
            elif self._handover(cmd, now, vs_speed):
                cmd = self._handover_cmd(cmd, now, auto)
            else:
                # **`last_cmd` そのものを送らない**。`pub.send` は渡した msg に
                # `seq`/`t_pub` を押すので、`accept_gui_cmd` の「前回と同じ中身か」の比較が
                # 常に不一致になり、手動操縦中は GUI の指令を毎回その場で中継していた
                # （実機で `/cmd` が 50Hz のはずが 97Hz。定期送信と合わせて2倍）
                cmd = msgspec.structs.replace(cmd)
        else:
            if self.cmd_was_live:
                self.deadman_trips += 1
                if riding_auto:
                    # **自律走行中に GUI の指令が途絶えた。engage も落とす。** 残すと、回線が
                    # 戻って GUI の ARM が届いた瞬間に、人の操作なしでまた走り出す
                    # （止まった車を取りに行っている最中かもしれない）。再開は人の engage から
                    disengage = True
                self._status = True
            cmd = DriveCmd(mode=0, source=CMD_SOURCE_DEADMAN)
        self.cmd_was_live = live
        self.relayed_auto = cmd.source.startswith("auto:")
        if not cmd.source.startswith("handover") and self.handover_steer is not None:
            self.handover_steer = None
            self._status = True
        return Decision(cmd=cmd, disengage=disengage, status=self.take_status())

    def _handover(self, gui: DriveCmd, now: int, vs_speed: float | None) -> bool:
        """自律の解除から人の操縦への受け渡しの間か（True なら `decide` が止める指令に替える）。

        **解除は「人の無操作の指令へ切り替わる」ことであって、止まることではない。** GUI の手動の
        指令は、無操作なら舵 0・速度 0（トルク制御ならトルク 0 = 惰行）。走行中に解除すると、その瞬間に
        舵が直進へ戻り、トルク制御なら惰行で進み続ける。2026-11-06 `surge_20261106_024246`: 左旋回中
        （2.6m/s・舵 +0.20rad）に解除 → 舵 0・トルク 0 の惰行（−0.6m/s²）になり、0.55s 後に外の壁へ
        2.15m/s で当たった。

        そこで、**自律の指令を送っていた直後に自律でなくなり、車が走っていたら**（解除の理由は問わない:
        GUI の解除・モードの変更・操縦権の解放・E-Stop の後始末）、次のどれかまで止める（止め方は
        `_handover_cmd`: planner が経路に沿って止めていればその舵と減速度、無ければ最大制動）:

        - 車が止まった（`HANDOVER_STILL_M_S` 未満）
        - 人がアクセルを入れた（速度・トルクの指令が 0 でない）= 人が運転を引き取った
        - もう一度 engage した（`decide` の自律の分岐が先に効く）

        舵は自律が最後に出した値を保つ（直進へ戻すと旋回中なら外へ飛び出す。`merge_auto` の途絶時と
        同じ方針）。人が舵を切っていればその値を使う（ブレーキは掛けたまま）。GUI の運転の設定
        （速度・トルク・MT）に依らない。DISARM・デッドマンは別の分岐で、ここは通らない。
        """
        if gui.mode == 0 or not gui.arm:
            return False
        moving = vs_speed is None or abs(float(vs_speed)) >= HANDOVER_STILL_M_S
        human_drives = gui.target_speed != 0.0 or (gui.torque_mode and gui.target_torque != 0.0)
        if not moving or human_drives:
            return False
        if self.handover_steer is None:
            if not self.relayed_auto:
                return False
            self.handover_steer = float(self.auto_last_steer)
            self.handover_t0 = now
            self.handover_stops += 1
            self._status = True
        return True

    def _handover_cmd(self, gui: DriveCmd, now: int, auto: DriveCmd | None) -> DriveCmd:
        """解除の受け渡し中（`_handover`）に送る、止める指令。

        planning_node が解除の後も経路に沿って舵を取っている（release stop、`planning_node._release_cmd`）
        なら、**その舵と減速度を借りて**、目標車速 0 へ `accel_limit` で減速する（制動は planner が
        止まれと言ったときだけ）。★舵を固定した最大制動は、後輪だけの制動で 3.8〜4.0m/s からスピンして
        壁に当たった（2026-11-08 の試走、5 本中 3 本）。解除が planning_node に届くまでの数十 ms は、
        まだ普通の自律の指令が来るので、その舵で `HANDOVER_DECEL_M_S2` の減速にする。
        借りられる指令が無い（planner が対応していない・指令が古い）なら、舵を最後の値で保って
        最大制動。人が舵を切っていればその値を使う。
        """
        steer_in = abs(gui.target_steer) >= HANDOVER_STEER_INPUT_RAD
        usable = (auto is not None and auto.mode == 2 and auto.arm
                  and (now - auto.t_pub) <= self.limits.auto_cmd_stale_ns
                  and math.isfinite(auto.target_steer) and math.isfinite(auto.accel_limit))
        if usable and auto.source.endswith(RELEASE_STOP_TAG):
            decel = auto.accel_limit
            brake = auto.brake
        elif usable and auto.source.startswith("planning:") and self.handover_t0 > 0 \
                and now - self.handover_t0 <= HANDOVER_BRIDGE_NS:
            decel = HANDOVER_DECEL_M_S2
            brake = False
        else:
            usable = False
        if usable:
            self.handover_steer = float(auto.target_steer)
            return msgspec.structs.replace(
                gui, brake=brake, brake_torque=0.0, target_speed=0.0,
                accel_limit=min(max(decel, HANDOVER_DECEL_MIN_M_S2), self.limits.speed_ramp_max_m_s2),
                target_steer=gui.target_steer if steer_in else self.handover_steer,
                torque_mode=False, target_torque=0.0, launch=False, source="handover:path")
        return msgspec.structs.replace(
            gui, brake=True, brake_torque=0.0, target_speed=0.0,
            target_steer=gui.target_steer if steer_in else self.handover_steer,
            torque_mode=False, target_torque=0.0, launch=False, source="handover")

    def merge_auto(self, gui: DriveCmd, now: int, *, auto_mode: str, auto: DriveCmd | None) -> DriveCmd:
        """GUI の `cmd` の**速度・舵・制動だけ**を `auto/cmd` で差し替える。

        差し替えないもの（前照灯のモード・ホーン・`auto_stop`・`brake_torque`・
        レートリミット・`arm`）は GUI の値のまま通す。**自律走行中に前照灯の
        操作だけ効かなくなる理由が無い**し、`arm` は人間しか立てられない。
        パッシング・ウィンカーは planner の要求（障害物・駐車完了）と GUI の値の OR。

        `auto/cmd` が古ければ**最大制動**に落とす。engage したまま planning_node が
        死んだときに、最後の「走れ」が 150ms 残って壁に向かうのを防ぐ。
        `brake_torque` は GUI のスライダの値を使わず 0（= STM32 の最大）にする——弱く設定した
        まま自律走行していると、planner が止まったときの制動まで弱くなる。舵は最後に planner が
        出した値のまま保持する（直進へ戻すと、旋回中なら外へ飛び出す。STM32 のフェイルセーフが
        舵角を保持するのと同じ方針）。
        """
        fresh = (auto is not None and (now - auto.t_pub) <= self.limits.auto_cmd_stale_ns
                 # **走れという指令（mode=2・arm）だけを本物とみなす**（`_handover_cmd` の `usable` と
                 # 同じ条件）。planning_node が engage していない間の `planning:idle`（速度0・舵0・
                 # 制動なし）を載せると、planning の再起動や engage が届くまでの数十 ms に、制動なしで
                 # 舵が直進へ戻る。外れたら stale と同じ経路（最大制動＋舵保持）に落とす
                 and auto.mode == 2 and auto.arm
                 # **NaN/Inf な auto/cmd は「無い」のと同じ扱いにする**（issue #1）。
                 # `command_from_cmd` も同じ検査で弾くが（多層防御）、ここで落として
                 # おけば壊れた planner の出力を stale と同じ経路（制動）で扱える
                 and math.isfinite(auto.target_speed) and math.isfinite(auto.target_steer)
                 and math.isfinite(auto.accel_limit) and math.isfinite(auto.brake_torque))
        if not fresh:
            if self.auto_was_fresh:
                self.auto_stalls += 1
                self._status = True
            self.auto_was_fresh = False
            return msgspec.structs.replace(
                gui, mode=2, brake=True, brake_torque=0.0, target_speed=0.0,
                target_steer=self.auto_last_steer,
                torque_mode=False, target_torque=0.0, launch=False, fw_overrides={},
                source=f"auto:{auto_mode}:stale")
        self.auto_was_fresh = True
        self.auto_last_steer = auto.target_steer
        # 加速度の上限は GUI の値と planner の値の**小さい方**（planner は締める向きにしか
        # 効かせられない。0 は「指定なし」なので、指定のある方を採る）
        accel = gui.accel_limit
        if auto.accel_limit > 0:
            if accel > 0:
                accel = min(accel, auto.accel_limit)
            else:
                # GUI が指定していない（`accel_limit=0` を送るクライアント）と planner の値がそのまま
                # 出る。STM32 は上限を掛けないので、Pi 側の正（`[safety] cmd_accel_limit_m_s2`）
                # で頭打ちにする
                accel = min(auto.accel_limit, self.limits.speed_ramp_max_m_s2)
        # 制動トルクは planner の指定があればそれ、無ければ GUI の値。人（GUI）もブレーキを
        # 掛けていれば**強い方**（0 は「STM32 の最大」なので一番強い）
        brake_torque = gui.brake_torque
        if auto.brake and auto.brake_torque > 0:
            brake_torque = auto.brake_torque
            if gui.brake:
                brake_torque = 0.0 if gui.brake_torque <= 0 else max(gui.brake_torque, auto.brake_torque)
        # **人間のブレーキは自律中も必ず通る。** GUI は engage 解除も同時に投げるが、
        # その往復（数十 ms）のあいだブレーキが効かない時間を作らない
        return msgspec.structs.replace(
            gui, mode=2, brake=gui.brake or auto.brake, brake_torque=brake_torque,
            target_speed=auto.target_speed, target_steer=auto.target_steer, accel_limit=accel,
            # トルク直接指令は planner が自分で指定したときだけ（同定の試験）。**GUI 側の設定は
            # 持ち込まない**（ラジコンのトルクモードが ON のまま engage されうる）
            torque_mode=auto.torque_mode,
            target_torque=auto.target_torque if (auto.torque_mode
                                                 and math.isfinite(auto.target_torque)) else 0.0,
            # ローンチコントロールも planner の指定だけ（★v0.20。手動操作では GUI の値がそのまま通る）
            launch=auto.launch,
            # 灯火は人（GUI）の操作と planner の要求の OR（人が消せない・planner が人の操作を消さない）
            passing=gui.passing or auto.passing,
            winker_left=gui.winker_left or auto.winker_left,
            winker_right=gui.winker_right or auto.winker_right,
            winker_mode=gui.winker_mode,
            # STM32 の設定の一時的な上書きも planner の指定だけ（GUI の指令では常に空）
            fw_overrides=auto.fw_overrides,
            source=f"auto:{auto_mode}")
