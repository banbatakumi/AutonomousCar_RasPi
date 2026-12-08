"""planning_node — 点群から走行指令を作る（`docs/system_overview.md` §6 / §9）。

    .venv/bin/python -m raspi.nodes.planning_node
    .venv/bin/python -m raspi.nodes.planning_node --mode ftg   # 起動時のモードを指定
    .venv/bin/python -m raspi.nodes.planning_node --quiet

- **購読**: `vehicle_state`・`auto/ctrl`（どのモードで走るかの意思）・
  登録されている全 planner の `input_topic`（既定 `scan`。カメラ系 planner は
  `line/cam` などを使う。`input_topics()` が和集合を作る）
- **発行**: `auto/cmd`（走行指令）・`auto/state`（判断の根拠）・
  `auto/map`（地図と経路。**変わったときだけ**）・`hb/planning`

アルゴリズムそのものは `raspi/auto/` にあり、このノードは配線だけを持つ。

## `cmd` ではなく `auto/cmd` に出す

**`cmd` の発行元は telemetry_node だけ**にしてある。ここが直接 `cmd` に出すと、
telemetry_node も 50Hz で `cmd`（操縦者不在なら DISARM）を流しているので、
購読側からは区別できないまま交互に上書きし合う。「勝手にハンドルが戻る」
という再現困難な症状になり、しかも**止める側が負けることがある**。

代わりに、engage されている間だけ telemetry_node が `auto/cmd` を `cmd` へ
中継する（`telemetry_node._cmd_pump`）。人間のデッドマン（GUI が 50Hz で
送り続ける・150ms 途絶で DISARM）は自律走行中もそのまま生きる。

設計時は「planning → io 直行」で遅延段数を最小にするつもりだった
（`docs/system_overview.md` §4）。中継しても増えるのは telemetry_node の 50Hz 周期ぶん
（最悪 20ms）で、指令の生成元が 1 つに定まる価値の方が大きいと判断した。

## engage していなくても計画は回す

`auto/ctrl.engaged` が False でも planner は動かし続け、`auto/state` を出す。
**走らせる前に「今なら何をするか」を GUI で見られる**ようにするため。
ラジコンで手動走行しながら、FTG がどのギャップを選ぶかを眺められる。

このとき `auto/cmd` は `mode=DISARM` / `arm=False` / 速度 0 で出る。
中継側でも engage を確認しているので**二重に閉じている**。

## 計画は入力が来たときだけ

`scan`（LiDAR）は 10Hz、`auto/cmd` の発行は 50Hz（新しい判断はその場で1回多く送る。
telemetry_node・io_node も中身の変化をその場で中継する。平均約20ms短縮）。
同じ周で 5 回計算しても答えは変わらないので、**新しい周が来たときだけ** planner を回して結果を
保持する（どのトピックが「入力」かは `Planner.input_topic` が決める。
カメラ系 planner なら `line/cam` のケイデンスがこれに当たる）。
"""

from __future__ import annotations

import argparse
import math
import sys
import time

import msgspec


from raspi.auto.base import CMD_HZ, RELEASE_STOP_TAG, StandstillSteer  # `auto/cmd` の発行レート
from raspi.auto.registry import PLANNERS, make_planner, merged_params
from raspi.bus import LATEST, Policy, Publisher, Subscriber
from raspi.core.cleanup import quiet_close
from raspi.core.vehicle import Vehicle
from raspi.msgs import AutoCtrl, AutoState, DriveCmd, Heartbeat as HbMsg
from raspi.msgs.types import (
    TOPIC_AUTO_CMD,
    TOPIC_AUTO_CTRL,
    TOPIC_AUTO_MAP,
    TOPIC_AUTO_STATE,
    TOPIC_E2E_MODEL,
    TOPIC_HB_PREFIX,
    TOPIC_ROUTE_SELECT,
    TOPIC_VEHICLE_STATE,
    Scan,
)
from raspi.nav.body_mask import body_ranges, mask_body
from raspi.nav.scan_filter import ScanFilter, config_from_items
from raspi.core.log import get_logger, setup_logging
from raspi.core.runner import run_node

_log = get_logger("planning")

__all__ = ["PlanningNode", "input_topics"]

NS = 1_000_000_000
#: `auto/state` の発行レート。点群が 10Hz なのでそれ以上出しても同じ絵になる
STATE_HZ = 10
#: planner に渡す `dt` の上限 [s]（点群が途絶えた後の最初の周）
MAX_PLAN_DT_S = 0.5
HB_HZ = 10
#: poll の最長待ち。期限計算が狂っても応答が止まらないための上限（= auto/cmd の1周期）
POLL_MAX_MS = 1000 // CMD_HZ


def _poll_timeout_ms(wait_ns: int) -> int:
    """次の期限までの残り時間を ms に切り上げる（期限を過ぎていれば 0、上限は `POLL_MAX_MS`）。"""
    if wait_ns <= 0:
        return 0
    return min(POLL_MAX_MS, -(-wait_ns // 1_000_000))


#: `vehicle_state` の購読。SLAM 系の脱スキュー（`slam2d_raceline`・`_slam2d_nav`）と同定の
#: `SensorGuard`・`DeadReckon` は `on_vehicle_state()` に**全サンプル**が来る前提。LATEST
#: （CONFLATE、キュー長1）だと、`plan()` が TELEMETRY の間隔（100Hz で10ms）より長くかかった周に
#: 途中のサンプルが捨てられる。地図作成の `plan()` は Mac で平均7ms・p99 28ms（Pi 5 は2〜3倍）
#: なので、捨てられる周が常にある。キューは約10秒分（100Hz × 1000）で、freeze の最大1.6秒の
#: ブロックでも溢れない。`self.sub.latest` は最後に受けた1件のまま
VEHICLE_STATE_POLICY = Policy(conflate=False, hwm=1000)


#: `vehicle_state` がこれより古ければ制動に読み替える [ms]（`PlanningNode._current`）。100Hz の
#: ストリームなので 30 通ぶん。planner は車速・オドメトリ・ヨーレートを最新値として使うので、
#: TELEMETRY だけが止まると固まった値で走り続ける（同定の `SensorGuard` もサンプルが来ないと働かない）
VEHICLE_STATE_STALE_MS = 300

#: 解除の後処理（`on_disengage`）を、車がこれより遅くなるまで待つ [m/s]（`PlanningNode._update_release`）
RELEASE_STILL_M_S = 0.1
#: 解除の後処理を待つ最長 [s]。止まりきれない（押されている・車速が来ない）ときも、ここで後処理する
RELEASE_MAX_WAIT_S = 6.0
#: 解除の後、経路に沿って止める（release stop）のは、これより速く走っていたときだけ [m/s]
RELEASE_STOP_MIN_M_S = 0.3

#: 走行中に起動し直したとき `auto/state` の理由に出す文言（`PlanningNode._apply_ctrl`）
_RESTART_NOTE = "★planning_node が起動し直した。自動運転を一度解除して入れ直してください"


def input_topics() -> set[str]:
    """登録されている全 planner が使う `input_topic` の和集合。

    **`Subscriber` は購読するトピック集合をコンストラクタ時に固定する**
    （後から `add_topic()` する口が無い）ので、GUI でモードを切り替えた瞬間に
    そのトピックが未購読、という事態を避けるには起動時に全部読んでおく必要がある。
    LiDAR 系 planner しか無かった今までは `scan` 1つで足りていたが、
    カメラ系などの planner はそれ以外を使う
    （`raspi/auto/base.py` の `Planner.input_topic`）。
    """
    return {cls.input_topic for cls in PLANNERS.values()}


class PlanningNode:
    """`docs/system_overview.md` §9 の配線。`auto/ctrl` の意思を planner へ渡し、判断を `auto/cmd` に出す。

    自己位置推定・地図・経路生成・追い抜きなどのアルゴリズムはすべて planner（`raspi/auto/`）が持つ。
    **足すときもこのノードの外側に置き、ここは配線のまま保つ。** planner を呼ぶ口は
    `raspi/auto/base.py` の `Planner` に全部宣言してある（ここで `getattr` で呼び分けない）。
    """

    def __init__(self, *, pub: Publisher, sub: Subscriber,
                 mode: str = "", quiet: bool = False) -> None:
        self.pub = pub
        self.sub = sub
        self.quiet = quiet

        #: 現在の意思（`auto/ctrl` の写し）。**telemetry_node が真値を持つ**
        self.ctrl = AutoCtrl(mode=mode, engaged=False)
        #: `--mode` 付きの起動でも planner の作成の例外でノードを落とさない（`_ask` と同じ理由）。
        #: 失敗したら planner 無しで起動し、理由を `auto/state` に出す
        self.planner = None
        mode_error = ""
        try:
            self.planner = make_planner(mode)
        except Exception as e:                      # noqa: BLE001
            mode_error = f"planner の作成に失敗: {e}"
            _log.info(mode_error)
        self._params: dict[str, float] = merged_params(mode, {})
        #: `auto/ctrl` を受けたことがあるか・**engaged=False を見たことがあるか**（`_apply_ctrl`）
        self._ctrl_seen = False
        self._engage_ok = False
        #: 起動した時点で既に engage されていた（＝走行中にこのノードが起動し直した）。
        #: 人が入れ直すまで engage を受けない
        self._engage_blocked = False
        #: 最後に `auto/cmd` へ出した舵 [rad]。**「分からない」（ready=False）の制動はこの舵を保つ**
        #: （`_cmd_from`）。engage・解除・モード変更で 0 に戻す
        self._last_steer = 0.0
        #: 停車の長さ（据え切りでステア MD を過熱させない）。planner が自前の `StandstillSteer` を
        #: 持たないときだけ使う（`_relax_standstill_steer`）
        self._still = StandstillSteer()
        self._still_t_ns = 0
        #: `auto/ctrl` の要求（地図の読み込み・経路の保存など）で planner が投げた例外。次の要求が
        #: 通るかモードが変わるまで `auto/state` の理由に出す（`_ask`）
        self._ctrl_error = mode_error
        #: 走行中の解除の後処理（`on_disengage`）を、車が止まるまで待っている（`_update_release`）。
        #: 待つ間も `plan()` は回るので、自己位置は止まった所まで追い続ける（解いた瞬間の姿勢を
        #: 再特定の種にすると、止まるまでの数 m・スピンで外れ、全域探索に十数秒かかる）
        self._release_pending = False
        self._release_t0_ns = 0
        #: 待つ間、planner が経路に沿って舵を取りながら止める（`release_stop_decel` を持つ planner だけ）。
        #: 値は止めるときの減速度 [m/s²]。0 なら使わない（telemetry_node の受け渡しが舵を固定して最大制動）
        self._release_decel = 0.0

        #: 最後に出した判断。新しい判断はその場で、それ以外は 50Hz で `auto/cmd` に繰り返す
        self.state = AutoState()
        self._last_scan_seq = -1
        self._last_map_seq: object = -1
        #: `route/select` で最後に反映した `(value, event_id)`
        self._last_route_select: tuple[str, int] = ("", 0)
        #: `route/select` を受けたことがあるか。最初の1通は起動前の出来事として読むだけ（`_apply_route_select`）
        self._route_select_seen = False
        self._last_plan_ns = 0
        self._plan_dt = 0.0
        self._plans = 0
        self._plan_hz = 0.0
        self._plan_ms_max = 0.0             #: 直近1秒の `plan()` の最大 [ms]
        self._ms_peak = 0.0
        self._hz_t0 = 0
        self._hz_n = 0

        #: LiDAR から車体の外形を出るまでの距離（`raspi/nav/body_mask.py`）。これより近い点は planner に渡さない
        veh = Vehicle.load()
        self._body = body_ranges(veh.footprint, veh.lidar_x, veh.lidar_y)
        #: 点群のノイズの除去（`raspi/nav/scan_filter.py`、全モード共通）。車体マスクの後に掛ける
        self._scan_filter = ScanFilter(config_from_items(veh.lidar_filter), lidar_x=veh.lidar_x, lidar_y=veh.lidar_y)

        self._running = False

    # ── 意思の受け取り ──

    def _ask(self, what: str, fn, *args, clear: bool = True) -> bool:
        """planner への要求（`request_*`・`close`・`reset` など）を呼ぶ。**例外でノードを落とさない。**

        ここで落ちると systemd が起動し直し、人が自動運転を入れ直すまで何も動かなくなる
        （`_engage_blocked`）。壊れた地図ファイルや経路の JSON 1つでそうなる理由は無いので、
        理由を `auto/state` に出して続ける。通ったら True。

        :param clear: 通ったら前の失敗の表示を消すか。**毎周期の通知（`set_engaged`）は False。**
            True だと「★地図の読み込みに失敗」が次の `plan()`（100ms 以内）で消え、人が読めなかった
        """
        try:
            fn(*args)
        except Exception as e:                      # noqa: BLE001
            self._ctrl_error = f"{what}に失敗: {e}"
            _log.info(f"{what}で例外: {e}")
            return False
        if clear:
            self._ctrl_error = ""
        return True

    def _apply_ctrl(self, c: AutoCtrl) -> None:
        """`auto/ctrl` を反映する。**モードが変わったら planner を作り直す。**

        パラメータだけの変更で作り直すと、スライダを動かすたびに舵の平滑化が
        リセットされて走りがカクつく。`reset()` はモードが変わったときだけ。
        """
        # ★ **起動後、engaged=False を一度見るまで engage を受けない。** 走行中にこのノードが
        #   落ちて起動し直すと（systemd の `Restart=on-failure`）、最初に届く `auto/ctrl` は
        #   engaged=True のままで、planner は作り直された初期状態——slam2d 系なら地図も
        #   経路も無い EXPLORE。そのまま受けると、人が ARM を握っている車が FTG の
        #   地図作成走行を始める。人が自動運転を入れ直すまで待つ
        if not c.engaged:
            self._engage_ok = True
        self._engage_blocked = c.engaged and not self._engage_ok
        if self._engage_blocked:
            c = msgspec.structs.replace(c, engaged=False)
        if not self._ctrl_seen:
            # 最初の1通に載っている回数（地図の読み込み・駐車の目標など）は、起動する前の
            # 出来事。今の planner への要求として読まない（古い駐車目標へ走り出さない）
            self._ctrl_seen = True
            self.ctrl = msgspec.structs.replace(c, mode=self.ctrl.mode, engaged=self.ctrl.engaged,
                                                params=self.ctrl.params)
        changed = c.mode != self.ctrl.mode
        # disengage も状態を捨てる契機にする。次に engage したときに、
        # **前回の舵の続きから動き出さない**ようにするため
        released = self.ctrl.engaged and not c.engaged
        if changed or c.engaged != self.ctrl.engaged:
            self._last_steer = 0.0          # 前の走行・前のモードの舵を持ち越さない
        # 要求は**回数が増えたときだけ**効かせる（`AutoCtrl.*_seq`）。モード変更（`changed`）と
        # 同一メッセージに乗って来ても、意思としてはどれも有効。宛先が要求ごとに違う（順序が重要）:
        # - 確定・削除・学習値の削除は**切り替え前の（今の）planner**へ。今の地図・学習値に対する操作で、
        #   学習値は `close()` が保存するので、捨てる前に消しておかないと書き戻る
        # - 読み込み・ヒント・駐車・経路は**作り直した後の planner**へ（`_apply_requests`）。★以前は
        #   これも切替前に送っていて、GUI が mode と load_map を1通で送ると（`startSlam2dLocate`）
        #   読み込みが FTG の何もしない `request_load` で消え、新しい slam2d は EXPLORE のまま残った
        #   （2026-12-08 のレビュー B-5）
        freeze = c.freeze_seq > self.ctrl.freeze_seq
        clear = c.clear_seq > self.ctrl.clear_seq
        load = c.race_seq > self.ctrl.race_seq
        grip_clear = c.grip_clear_seq > self.ctrl.grip_clear_seq
        hint = c.loc_hint_seq > self.ctrl.loc_hint_seq
        park = c.park_seq > self.ctrl.park_seq
        routes = c.routes_seq > self.ctrl.routes_seq
        route = c.route_seq > self.ctrl.route_seq
        self.ctrl = c
        if clear and self.planner is not None:
            self._ask("地図の削除", self.planner.request_clear)
            self._last_map_seq = -1
            if not self.quiet:
                _log.info("地図を削除（GUI）")
        if freeze and self.planner is not None:
            self._ask("地図の確定", self.planner.request_freeze)
            if not self.quiet:
                _log.info("地図を確定（GUI）")
        if grip_clear and self.planner is not None:
            # telemetry_node も先にファイルを消しているが、planner は学習値を持ったまま
            # 走っているので、こちらでも同じ地図の持ち物を初期化する（次に学習を保存しても
            # 古い値が書き戻らないように、ファイルの削除も planner 側でやり直す）
            self._ask("学習値の削除", self.planner.request_clear_grip, c.grip_clear_map)
            if not self.quiet:
                _log.info(f"学習値を削除（GUI）: {c.grip_clear_map}")
        if changed:
            if self.planner is not None:
                self._ask("planner の終了", self.planner.close)   # 経路計算のワーカーを残さない
            self.planner = None
            self._ctrl_error = ""
            # 作れなければ「モードなし」と同じ（走らない）。理由は `_ctrl_error` に残る
            self._ask(f"モード {c.mode} の開始", self._make_planner, c.mode)
            self.state = AutoState(mode=c.mode)
            self._last_scan_seq = -1
            self._last_map_seq = -1
            self._last_plan_ns = 0      # 前のモードを走っていた時間を、次の planner の最初の `dt` にしない
            if not self.quiet:
                who = self.planner.name if self.planner else "（なし）"
                _log.info(f"モード → {who}")
            # 作り直した直後に、既に届いている `e2e/model` の意思があれば
            # 即座に反映する（次のポンプまで待たせない）
            m = self.sub.latest.get(TOPIC_E2E_MODEL)
            if m is not None:
                self._apply_e2e_model(m)
        if self.planner is not None:
            # 解除だけなら `on_disengage`（slam2d 系は地図作成中の地図を残す。既定は `reset()`）。
            # 上書きしている planner だけ、走行中の解除で後処理を止まるまで遅らせる
            if c.engaged and self._release_pending and not changed:
                # 止まりきる前に入れ直した。後処理（地図の読み直し）をせず、そのまま走り続ける
                self._end_release(run_disengage=False)
            elif released and not changed and type(self.planner).overrides("on_disengage"):
                if not self._begin_release(c):
                    self._ask("解除の処理", self.planner.on_disengage)
            elif changed or released:
                self._end_release(run_disengage=False)
                self._ask("planner の初期化", self.planner.reset)
        else:
            self._end_release(run_disengage=False)
        # 作り直し・初期化（`reset()`）の**後**に送る（reset で読み込んだ地図が消えないように）
        if self.planner is not None:
            self._apply_requests(c, load=load, hint=hint, park=park, routes=routes, route=route)
        self._params = merged_params(c.mode, c.params)

    def _apply_requests(self, c: AutoCtrl, *, load: bool, hint: bool, park: bool,
                        routes: bool, route: bool) -> None:
        """モード切替の後の planner に送る要求（`_apply_ctrl` の B-5 のコメント）。"""
        pl = self.planner
        if load:
            self._ask("地図の読み込み", pl.request_load, c.race_map)
            self._last_map_seq = -1
            if not self.quiet:
                _log.info(f"地図を読み込み（GUI）: {c.race_map}")
        if hint:
            self._ask("自己位置のヒント", pl.request_locate_hint, c.loc_hint_x, c.loc_hint_y)
        if park:
            self._ask("駐車目標の設定", pl.request_park_target, c.park_x, c.park_y, c.park_yaw)
        # 経由点エディタの保存・走行中の経路グループ切替（`slam2d_route` だけが実装している）
        if routes:
            self._ask("経路の設定の保存", pl.request_routes, c.routes_json)
        if route:
            self._ask("経路の切替", pl.request_route, c.route_group, "gui")

    def _begin_release(self, c: AutoCtrl) -> bool:
        """走行中の解除なら、後処理（`on_disengage`）を止まるまで遅らせる。遅らせたら True。

        planner の `release_stop_decel(params)` が値を返せば（slam2d 系の RACE で経路を追っている）、
        待つ間は経路に沿って舵を取りながら、その減速度で止める（`_cmd_from`）。★解除の受け渡しが舵を固定した
        まま最大制動すると、後輪だけの制動で 3.8〜4.0m/s からスピンして壁に当たった（2026-11-08 の試走、
        5 本中 3 本。ヨーレート −1.5rad/s）。
        """
        vs = self.sub.latest.get(TOPIC_VEHICLE_STATE)
        speed = abs(float(vs.speed)) if vs is not None else 0.0
        if speed < RELEASE_STILL_M_S:
            return False
        self._release_pending = True
        self._release_t0_ns = time.monotonic_ns()
        self._release_decel = 0.0
        if speed >= RELEASE_STOP_MIN_M_S and self.state.ready:
            try:
                d = self.planner.release_stop_decel(merged_params(c.mode, c.params))
            except Exception as e:                  # noqa: BLE001  使えなければ従来の受け渡し
                _log.info(f"{self.planner.name} の release_stop_decel() が例外: {e}")
                d = None
            if d is not None and math.isfinite(d) and d > 0.0:
                self._release_decel = float(d)
        return True

    def _end_release(self, *, run_disengage: bool) -> None:
        if not self._release_pending:
            return
        self._release_pending = False
        self._release_decel = 0.0
        if run_disengage and self.planner is not None:
            self._ask("解除の処理", self.planner.on_disengage)

    def _update_release(self, now_ns: int) -> None:
        """解除の後処理を待っている間、止まった・待ちすぎたら後処理する。"""
        if not self._release_pending:
            return
        vs = self.sub.latest.get(TOPIC_VEHICLE_STATE)
        still = vs is None or abs(float(vs.speed)) < RELEASE_STILL_M_S
        if still or now_ns - self._release_t0_ns > int(RELEASE_MAX_WAIT_S * NS):
            self._end_release(run_disengage=True)

    @property
    def _release_stop(self) -> bool:
        return self._release_pending and self._release_decel > 0.0

    def _make_planner(self, mode: str) -> None:
        self.planner = make_planner(mode)

    def _apply_route_select(self, m) -> None:
        """信号認識（`route/select`）の切替要求。**`(value, event_id)` が変わったときだけ**
        （`RouteSelect` の docstring 参照。同じ値を繰り返し流されても1回だけ効かせる）。

        **起動後の最初の1通は起動前の出来事**として読むだけにする（`auto/ctrl` の `_ctrl_seen` と同じ作法）。
        走行中にこのノードが起動し直すと、`route/select` は最後の値を流し続けているので、そのまま
        受けると古い信号で経路をもう一度切り替える。
        """
        key = (m.value, m.event_id)
        if not self._route_select_seen:
            self._route_select_seen = True
            self._last_route_select = key
            return
        if not m.value or key == self._last_route_select:
            return
        self._last_route_select = key
        if self.planner is None:
            return
        try:
            self.planner.request_signal(m.value, m.source or "signal")
        except Exception as e:                      # noqa: BLE001  信号1つでノードを落とさない
            _log.info(f"経路の切替（信号）で例外: {e}")
            return
        if not self.quiet:
            _log.info(f"経路の切替要求（{m.source or 'signal'}）: {m.value}")

    def _apply_e2e_model(self, m) -> None:
        """`e2e/model`（GUIが選んだモデル名）を planner に伝える（`Planner.reload_if_changed`）。

        `raspi/auto/` は「新しい planner を足してもこのファイルは触らない」設計
        なので、`E2ELidar` をここで import して特別扱いしない。モデルを持たない planner は
        基底の何もしない実装（今のところ実装しているのは `E2ELidar` だけ）。
        """
        if self.planner is not None:
            self._ask("モデルの切替", self.planner.reload_if_changed, m.name)

    # ── 計画 ──

    def _replan(self, now_ns: int) -> bool:
        """新しい周が来ていれば判断し直す。判断したら True（呼び出し側が `auto/cmd` を即送る）。"""
        if self.planner is None:
            return False
        scan = self.sub.latest.get(self.planner.input_topic)
        if scan is None:
            return False
        if scan.seq == self._last_scan_seq:
            return False                    # 同じ周。計算しても答えは変わらない
        self._last_scan_seq = scan.seq

        # 上限を付ける: 点群が長く途絶えた後の最初の周が、巨大な `dt`（舵の平滑化・時間で進む試験の
        # ステップ）を planner に渡さない
        dt = min((now_ns - self._last_plan_ns) / NS, MAX_PLAN_DT_S) if self._last_plan_ns else 0.0
        self._last_plan_ns = now_ns

        if isinstance(scan, Scan):
            # 車体の内側の点（部品・配線の反射）を捨てる。残すと「前方 0.0m に障害物」で止まる（会場の試走で毎走行）
            scan = mask_body(scan, self._body)
        vs = self.sub.latest.get(TOPIC_VEHICLE_STATE)
        if isinstance(scan, Scan):
            # 孤立して前の周にも無い点・強度の低い点（日光・反射のノイズ）を捨てる。★障害物の判定は、近い物を
            # 2 周期の確認を待たずに扱うので、車のすぐ脇に出たノイズで止まった（2026-11-08 の試走、ヘアピン）
            scan = self._scan_filter.apply(scan, vs)
        # **`plan()` は engaged を知らない**（`plan()` の引数に含めていない——全 planner に影響する
        # ので変えない）。時間で進む試験（`raspi/auto/calib_*.py`）などは直前の `set_engaged` で知る
        # （試験開始前に勝手に進む・中止しても止まらないという不具合の修正）。
        # **毎周期の通知なので、通っても要求の失敗表示は消さない**（clear=False。レビュー B-7）
        self._ask("engage の通知", self.planner.set_engaged, self.ctrl.engaged or self._release_stop,
                  clear=False)
        t_plan = time.perf_counter()
        try:
            st = self.planner.plan(scan, vs, self._params, dt)
        except Exception as e:
            # planner側のバグでノード全体を巻き込んで落とさない。`ready=False`の
            # ままにして `_cmd_from` の「ready=Falseは必ず制動」に自然に落とす
            _log.info(f"{self.planner.name} の plan() が例外: {e}")
            st = AutoState(mode=self.ctrl.mode, planner=self.planner.name,
                           reason=f"plannerが例外: {e}")
        st.engaged = self.ctrl.engaged
        st.scan_dropped = self._scan_filter.dropped
        st.lidar_intensity_min = self._scan_filter.threshold
        if self._release_stop:
            st.reason = f"解除した。経路に沿って {self._release_decel:.1f}m/s² で止める（{st.reason}）"
        st.scan_age_ms = (now_ns - scan.t_capture) / 1e6
        st.plan_ms = (time.perf_counter() - t_plan) * 1000.0
        self._ms_peak = max(self._ms_peak, st.plan_ms)
        self._plans += 1
        self._hz_n += 1
        if self._hz_t0 == 0:
            self._hz_t0 = now_ns
        elif now_ns - self._hz_t0 >= NS:
            self._plan_hz = self._hz_n * NS / (now_ns - self._hz_t0)
            self._hz_t0 = now_ns
            self._hz_n = 0
            self._plan_ms_max, self._ms_peak = self._ms_peak, 0.0
        st.plan_hz = self._plan_hz
        st.plan_ms_max = max(self._plan_ms_max, self._ms_peak)
        self.state = st
        return True

    def _tick(self) -> None:
        """点群の合間に、追従だけを計算し直す（`Planner.tick`。既定は None で何もしない）。

        `plan()` は新しい周が来たとき（10Hz）しか走らない。その間も 50Hz で `auto/cmd` を
        送っているが、中身は同じ値の繰り返しだった——3m/s では次の周までに 30cm 進む。
        planner が「経路を追っているだけ」と判断した周期に限り、舵と速度を今の車両状態で
        更新する（判断そのもの——止まる・避ける——は `plan()` のまま）。
        """
        st = self.state
        if self.planner is None or not st.ready or st.brake:
            return
        try:
            out = self.planner.tick(self.sub.latest.get(TOPIC_VEHICLE_STATE))
        except Exception as e:                      # noqa: BLE001  直前の判断のまま送る
            _log.info(f"{self.planner.name} の tick() が例外: {e}")
            return
        if out is None:
            return
        steer, speed, ramp = out
        # 有限でない値が1つでもあれば、この周期は直前の `plan()` の判断のまま送る（レビュー B-9。
        # 舵・速度は `_cmd_from` が制動に読み替えるが、ランプ（`accel_limit`）は見ていなかった）
        vals = [v for v in (steer, speed) if v is not None] + ([ramp] if speed is not None else [])
        if not all(math.isfinite(float(v)) for v in vals):
            _log.info(f"{self.planner.name} の tick() が有限でない値を返した: {out}")
            return
        if steer is not None:
            st.target_steer = st.heading = float(steer)
        if speed is not None:
            st.target_speed = float(speed)
            st.accel_limit = float(ramp)

    def _current(self, now_ns: int) -> AutoState:
        """今この瞬間に有効な判断。**古い点群で走らせない。**

        `_replan` は新しい周が来たときしか動かないので、点群が途絶えても
        直前の判断が残り続ける。ここで鮮度を見て制動に読み替える。
        """
        st = self.state
        if self.planner is None:
            return AutoState(mode=self.ctrl.mode, engaged=self.ctrl.engaged,
                             reason=self._ctrl_error or "モードが選ばれていない")
        scan = self.sub.latest.get(self.planner.input_topic)
        if scan is None:
            return AutoState(mode=self.ctrl.mode, planner=self.planner.name,
                             engaged=self.ctrl.engaged, reason="点群がまだ届いていない")
        # **`t_pub`（publish時刻）だけでなく `t_capture`（センサ取得時刻）も見る。**
        # カメラ知覚ノードが同じ画像を掴み続けたまま推論し続けると（#2）、
        # `t_pub` は毎周期新しくても中身（`t_capture`）は凍ったままになる——
        # `t_pub` だけでは「新しい周に見えるが中身は古い」を検出できない
        age = now_ns - scan.t_pub
        cap_age = now_ns - scan.t_capture
        if age > self.planner.stale_ms * 1_000_000 or cap_age > self.planner.stale_ms * 1_000_000:
            age = max(age, cap_age)
            # 知覚ノードが失敗・未選択の結果を `t_capture=0` で出すと、鮮度判定が先に
            # 「古い」と言ってしまい本当の理由が隠れる。理由が載っていればそれを表示に使う
            # （止まる挙動は同じ。`t_capture=0` なら経過時間は意味が無いので付けない）
            why = getattr(scan, "reason", "") or ""
            if why and scan.t_capture <= 0:
                reason = why
            elif why:
                reason = f"{why}（点群が {age / 1e6:.0f}ms 古い）"
            else:
                reason = f"点群が {age / 1e6:.0f}ms 古い"
            return AutoState(mode=self.ctrl.mode, planner=self.planner.name,
                             engaged=self.ctrl.engaged,
                             scan_age_ms=age / 1e6, plan_hz=self._plan_hz,
                             reason=reason)
        # 車両状態も同じ。届いたことが無い（None）・時刻の無いもの（テスト・合成）は planner に任せる
        vs = self.sub.latest.get(TOPIC_VEHICLE_STATE)
        if vs is not None and vs.t_pub > 0 and now_ns - vs.t_pub > VEHICLE_STATE_STALE_MS * 1_000_000:
            return AutoState(mode=self.ctrl.mode, planner=self.planner.name,
                             engaged=self.ctrl.engaged, plan_hz=self._plan_hz,
                             reason=f"車両状態が {(now_ns - vs.t_pub) / 1e6:.0f}ms 古い")
        st.engaged = self.ctrl.engaged
        if self._ctrl_error and self._ctrl_error not in st.reason:
            st.reason = f"★{self._ctrl_error}（{st.reason}）" if st.reason else f"★{self._ctrl_error}"
        if self._engage_blocked and not st.reason.startswith(_RESTART_NOTE):
            st.reason = f"{_RESTART_NOTE}（{st.reason}）" if st.reason else _RESTART_NOTE
        return st

    def _cmd_from(self, st: AutoState) -> DriveCmd:
        """判断 → 走行指令。

        **`ready=False` は必ず制動になる。** planner が「分からない」と言った
        ときに惰行させると、分からないまま壁まで転がる。このときの舵は**最後に出した舵のまま**
        にする（`_last_steer`）——点群が古い・planner の例外・隙間が無い、はどれも新しい
        `AutoState`（舵 0）で来るので、そのまま載せると旋回中の最大制動と同時に舵が直進へ戻り、
        外へ飛び出す（中継側 `telemetry_node._merge_auto` が途絶のときに舵を保つのと同じ方針）。

        `arm` と `brake_torque` はここでは決めない（`brake_torque=0` は
        「未指定 ＝ STM32 の最大制動」の意味になる）。**中継側が GUI の値を
        使う**ので、planning_node が握るのは速度・舵・制動の有無だけ。
        """
        if not self.ctrl.engaged and self._release_stop:
            return self._release_cmd(st)
        if not self.ctrl.engaged:
            # engage していないときの指令は「見せるためだけ」の値。DISARM で出す
            return DriveCmd(mode=0, arm=False, source="planning:idle")
        # **NaN/Inf を出す planner がいたら「分からない」と同じ扱いにする**（issue #1）。
        # `e2e_lidar` 以外の planner は出力の isfinite チェックを持たない。
        # `command_from_cmd`/`_merge_auto` にも同じ検査があるが（多層防御）、
        # ここで落とせば `st.reason` に理由を残せる。速度のランプ（`accel_limit`）・制動トルクも
        # 指令に載るので同じに見る（レビュー B-9）
        if not all(math.isfinite(v) for v in (st.target_speed, st.target_steer,
                                              st.accel_limit, st.brake_torque)):
            st.ready = False
            # `self.state` を書き換えるので、毎周期付け足して伸び続けないように一度だけ付ける
            if "出力がNaN/Inf" not in st.reason:
                st.reason = f"{st.reason}（出力がNaN/Inf）" if st.reason else "出力がNaN/Inf"
        if not st.ready or st.brake:
            # 制動トルクは planner が決めた制動（ready）のときだけ載せる。「分からない」（ready=False）
            # の制動は 0＝中継側の GUI の値
            if st.ready:
                self._last_steer = st.target_steer
            else:
                st.target_steer = self._last_steer      # `auto/state` にも実際に出す舵を見せる
            return DriveCmd(mode=2, arm=True, brake=True,
                            target_speed=0.0, target_steer=st.target_steer,
                            brake_torque=st.brake_torque if st.ready else 0.0,
                            fw_overrides=st.fw_overrides if st.ready else {},
                            passing=st.passing, winker_left=st.winker_left,
                            winker_right=st.winker_right,
                            source=f"planning:{self.ctrl.mode}")
        if st.torque_mode and not math.isfinite(st.target_torque):
            st.ready = False
            st.reason = "出力がNaN/Inf"
            return DriveCmd(mode=2, arm=True, brake=True, target_steer=self._last_steer,
                            source=f"planning:{self.ctrl.mode}")
        self._last_steer = st.target_steer
        return DriveCmd(mode=2, arm=True,
                        target_speed=st.target_speed, target_steer=st.target_steer,
                        accel_limit=st.accel_limit,
                        torque_mode=st.torque_mode, target_torque=st.target_torque,
                        launch=st.launch,
                        passing=st.passing, winker_left=st.winker_left,
                        winker_right=st.winker_right,
                        fw_overrides=st.fw_overrides,
                        source=f"planning:{self.ctrl.mode}")

    def _release_cmd(self, st: AutoState) -> DriveCmd:
        """解除の後、経路に沿って止める指令（`_begin_release`）。

        目標速度 0・減速は `accel_limit`（STM32 の目標車速のランプ）で、舵は planner が経路を追う値。
        planner が「分からない」・止まれ（障害物）と言えば制動（舵は最後の値・planner の値）。
        **中継するかは telemetry_node が決める**（engage していないので `_merge_auto` は通らず、
        解除の受け渡し `_handover` がこの指令の舵と減速度だけを借りる）。
        """
        ok = st.ready and math.isfinite(st.target_steer)
        if ok:
            self._last_steer = st.target_steer
        return DriveCmd(mode=2, arm=True, brake=(not ok) or st.brake, target_speed=0.0,
                        target_steer=self._last_steer, accel_limit=self._release_decel,
                        source=f"planning:{self.ctrl.mode}{RELEASE_STOP_TAG}")

    def _relax_standstill_steer(self, cmd: DriveCmd, now_ns: int) -> DriveCmd:
        """停車が `StandstillSteer.HOLD_S` 続いたら舵を中立へ戻す（据え切りでステア MD が過熱する。
        `docs/system_overview.md` §2）。

        `park_to_point` は切り返しの途中を知っているので自前の `StandstillSteer` を持つ。それ以外の
        走行用 planner（障害物に当てて止まった・局所化を失って制動中、など）は、舵を最後の値のまま
        保つ（`_cmd_from`）ので、ここで一括して戻す。**システム同定の planner は対象外**（止まった
        まま舵を掛ける試験がある）。発進の指令（制動でも目標速度 0 でもない）は触らない。
        """
        if (not self.ctrl.engaged or self.planner is None or self.planner.category != "drive"
                or self.planner.handles_standstill_steer):
            self._still.reset()
            self._still_t_ns = 0
            return cmd
        dt = 0.0 if self._still_t_ns == 0 else min(0.2, max(0.0, (now_ns - self._still_t_ns) / 1e9))
        self._still_t_ns = now_ns
        self._still.observe(self.sub.latest.get(TOPIC_VEHICLE_STATE), dt)
        holding = cmd.brake or abs(cmd.target_speed) < 1e-3
        if self._still.relaxed and holding and cmd.target_steer != 0.0:
            return msgspec.structs.replace(cmd, target_steer=0.0)
        return cmd

    def _publish_map(self) -> None:
        """地図と経路を `auto/map` へ。**`map_seq` が変わったときだけ。**

        地図は 400×400 あって `auto/state`（10Hz）には載せられないので別トピック。
        planner が変わっていないものを返し続けてよい約束（`Planner.snapshot`）なので、
        ここでは版だけを見る。`scan` を同じ周で2回送らない `telemetry_node._snapshot`
        と同じ流儀。
        """
        if self.planner is None:
            return
        try:
            m = self.planner.snapshot()
        except Exception as e:                      # noqa: BLE001  表示専用。走行の判断を巻き込まない
            _log.info(f"{self.planner.name} の snapshot() が例外: {e}")
            return
        if m is None:
            return
        # 経路の版（`AutoMap.route_seq`）も見る。地図が凍結したあとも経路は
        # 変わる（経由点の編集・走行中の切替）
        key = (m.map_seq, m.route_seq)
        if key == self._last_map_seq:
            return
        self._last_map_seq = key
        self.pub.send(TOPIC_AUTO_MAP, m)

    # ── ループ ──

    def run(self, duration_s: float | None = None) -> None:
        self._running = True
        t_end = time.monotonic() + duration_s if duration_s else None
        cmd_period = NS // CMD_HZ
        next_cmd = time.monotonic_ns()
        next_state = next_cmd
        next_hb = next_cmd

        while self._running:
            if t_end and time.monotonic() >= t_end:
                break
            # **次の定期送信（auto/cmd・ハートビート）の期限までブロックする。**
            # 0 にすると CPU を 1 コア食い潰す。入力が届けば poll はその場で返るので
            # 再計画の遅れは増えない。以前の固定 2ms は入力が無くても 500Hz で起きていた
            # （planning_node を止めると制御系電流が約12mA下がる実測）
            wait_ns = min(next_cmd, next_hb) - time.monotonic_ns()
            for topic, msg in self.sub.poll(_poll_timeout_ms(wait_ns)):
                if topic == TOPIC_AUTO_CTRL:
                    self._apply_ctrl(msg)
                elif topic == TOPIC_E2E_MODEL:
                    self._apply_e2e_model(msg)
                elif topic == TOPIC_ROUTE_SELECT:
                    self._apply_route_select(msg)
                elif topic == TOPIC_VEHICLE_STATE:
                    # SLAM 系の planner は、点ごとの脱スキューのために
                    # **`plan()`の周期(10Hz)ではなく届いた順の全サンプル**が要る
                    # （使わない planner は基底の何もしない実装）
                    if self.planner is not None:
                        try:
                            self.planner.on_vehicle_state(msg)
                        except Exception as e:      # noqa: BLE001  planner のバグでノードを落とさない
                            _log.info(f"{self.planner.name} の on_vehicle_state() が例外: {e}")

            now = time.monotonic_ns()
            self._update_release(now)
            planned = self._replan(now)
            if not planned and now >= next_cmd:
                self._tick()

            # **新しい判断はその場で送る**。50Hz の定期送信を待つと平均10ms・
            # 最大20ms遅れていた。定期送信（途絶判定の鮮度を保つ繰り返し）はそのまま残し、
            # 送る中身は同じ `_cmd_from(_current())` を通す（判断が2通りにならない）。
            # 即送った後は次の定期送信を1周期後ろへずらす（ほぼ同時の重複を避ける。
            # 間隔が周期より開くことはない）
            if planned or now >= next_cmd:
                next_cmd = now + cmd_period if planned else next_cmd + cmd_period
                if now - next_cmd > cmd_period * 5:
                    next_cmd = now + cmd_period      # 大きく遅れたら追いつきをやめる
                st = self._current(now)
                self.pub.send(TOPIC_AUTO_CMD, self._relax_standstill_steer(self._cmd_from(st), now))
                if now >= next_state:
                    next_state = now + NS // STATE_HZ
                    self.pub.send(TOPIC_AUTO_STATE, st)
                    self._publish_map()

            if now >= next_hb:
                next_hb = now + NS // HB_HZ
                self.pub.send(TOPIC_HB_PREFIX + "planning",
                              HbMsg(node="planning",
                                    detail=f"{self.ctrl.mode or '-'}"
                                           f"{' engaged' if self.ctrl.engaged else ''}"))

    def stop(self) -> None:
        self._running = False

    def close(self) -> None:
        # 終了時に一発「止まれ」を置いてから消える。中継側が engage を見ている
        # ので実害は無いが、**最後の値が「走れ」で残らない**方が読みやすい
        # 届かなくても実害は無い（中継側が engage を見ている）。**送れたら送る**
        with quiet_close("終了時の auto/cmd 停止指令"):
            self.pub.send(TOPIC_AUTO_CMD, DriveCmd(mode=0, source="planning:shutdown"))
            self.pub.send(TOPIC_AUTO_STATE, AutoState(reason="planning_node 終了"))
        self.sub.close()
        self.pub.close()


def _preload_onnxruntime() -> None:
    """`onnxruntime` を起動時に読んでおく（入っていなければ何もしない）。

    `raspi/core/onnx_session.py` は呼ばれたときに import する。そのままだと GUI で `e2e_lidar` のモデルを
    初めて選んだ瞬間に、このノードの単一スレッドのループの中で import が走る。Mac で約 100ms
    （2回目以降のモデルの読み込みは約 4ms）で、Pi 5 では 2〜3 倍になり、`auto/cmd`・hb の途絶を
    受け側が最大制動に読み替える 200ms（`auto_cmd_stale_ms`）を超えうる（2026-12-08 のレビュー P-1）。
    """
    try:
        import onnxruntime  # noqa: F401
    except ImportError:
        pass


def main() -> int:
    setup_logging("planning")
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", default="",
                    help=f"起動時のモード（{'/'.join(PLANNERS) or 'なし'}）。"
                         f"通常は GUI から選ぶので指定は要らない")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    if args.mode and args.mode not in PLANNERS:
        print(f"知らないモード: {args.mode!r}（候補 {', '.join(PLANNERS)}）",
              file=sys.stderr)
        return 2

    _preload_onnxruntime()
    pub = Publisher("planning")
    topics = {TOPIC_AUTO_CTRL: LATEST, TOPIC_E2E_MODEL: LATEST, TOPIC_ROUTE_SELECT: LATEST}
    topics.update({t: LATEST for t in input_topics()})
    # `vehicle_state` だけは**全サンプル**を受ける（`VEHICLE_STATE_POLICY`）
    topics[TOPIC_VEHICLE_STATE] = VEHICLE_STATE_POLICY
    sub = Subscriber(topics)
    node = PlanningNode(pub=pub, sub=sub, mode=args.mode, quiet=args.quiet)

    if not args.quiet:
        _log.info(f"planning_node  publish {pub.endpoint}")
        _log.info(f"モード: {', '.join(f'{k}({v.name})' for k, v in PLANNERS.items())}")
        _log.info(f"起動時 {args.mode or '（なし。GUI の自動運転タブで選ぶ）'}")
        print("#\n# `auto/cmd` は engage されている間だけ telemetry_node が"
              " `cmd` へ中継する。")
        _log.info("**このノード単独では車は動かない**（ARM も人間が GUI で保持する）")

    run_node(node, node.run)
    if not args.quiet:
        print(f"\n=== 終了時の統計 ===\n計画 {node._plans} 回 "
              f"（実測 {node._plan_hz:.1f}Hz）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
