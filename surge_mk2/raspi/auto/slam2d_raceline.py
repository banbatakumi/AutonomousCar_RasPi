"""レーシングライン走行（`slam2d`版）— 地図を作り、アウトインアウトの経路を
引いて周回する。

状態機械は6段: `EXPLORE`（地図作成。engage 中は Follow the Gap、していなければ人の
ラジコン）→ `BUILD`（中心線とレーシングライン）→ `DONE`（保存して人を待つ）→
`LOCATE`（保存地図の上で自己位置を復元）→ `RACE`（周回）、障害物で進めないときだけ
`DETOUR`（Hybrid A* で抜ける）。保存済みの地図を読めば `LOCATE` から始まる。

自己位置推定は`slam2d/`（車体非依存の汎用SLAMライブラリ、`_slam2d_nav.Slam2dNav`経由）。
経路生成（`nav/centerline.py`・`nav/raceline.py`）・追従（`nav/purepursuit.py`）・
障害物検出（`nav/obstacles.py`）は`OccGrid`に対してダックタイピングで動くので、
`slam2d.core.grid.OccGrid`のインスタンスをそのまま渡している。

- **ループ閉じは EXPLORE→BUILD の瞬間に1回だけ**（`Slam2dNav.freeze_steps()` が
  `SlamSystem.flush_steps()` を回す。重いので1周期に少しずつ進め、その間は指令を出さない）。
  走行中（RACE）は`Frontend`直結の追跡専用
- 推測航法は`ExternalTwistModel`固定（ジャイロ＋車速。LiDAR だけで走るモードは無い）
"""

from __future__ import annotations

import atexit
import math
import multiprocessing
import os
import sys
import time
from dataclasses import replace
from typing import NamedTuple
from concurrent.futures import Executor, ProcessPoolExecutor, ThreadPoolExecutor

import numpy as np

from slam2d.core import globalmatch as gm_mod
from slam2d.core.localize import GlobalLocalizer, LocalizeConfig
from slam2d.core.locscore import LocateScorer
from slam2d.core.types import Pose2D

from ..core.vehicle import Vehicle
from ..msgs.types import AutoMap, AutoState, Scan, VehicleState
from ..nav import avoid as av_mod
from ..nav.body_mask import body_ranges, near_body
from ..nav import centerline as cl_mod
from ..nav import grip as grip_mod
from ..nav import obstacles as obs_mod
from ..nav import overtake as ot_mod
from ..nav import raceline as rl_mod
from ..nav.grid import pack_trinary
from ..nav.mpc import MPCConfig, MPCFollower, steer_rate_for
from ..nav.purepursuit import PursuitConfig, follow, nearest_index
from ..nav import speedctl
from ..nav.understeer import UndersteerLearner
from ..proto.generated.packets import FLG_FAULT_DRIVE_UNDERVOLTAGE, MDS_COMM_OK
from . import mapstore
from ._slam2d_nav import WALL_HIT_WEIGHT, Slam2dNav, occgrid_from_trinary
from .base import CMD_HZ, ParamSpec, Planner
from .follow_the_gap import FollowTheGap
from .park_to_point import ParkToPoint
from .raceline_parts import (Alias, AvoidState, DetourState, FollowState, GripState, LapCounter, LineState,
                             LocateState, MapPublish, MapState, ObstacleState, RouteCache, SafetyState)

__all__ = ["Slam2dRaceLine"]

#: `DONE`は「地図と経路ができた。保存済み。人間が『レーシングライン走行』を
#: 押すのを待っている」段。**BUILD完了後、自動ではRACEに進まない**——地図作成
#: 直後にそのまま走り出すと、`request_load()`のLOCATE経由で手動再配置しても
#: 走れるようにした意味が無くなる（人間が地図内の好きな場所へ車を置き直す間
#: を作るため）
EXPLORE, BUILD, DONE, LOCATE, RACE = "EXPLORE", "BUILD", "DONE", "LOCATE", "RACE"
#: 自己位置を特定できたが、自動運転に入っていない（GUI の「自己位置を特定」まで押し、
#: 「走行を開始」を待っている）段。他車が動かされた等で追跡を見失ったら LOCATE へ戻る
LOCATED = "LOCATED"
#: 車が動いている段階（`Slam2dRaceLine._may_parallel`）。`PARK` は `slam2d_route` の駐車
MOVING_PHASES = frozenset({EXPLORE, RACE, "DETOUR", "PARK"})
#: `LOCATED`で追跡を見失い続けたらやり直す周期数
LOCATED_LOST_CYCLES = 5
#: 横へ避けられない障害物・スタックを、Hybrid A*（`ParkToPoint`）で後退・切り返しも使って
#: 抜けている段。抜けたら RACE へ戻る
DETOUR = "DETOUR"
#: 同じ所で Hybrid A* を試す回数の上限（走り出せたら数え直す）
DETOUR_TRIES = 2
#: 避ける経路を引くとき、検出した障害物の半径を何倍に扱うか（`_plan_avoid`）
_OBS_GROW = 1.4
#: 同じく半径の下限 [m]
_OBS_MIN_R = 0.12
#: Hybrid A* で抜けるときの到着の許容。経路に戻れればよいので駐車ほど詰めない
#: （既定の駐車の許容だと、目標の手前で前後の切り返しを繰り返して終わらなかった）
_DETOUR_POS_TOL = 0.10
_DETOUR_YAW_TOL_DEG = 12.0
#: Hybrid A* で抜ける時間の上限 [s]（超えたら失敗として止まって待つ）
_DETOUR_MAX_S = 20.0
#: 横へ避けられない障害物の手前で止まる距離（車体前端から）[m]
_STOP_GAP = 0.35
#: 追い抜けない前の車に付いていくときの車間（車体前端から相手の後ろまで）[m]。★横へ出られる距離を
#: 残す（車の限界の曲率で横へ 0.3m 出るのに約 0.9m 走る）。0.3m だと真後ろに詰めすぎて、直線に
#: 出ても候補がすべて相手と重なり、0.5m/s の車の後ろを 1 周近く付いて回った（sim.bench --mover）
_FOLLOW_GAP = 0.70
#: 他車に付いていく車間を 0.3m に詰める案（バンビが許容、2026-11-21）は今は使っていない: 付いていく制御のまま詰めると
#: コーナーで追突し、付いていく速さを計画の速度で決める作り替えでも、計画の想定と実際の減速の食い違いで追突が増えた
#: （`docs/overtake.md` §7）。今は「止まり切れる車間（`_STOP_GAP`）＋空走」
#: 動く相手の残像を残す時間 [s]（`_overtake_step`）。見える点の一部が壁際の無視する帯に落ちると、
#: 推定の横位置が 1 周期で 20cm 以上跳ぶ（ヘアピンの頂点、sim.bench --mover）。直近の観測を推定
#: 速度で今へ進めたものも一緒に避ける
_GHOST_S = 0.4
#: 他車（動く障害物）との横の余裕の上限 [m]（`OvertakeConfig.margin_lat_moving`。「障害物との余裕」が
#: これより小さければそちら）。静止物の余裕（既定 0.20m）のままでは toyota2 で 0.7 倍の車も抜けない。
#: 0.10m はバンビが許容した値（2026-11-17。理想化した検証で 0.12m は 15/15、0.15m 以上は抜けない）
_OT_MARGIN_MOVING = 0.10
#: 覚える動く相手の位置の数（10Hz で約 3 分。`_overtake_step`）
_OPP_TRAIL_N = 2000
#: 追い抜きの計算時間の記録を残す数（`sim.bench` が読む）
_OT_HIST = 2000
#: 相手の予測の当たり具合を測り直す間隔 [s]（`_ot_calibrate`。1 周ぶんの軌跡を経路へ射影するので毎周期はしない）
_OT_CAL_PERIOD_S = 1.0
#: 付いていく相手の速さで、追跡の生の速さが予測より遅くても予測を使う幅 [m/s]（`_lead_speed`。生の速さの揺れ ±0.3〜0.5m/s）
_LEAD_U_TOL = 0.5
#: 車速が経路の速度よりこれ以上低ければ「追いつく途中」として扱う [m/s]（`_speed_cmd`）
_CATCH_UP_GAP = 0.3
#: 見通しの中で止まるとき、障害物の手前に残す間隔 [m]（`_sight_cap`）
_SIGHT_GAP = 0.05
#: 見通しの上限で 1 周がこの倍率を超えて遅くなったら reason に出す（`_sight_note`）
_SIGHT_NOTE_RATIO = 1.03
#: 障害物検出で「壁の近くを無視する幅」を経路に合わせて詰めるときの下限 [m]（`_obstacle_pad`。
#: 実機の自己位置のずれは p95 2〜3cm・最大 7cm。壁の点が隣の空きセルへ落ちるぶんは残す）
_OBS_PAD_MIN = 0.15
#: 車体のすぐ前（`blocking` が飛ばす足元の帯）で、車体外形と障害物の余裕がこれを切ったら止まる [m]
_NEAR_CLEAR = 0.02
#: 障害物で制動している途中に検出が途切れても、制動を保つ時間 [s]
_BRAKE_HOLD_S = 0.3
#: 経路から外れすぎて止まってから、Hybrid A* で戻り始めるまでの待ち [s]（`_off_route`）
_REJOIN_WAIT_S = 0.3
#: Hybrid A* で抜けた後、経路からの横ずれがこれ未満なら戻り経路を作らない [m]
_BLEND_MIN = 0.03
#: 経路へ合流する一時経路（`_join_back`）の長さの候補 [m]。曲率と壁の余裕を満たす中で、1 周の見積もり時間が
#: いちばん短いものを採る（短いほど急に曲がって遅く、長いほど外れた所を長く走る）
_JOIN_LENGTHS = (0.6, 0.9, 1.2, 1.6, 2.0, 2.6, 3.2, 4.0, 5.0)
#: 合流の一時経路を作る向きのずれの上限 [rad]。これより大きくずれていたら作らない（`join_speed` で乗る・
#: 外れすぎなら Hybrid A*）
_JOIN_MAX_HEADING = math.radians(60.0)
#: 合流の一時経路が壁に許す余裕の下限 [m]（今の車体の余裕がこれより小さければ、今の余裕 − 1cm まで許す）
_JOIN_MIN_CLEAR = 0.03
#: 引き直したラインへ乗り移ってよい、今の姿勢とのずれ（横 [m]・向き [rad]、`_try_adopt_line`）
_ADOPT_DIST = 0.04
_ADOPT_YAW = math.radians(6.0)
#: ローンチコントロールを要求する舵角の上限 [rad]（約7°。これより切っている発進は速度PIに任せる）
_LAUNCH_STEER_MAX = 0.12
#: 経路から「ずれた側の壁からの余裕 × `_SAT_CROSS_FRAC`」以上外れているとき、目標速度を今の速度の `_SAT_SLOW` 倍
#: （`v_min` が下限）に抑える（`_cross_cap`）。速度を落とすと同じ舵でよく曲がる（アンダーステアは v² で効く）。
#: ★ しきい値は壁からの余裕に合わせる。ラインは頂点や出口で壁から余裕ぶんの所を通るので、それ以上ずれたら
#:   壁に届く。以前の固定 0.15m は余裕 0.08m より大きく、出口では壁に当たってからでないと掛からなかった。
#: ★ 舵の状態は見ない。以前は舵が上限（上限の 97%）のときだけ掛けていたが、舵に余りがあるのに曲がりが
#:   足りない（K の誤差・加速中の荷重移動）ずれも同じく壁へ向かう
#: 舵がこの割合以上なら横の学習を止める（「舵が上限」。周回のタイムには数える）。舵を大きく切った低速のヘアピンは、
#: 速度ではなく舵で曲がれるかが決まっていて（実機 `surge_20261029_071044` の 2 つ目のヘアピンは毎周 上限の 99%）、
#: 横の上限とは関係ない兆候が出る（`054426`: 1.4m/s・舵 上限の 81〜88% で出た誤った前兆が横の上限を止めた）
GRIP_STEER_GATE = 0.80
#: 「舵が上限」が解けた後も、張り付いていた間にできた横偏差が戻るまでは学習を止めたままにする（「舵が上限の直後」）。
#: 実機 `surge_20261031_053025` の低μのヘアピンでは、舵が上限の間に外へ 17cm ずれ、上限の 80% を下回った直後の
#: 横偏差（0.12m 超）を安全装置 2 が前兆と取り、2 周で横の上限が 2.73 → 2.46 に下がった（グリップではなく舵で
#: 曲がり切れなかったずれ）。ずれが 0.12m を切るまで 0.4s、0.06m を切るまで 1.1s かかっていた。
#: 戻る（`_GRIP_SAT_CLEAR_M` 未満）か `_GRIP_SAT_HOLD_S` 経ったら解く。張り付いていた間の最大より `_GRIP_SAT_GROW_M`
#: 以上さらに膨らんだら（出口で本当に滑っている）すぐ解き、安全装置に任せる
_GRIP_SAT_HOLD_S = 1.5
_GRIP_SAT_CLEAR_M = 0.06
_GRIP_SAT_GROW_M = 0.04
_SAT_CROSS_FRAC = 0.8
#: `line_margin` の既定値（GUI の項目と同じ。パラメータが無いとき `wall_margins` が使う）
_LINE_MARGIN_DEFAULT = 0.08


def steer_sat_hold(sat_ns: int, sat_cross: float, sat: bool, cross: float, t_ns: int) -> tuple[int, float]:
    """「舵が上限の直後」の状態 `(最後に舵が上限だった時刻 [ns]・0 なら解けている, その間の横偏差の最大 [m])` を1周期進める。

    :param sat: この周期、舵が上限（`GRIP_STEER_GATE`）か
    :param cross: 経路からの横偏差の大きさ [m]
    """
    if sat:
        return int(t_ns), max(sat_cross if sat_ns else 0.0, cross)
    if sat_ns and (t_ns - sat_ns > _GRIP_SAT_HOLD_S * 1e9 or cross < _GRIP_SAT_CLEAR_M
                   or cross > sat_cross + _GRIP_SAT_GROW_M):
        return 0, sat_cross
    return sat_ns, sat_cross
_SAT_SLOW = 0.8
#: 車速がこれ未満になったら「発進」と見なし、次に経路の速度へ届くまでローンチコントロールを要求する [m/s]
_LAUNCH_ARM_SPEED = 0.3
#: 車速が経路の速度のこれだけ手前に届いたら発進は終わり [m/s]
_LAUNCH_DONE_GAP = 0.1

#: 地図と経路の刻み・広さ（狭い分離帯コースを想定）
MAP_RES = 0.025
MAP_SIZE_M = 16.0
MAP_MAX_RANGE = 8.0
OUT_OF_BOUNDS_WARN = 2000
PATH_STEP = 0.10
MAX_TRACK_WIDTH = 3.0

LAP_TURN_RATIO = 330.0 / 360.0
LAP_MIN_DIST = 3.0
LAP_NEAR_M = 0.8
LAP_YAW_DEG = 35.0
LAP_CONFIRM = 3
#: 最後の周回を検出してから地図を確定するまで、出発点を越えて走り足す。ループ拘束が
#: `LAP_OVERRUN_LOOPS` 本増えるか、`LAP_OVERRUN_MAX_M` 走ったら確定する。
#: ★ 周回の検出は出発点の約0.7m手前で成立し、1周目には照合先が出発直後の約2mしか無い。
#:   出発点が直線の通路だと照合が前後に曖昧で捨てられ、継ぎ目の拘束が0本のまま確定して
#:   出発点の壁が二重になった（magp2・explore_laps=1、sim.bench で RACE が壁に衝突）。
#:   出発点を越えてカーブまで走れば照合できる
LAP_OVERRUN_LOOPS = 3
LAP_OVERRUN_MAX_M = 6.0

#: `LOCATE`の候補の点数の式に入れる残差の物差し[m]（`locate_score`）
LOCATE_RMS_SCALE = 0.03
#: 頑健な尺度（`locate_score_robust`）の壁に乗った点の残差の物差し[m]
LOCATE_ROBUST_RMS_SCALE = 0.04
#: 頑健な尺度で採る候補の点数の下限。他車3台が周りに居ても真の姿勢は 0.7 前後（`--locate-cars 3`）
LOCATE_MIN_SCORE_ROBUST = 0.5
#: 探索範囲が絞れている（クリックのヒント・解除直前の位置）ときの下限。★ 実機の magp_a の地図では、
#: 走行中に一致度 0.99 で追跡できている真の姿勢でも、厳密点数は 0.27〜0.51・頑健点数は 0〜0.24
#: （当たり率 0.5〜0.7・壁を突き抜ける割合 0.11〜0.16）で、上の下限（0.5）では特定できなかった
#: （`surge_20261114_043625`）。同じ記録で間違った候補は 0.05 以下。範囲が絞れていれば、
#: 取り違えは範囲の中に限られ、2位との比（`LOCATE_SCORE_RATIO`）でも守られるので下げる
LOCATE_MIN_SCORE_HINTED = 0.12
LOCATE_MIN_SCORE_ROBUST_HINTED = 0.10
#: `LOCATE`の点数で、光路が地図の壁を突き抜けた点（地図と矛盾。他車では起きない）を、
#: 壁に乗った点の何倍で減点するか（`locate_score`）
LOCATE_CROSS_WEIGHT = 3.0
#: `LOCATE`で2位の点数が1位のこの割合以上なら「絞り込めていない」。通路状のコースで
#: 片端にだけ小さな違いがある場合、当たり率は真と反対側で数%しか違わないが、
#: 残差のRMSは桁で違う（真0.7cm・反対側6cm）。点数はその両方を掛ける
LOCATE_SCORE_RATIO = 0.7
#: `LOCATE`で採る候補の点数の下限。真の姿勢は他車が無ければ 0.85〜0.92 に出る一方
#: （`sim.slam_bench --locate`、実機相当の誤差、完全な地図）、探索が真の姿勢を候補に入れられなかった
#: ときの最良は 0.0〜0.6 だった。他車が周りに3台居ても真の姿勢は 0.7 前後（`--locate-cars 3`）。
#: 点数が低いのに当たり率（`min_score`）だけで採ると、誤った姿勢で走り出す。実機の地図は
#: シムより粗いので真の姿勢の点数はもう少し下がりうる（見つからないときはクリックのヒントで絞る）
LOCATE_MIN_SCORE = 0.5
#: `LOCATE`で仕上げて比べる候補の数。粗探索（0.2m・15°刻み）の順位は当てにならず、真の姿勢が
#: 8〜14位に来ることがあった（3つまでだと、真の姿勢を落として10m離れたそっくりの場所を自信満々で採った）。
#: 1周期に1候補ずつ仕上げる（停止中）ので、増やすほど探索が 0.1s ずつ延びる（12個で約1.2s）
LOCATE_CANDIDATES = 12


def locate_score(ref) -> float:
    """`Frontend.refine()`の結果の点数（大きいほどよい）。**全点が地図に合うことを求める厳密な尺度。**

    **全点に対する当たり率**（`inlier_all`、照合できなかった点は外れ扱い）に、
    残差のRMSで`exp(-(rms/LOCATE_RMS_SCALE)²/2)`を掛ける。`inlier`（照合できた点の中の割合）
    だけだと、点の大半が地図の外に落ちる誤った姿勢でも1に近く出るうえ、
    当たり判定（5cm）に収まる程度の違いは見えない。
    なお`inlier_all`は無傷の走査でも1にならない（壁の裏側に落ちた点や掠め角の点は
    未知のセルに落ちて照合できない）ので、絶対値ではなく候補どうしの比較に使う。
    **地図に無い他車が走査線を遮ると、真の姿勢でも潰れる**（`locate_score_robust`が補う）。
    """
    if ref is None or ref.used <= 0 or not math.isfinite(ref.rms):
        return 0.0
    return float(ref.inlier_all) * math.exp(-0.5 * (ref.rms / LOCATE_RMS_SCALE) ** 2)


def locate_score_robust(fit) -> float:
    """`LocateScorer.fit()`の結果の点数。**遮り物（他車）に強い尺度**（`slam2d/core/locscore.py`）。

    壁に乗った点の割合`hit`から、光路が壁を突き抜けた点の割合`cross`（地図と矛盾。他車では起きない）を
    `LOCATE_CROSS_WEIGHT`倍して引き、壁に乗った点の残差のRMSで`exp(-(rms/LOCATE_ROBUST_RMS_SCALE)²/2)`を掛ける。
    地図から外れた点を一切罰しない代わりに、厳密な尺度（`locate_score`）より鋭さが無い
    （他車が無い走査では、似た別の場所との差が縮む。`pick_locate`が使い分ける）。
    """
    if fit is None or fit.n <= 0 or not math.isfinite(fit.rms):
        return 0.0
    base = max(0.0, fit.hit - LOCATE_CROSS_WEIGHT * fit.cross)
    return float(base * math.exp(-0.5 * (fit.rms / LOCATE_ROBUST_RMS_SCALE) ** 2))


#: 全域の分枝限定法の角度を何周期に分けるか（Pi 1.5GHz で一括 140ms → 1 塊 中央 約 35ms・最大 約 80ms）
_LOCATE_CHUNKS = 8
#: 全域の候補の得点（尤度の平均）の下限。低いほど枝刈りが遅れ、最初の塊が Pi で 150ms を超えた。
#: 他車に遮られた真の姿勢でも 0.5 前後は出る
_LOCATE_MIN_SCORE_BB = 0.35
#: 分枝限定法の候補を 1 周期に仕上げる数（候補は 4cm・1° の精度なので仕上げの窓が狭く、Pi で 1 つ約 9ms）
_LOCATE_REFINE_PER_CYCLE = 4


class _GmLocalizer:
    """`globalmatch.MatchJob` を `GlobalLocalizer` と同じ使い方（`done`・`progress`・`step(pts)`・`candidates(k)`）にする。"""

    fine = True        #: 候補が細かい（仕上げの窓を狭く・1 周期に複数仕上げる）

    def __init__(self, job) -> None:
        self._job = job

    @property
    def done(self) -> bool:
        return self._job.done

    @property
    def progress(self) -> float:
        return self._job.progress

    def step(self, pts) -> bool:          # 点群は始めたときのもの（車は止まっている）
        return self._job.step()

    def candidates(self, k: int):
        return self._job.result()[:k]


#: 仕上げた候補どうしがこれより近ければ同じ姿勢とみなす（`pick_locate`）
_LOCATE_SAME_M = 0.25
_LOCATE_SAME_RAD = math.radians(10.0)


def pick_locate(scored: list, *, hinted: bool = False) -> tuple[object | None, str]:
    """仕上げた候補`[(厳密な点数, 頑健な点数, ref)]`から採る姿勢を決める。戻り値は`(ref, 断る理由)`。

    **全点が地図によく合う候補があれば（`LOCATE_MIN_SCORE`以上）従来どおり厳密な尺度で決める。**
    無いときは、他車などの遮り物で点数が潰れたとみなし、頑健な尺度で決める。どちらの尺度でも
    2位が1位の`LOCATE_SCORE_RATIO`以上なら「絞り込めていない」として断る。
    厳密な尺度で良い候補が無いのに頑健な尺度へ落ちるのは、厳密な尺度で**2位と競っている**ときではない
    （競っているときは断る）。
    `hinted`（探索範囲が絞れている）なら下限は `LOCATE_MIN_SCORE_HINTED` 系を使う。
    """
    min_strict = LOCATE_MIN_SCORE_HINTED if hinted else LOCATE_MIN_SCORE
    min_robust = LOCATE_MIN_SCORE_ROBUST_HINTED if hinted else LOCATE_MIN_SCORE_ROBUST
    if not scored:
        return None, "none"
    strict = sorted(scored, key=lambda t: -t[0])
    if strict[0][0] >= min_strict:
        order, k = strict, 0
    else:
        order, k = sorted(scored, key=lambda t: -t[1]), 1
        if order[0][1] < min_robust:
            return None, "low"
    # ★ 仕上げで同じ姿勢に収束した候補は 2 位として数えない（全域の分枝限定法は離れた候補を出すが、
    #   仕上げの窓の中で同じ峰へ登ると 1 位と並び、真の姿勢なのに「絞り込めない」で断っていた）
    b = getattr(order[0][2], "pose", None)

    def same(t) -> bool:
        q = getattr(t[2], "pose", None)
        if b is None or q is None:
            return False
        return (math.hypot(q.x - b.x, q.y - b.y) <= _LOCATE_SAME_M
                and abs(math.atan2(math.sin(q.yaw - b.yaw), math.cos(q.yaw - b.yaw))) <= _LOCATE_SAME_RAD)
    rest = [t for t in order[1:] if not same(t)]
    if rest and order[0][k] > 0 and rest[0][k] >= order[0][k] * LOCATE_SCORE_RATIO:
        return None, "ambiguous"
    return order[0][2], ""


def forward_traj(traj: np.ndarray, min_step: float = 0.02) -> np.ndarray:
    """軌跡 (N, 3) から、直前に残した点より**車の向きに前へ**進んだ点だけを残す。

    人のラジコンで地図を作ると、停止・その場の切り返し・後退が混ざる。そのまま
    中心線や道路グラフの「通ってよい向き」に使うと、折り返しで中心線がよじれ、
    後退の票で向きを逆に固定しかねない。後退してから前進し直した区間は、
    後退を始めた点を追い越すまで捨てられる（同じ道の重複も消える）。
    """
    if len(traj) < 2:
        return traj
    keep = [0]
    for i in range(1, len(traj)):
        px, py = traj[keep[-1], 0], traj[keep[-1], 1]
        x, y, yaw = traj[i]
        dx, dy = x - px, y - py
        if math.hypot(dx, dy) < min_step:
            continue
        if dx * math.cos(yaw) + dy * math.sin(yaw) <= 0.0:
            continue
        keep.append(i)
    return traj[keep]


def _heading_err(path: rl_mod.RaceLine, i: int, yaw: float) -> float:
    """経路の `i` 番目の接線と車の向きの差 [rad]（絶対値）。"""
    n = len(path)
    j = (i + 1) % n if path.closed else min(i + 1, n - 1)
    if j == i:
        i = max(0, i - 1)
    t = math.atan2(path.xy[j, 1] - path.xy[i, 1], path.xy[j, 0] - path.xy[i, 0])
    return abs((t - yaw + math.pi) % (2.0 * math.pi) - math.pi)


_MAP_EVERY = 10

#: 最小曲率の中心線へ引き戻す重み（`rl_mod.min_curvature_alpha` の `lam`）。0.02〜1.0 で
#: 見積もりラップが ±0.05s しか変わらない（toyota2）ので定数。壁との距離は `line_margin` で決める
LINE_LAM = 0.1
#: 「最適化 → 法線と幅を測り直す」の回数（`rl_mod.optimize` の `passes`）。2回で足り
#: （3回は往復して悪くなることがある）ので定数
LINE_PASSES = 2
#: 最小時間へ寄せる再重み付けの回数（`rl_mod.optimize` の `time_iters`）。1回で効果の大半が
#: 出て2回以上は変わらない（toyota2 の見積もり 14.08→13.23→13.24s）。同じ理由で定数
LINE_TIME_ITERS = 2
#: 見積もりのラップ時間を直接下げる仕上げ（`rl_mod.refine_time`）の評価回数の上限。
#: ワーカースレッドで回る。幅の巡回は最大4回で、1巡の縮みが 0.2% を切ったら終わる
#: （`rl_mod.REFINE_STOP`）ので、上限まで使うのは S 字の多いコースと長いコース（magp2・toyota2 は
#: 出発点2本とも上限まで使う）。評価は C 版（`nav/native.py`）で1回 Pi 約0.15ms
LINE_REFINE_EVALS = 15000

#: GUI の組（`ParamSpec.group`）。地図作成（Follow the Gap）と本番走行を分けて見せる
GROUP_EXPLORE = "地図作成（Follow the Gap）"
GROUP_LINE = "経路生成"
GROUP_SPEED = "本番走行: 速度"
GROUP_STEER = "本番走行: 舵"
GROUP_SAFETY = "本番走行: 安全"
GROUP_AVOID = "本番走行: 障害物の回避"
GROUP_GRIP = "本番走行: 路面の限界の学習"
#: 学習で上げた速度を反映しない、車の先の距離 [m] と時間 [s]（足元の目標速度を跳ばさない、`_grip_hold`）
_GRIP_AHEAD_M = 1.5
_GRIP_AHEAD_S = 0.6
#: 学習した値を地図の横へ保存する間隔 [s]
_GRIP_SAVE_S = 10.0
#: 別の線へ乗り換えてから、学習を止めておく時間 [s]
_GRIP_SWITCH_QUIET_S = 1.5

#: 速度プロファイルを決める設定（変わったら `_retime` で作り直す）
SPEED_KEYS = ("v_max", "v_min", "lat_max", "accel_max", "brake_max")
#: 走行中に学習しない（`grip_learn` = 0）ときに、同定した限界の何割を使うか（横・加速・減速）。
#: 学習しないと、同定値が路面を表していなくても気づけないので、余裕を残す。学習するときは
#: 学習した値をそのまま使う（`nav/grip.py`）。以前の設定項目 `lat_use`・`accel_use`・`brake_use` の既定値
FIXED_LAT_USE = 0.9
FIXED_ACCEL_USE = 0.95
FIXED_BRAKE_USE = 0.9
#: ラインの形を決める設定（変わったら引き直す）。ラインは見積もりのラップ時間を最小にするので、
#: 速度の設定も形に効く
LINE_KEYS = ("line_margin", "line_margin_out", "kappa_track") + SPEED_KEYS
#: 走行中に解除されたとき、経路に沿って止める減速度 = 走りの減速の上限 × これ（`release_stop_decel`）。
#: 学習した減速は周回中にコーナーの手前で使っている値なので、少し残して確実に経路に付いて行かせる
RELEASE_DECEL_USE = 0.7
#: 自動運転中に送る目標車速のランプ = 走りの上限（加速・減速の大きい方）× これ（`Slam2dRaceLine._ramp`）
_RAMP_MARGIN = 1.1


def line_key(p: dict[str, float]) -> tuple:
    return tuple(float(p[k]) for k in LINE_KEYS)


def kappa_limit(p: dict[str, float], vehicle, a_lat=None, k_us: float = 0.0) -> float:
    """経路に許す曲率の上限 [1/m] = その半径を曲がる速さで車が出せる曲率 − 追従の余裕 `kappa_track`。

    出せる曲率は、舵を上限まで切ったときの `kappa_max`（同定した舵の効き、低速）をアンダーステアで割り引いた
    `kappa_max·L/(L + K·v²)`（`nav/understeer.py`）。v はその半径を横の上限 `a_lat` で曲がる速さ
    `√(a_lat/κ)`（`v_max` まで）で、κ と互いに決まるので数回の反復で解く。
    2026-11-06 `surge_20261106_024246`: 舵を上限まで切ったときの実測の曲率は 1.2〜1.5m/s で 2.20、1.5〜1.8m/s で 2.09
    （この式で K=2e-3 なら 2.14・2.09）。

    ★ 余裕は割合ではなく**曲率の量**で取る。追従がずれを直すのに使う曲率は、曲がりの強さに依らず同じくらいだった
    （同じ記録の、舵が張り付いていない区間の「指令の曲率 − ラインの曲率」の内向き p95 が 0.37〜0.38 1/m）。
    以前の「限界 × 0.9」は限界 2.14 に対して 0.21 しか残さず、ヘアピンでは 0.11〜0.15（K のぶん）しか残っていなかった。
    外へ 9〜16cm ずれたまま舵が上限に張り付き（RACE の 8%）、ずれを直せなかった。

    :param a_lat: 横の上限 [m/s²]（経路の点ごとの配列なら最大）。`None` なら `limits` の値（同定値 × 使う割合）
    :param k_us: アンダーステア勾配 K [rad/(m/s²)]（学習値。負＝オーバーステアは割り増ししない）
    """
    track = float(p.get("kappa_track", KAPPA_TRACK))
    a = limits(p, vehicle).a_lat if a_lat is None else float(np.max(a_lat))
    L = vehicle.wheelbase
    k_us = max(0.0, float(k_us))
    v2_max = float(p.get("v_max", 6.0)) ** 2
    k = vehicle.kappa_max - track
    for _ in range(4):
        v2 = min(a / max(k, 1e-3), v2_max)
        k = vehicle.kappa_max * L / (L + k_us * v2) - track
    # 余裕が限界の半分を超える設定でも、線が引けなくならないようにする
    return max(k, 0.5 * vehicle.kappa_max)


#: 追従の余裕の既定値 [1/m]（`kappa_limit`、パラメータ `kappa_track`）
KAPPA_TRACK = 0.4


def lock_speed_cap(path: rl_mod.RaceLine, v: np.ndarray, p: dict[str, float], vehicle,
                   a_lock: float | None, k_us: float = 0.0) -> np.ndarray | None:
    """舵が上限になる所の速度の上限 [m/s]（点ごと、上限の無い点は inf。どこも効かなければ `None`）。

    ★ 追従の余裕 `kappa_track` を**舵角ではなく横の力で**取る。舵を上限まで切った所では、前輪が横に滑り始めると
    舵を切り足しても曲がらず、曲率は `a_lock / v²` で頭打ちになる（`nav/understeer.py`。K の式は表せない）。
    2026-11-06 `surge_20261106_123306`: 道幅で曲率 1.79 までしか開けないヘアピンで、横の学習値が 3.48 → 5.54 に
    上がると速さが 1.4 → 1.9m/s になり、舵が上限のまま外へ −10 → −38cm ずれて 3 回壁に当たった
    （舵が上限で出た横加速度 `a_lock` ≈ 4.8m/s²、K の式は約 2.0 曲がれると見ていた）。

    「線の曲率＋追従の余裕」が、その速さで舵の上限が出せる曲率（K の式、`kappa_limit` と同じ）を超える点
    ＝外へずれたら舵が上限に張り付く点だけ、`v ≤ √(a_lock / (κ + kappa_track))` に抑える。それ以外の点は
    舵を切り足せば曲がるので抑えない（全点に掛けると、横の学習値で a_y 5〜7 を余裕を持って走れていた速いコーナーまで
    遅くなる）。

    :param v: 今の速度プロファイル（どの点が舵の上限に掛かるかを決める速さ）
    :param a_lock: 舵の上限で出せる横加速度 [m/s²]（学習値。`None` なら抑えない）
    """
    if a_lock is None or a_lock <= 0.0 or len(path) < 3:
        return None
    track = float(p.get("kappa_track", KAPPA_TRACK))
    need = np.abs(rl_mod.speed_kappa(path.xy, path.closed)) + track
    v = np.asarray(v, dtype=np.float64)
    L = vehicle.wheelbase
    k_lin = vehicle.kappa_max * L / (L + max(0.0, float(k_us)) * v * v)
    cap = np.sqrt(a_lock / need)
    tight = (need > k_lin) & (cap < v)
    if not tight.any():
        return None
    out = np.full(len(v), np.inf)
    out[tight] = cap[tight]
    return out

#: LiDAR の 1 周の時間 [s]（LD06 は 10Hz。障害物は最悪この時間だけ遅れて見える）
SCAN_PERIOD_S = 0.1


class Limits(NamedTuple):
    """走りの上限（`limits`）。走行中に学習した値か、同定値（`config/vehicle.toml`）× `FIXED_*_USE`。"""

    a_lat: float                           #: 横加速度 [m/s²]
    a_accel: float                         #: 加速度 [m/s²]
    a_brake: float                         #: 減速度 [m/s²]（速度指令を下げて出す。`brake` ではない）
    #: 障害物・停止点に対して、気づいてから減速が効き始めるまでの空走時間 [s]
    react_s: float


def limits(p: dict[str, float], vehicle, learned: tuple[float, float, float] | None = None) -> Limits:
    """走りの上限を出す。

    :param learned: 走行中に学習した `(横, 加速, 減速)` [m/s²]（`nav/grip.py`）。`None` なら同定値
        （`mu`・`drive_accel_m_s2`・`speed_decel_m_s2`）× `FIXED_*_USE`。人が決める「使う割合」は無い

    空走時間は、点群の周期（最悪そのぶん遅れて見える）＋指令が STM32 に届くまで（同定の
    `control_latency_s`）＋減速が立ち上がるまで（速度PIの時定数の半分）。
    """
    react = SCAN_PERIOD_S + cmd_latency(vehicle) + 0.5 * vehicle.speed_loop_tau_s
    if learned is not None:
        return Limits(a_lat=learned[0], a_accel=learned[1], a_brake=learned[2], react_s=react)
    fixed = fixed_defaults(vehicle)
    return Limits(
        a_lat=_manual(p, "lat_max", fixed[0], 0),
        a_accel=_manual(p, "accel_max", fixed[1], 1),
        a_brake=_manual(p, "brake_max", fixed[2], 2),
        react_s=react)


def fixed_defaults(vehicle) -> tuple[float, float, float]:
    """学習しないときの `(横, 加速, 減速)` の既定 [m/s²] = 同定値 × `FIXED_*_USE`（GUI の項目の既定値）。"""
    return (FIXED_LAT_USE * vehicle.a_lat_max,
            FIXED_ACCEL_USE * vehicle.a_accel_max,
            FIXED_BRAKE_USE * vehicle.a_decel_max)


def _manual(p: dict[str, float], key: str, fallback: float, i: int) -> float:
    """手で決めた上限。無い・既定値のまま（GUI で動かしていない）なら、この車の同定値から出した `fallback`
    （既定値は読み込んだ時点の `config/vehicle.toml` から作るので、シムやテストの別の車では同定値の方が正しい）。"""
    v = p.get(key)
    if v is None or v <= 0.0 or abs(float(v) - _FIXED_DEFAULTS[i]) < 1e-9:
        return fallback
    return float(v)


def fixed_grip(p: dict[str, float], vehicle) -> float:
    """学習しないときの摩擦円の半径 [m/s²]。同定値と、手で決めた横の上限を「限界の `FIXED_LAT_USE`」と
    読んだ値の大きい方（横の上限を同定値より上げたのに、摩擦円が同定値のままだと前後に使える力が 0 になる）。"""
    return max(vehicle.a_lat_max, limits(p, vehicle).a_lat / FIXED_LAT_USE)


def wall_margins(p: dict[str, float]) -> tuple[float, float]:
    """壁からの余裕 `(カーブの内側, 外側)` [m]（`line_margin`・`line_margin_out`。外側が無ければ内側と同じ）。"""
    m_in = float(p.get("line_margin", _LINE_MARGIN_DEFAULT))
    return m_in, float(p.get("line_margin_out", m_in))


def cmd_latency(vehicle) -> float:
    """指令を決めてから STM32 が受理するまでの遅れ [s]（同定の遅延試験の値。未同定なら 0.02）。"""
    return vehicle.control_latency_s if vehicle.control_latency_s > 1e-4 else 0.02


def speed_key(p: dict[str, float]) -> tuple:
    return tuple(float(p[k]) for k in SPEED_KEYS)


def speed_kwargs(p: dict[str, float], vehicle, grip=None) -> dict:
    """`rl_mod.retime` / `optimize` へ渡す速度の設定。

    :param grip: 走行中に学習した値（`nav/grip.py`）の dict: `a_lat`（求める横加速度）・`a_grip`
        （横の限界＝摩擦円の半径）・`a_accel`・`a_brake` [m/s²]。横の 2 つは経路の点ごとの配列でもよい。
        `None` なら同定値 × `FIXED_*_USE`（`limits`）
    """
    if grip is not None:
        return dict(v_max=p["v_max"], v_min=p["v_min"], **grip)
    lim = limits(p, vehicle)
    return dict(v_max=p["v_max"], v_min=p["v_min"], a_lat=lim.a_lat,
                a_accel=lim.a_accel, a_brake=lim.a_brake,
                # 摩擦円は余裕を掛けた値ではなく車の限界で引く（横を 9 割使っていても、頂点で
                # 前後に使える力が 0 になるわけではない）
                a_grip=fixed_grip(p, vehicle))


def auto_ramp(vehicle, lim: Limits) -> float:
    """自動運転中に送る目標車速のランプ [m/s²]（`Slam2dRaceLine._ramp`）。走りの上限の大きい方 × `_RAMP_MARGIN`、
    ランプの天井 `[safety] cmd_accel_limit_m_s2` まで。fwsim の車速指令の制動の試験もこの値で回す。"""
    return min(vehicle.speed_ramp_max_m_s2, _RAMP_MARGIN * max(lim.a_accel, lim.a_brake))


def _room_cap(cmd: tuple[float, float], v_now: float, a_room: float) -> tuple[float, float]:
    """`speedctl.ref_command` の `(目標速度, ランプ)` の、**加速の**ランプを、今の横の使い具合で前へ使える加速度
    `a_room`（学習した包絡、`Slam2dRaceLine._speed_cmd`）で頭打ちにする。減速のランプはそのまま。

    STM32 はランプの傾きで目標車速を動かし、その傾きに要るトルクを先に足す（★v0.21）ので、ランプが車の前後の
    加速度になる。`ref_command` は計画からの遅れを詰める項（|v_ref − v|/catch_s）を足すので、頭打ちが無いと
    横を使い切っている所でも包絡を超えて加速した。2026-11-06 `surge_20261106_024246` のヘアピン出口では、
    リアが出た瞬間に 2.3〜3.2m/s² を送っていた（fwsim `corner_exit_flick`: ランプ 3.06 → 1.5 でヨーの超過 0.97 → 0.26rad/s。
    スリップ率を見る TC では、横を使い切りかけた後輪はスリップ率 0.02〜0.05 で横が抜けるので守れない）。
    下限は `speedctl.REF_ACCEL_MIN`（0 は STM32 で「指定なし」になる）。"""
    v_ref, ramp = cmd
    if v_ref > v_now:
        ramp = min(ramp, max(speedctl.REF_ACCEL_MIN, a_room))
    return v_ref, ramp


#: 仕上げを始める出発点の数（`rl_mod.optimize` の `refine_starts`）。1 だと出発点の中心線の
#: わずかな違いで別の線に止まることがある（toyota2 の地図で見積もりが 6 通り中 1 通りだけ +7%）。
#: 2 でばらつきが 7.0→2.0%・1.3→0.2%（実機の地図）、3 にしても変わらない。時間は 2 倍
LINE_REFINE_STARTS = 2


#: 道幅と車体の検査は未知を通れる所として扱うので、壁の切れ目の先が未観測だと余裕を過大に測りうる
#: （`RaceLine.unknown_short`）。線は変えず、知らせるだけ
UNKNOWN_SHORT_NOTE = ("★壁の切れ目の先が未観測の所で、未知を壁とみなすと車体の余裕が足りない"
                      "（地図の壁の穴を走って埋めると直る）。")


def line_kwargs(p: dict[str, float], vehicle, refine: bool = True, grip: dict | None = None,
                parallel: bool = False, k_us: float = 0.0) -> dict:
    """`rl_mod.optimize` へ渡す経路と速度の設定（BUILD と地図の読み込みで共通）。

    :param grip: 走行中に学習した全体の値（`speed_kwargs` の `grip`、スカラー）。ラインは見積もりの
        ラップ時間を最小にするので、路面の限界が同定値と違えば線の形も変わる

    :param refine: False なら見積もりラップの仕上げをしない（Pi で 1 秒未満で引ける「まず走れる線」）。
        仕上げ込みは Pi で数秒（magp2 で約3〜5秒）かかるので、**先に仕上げなしの線で走り出し、裏で仕上げて
        できたら差し替える**（`Slam2dRaceLine._adopt_line`、`Slam2dRoute._poll`）
    :param parallel: 仕上げの出発点を2プロセスで同時に回す（`rl_mod.optimize` の `refine_parallel`）。
        止まっている間だけ（`Slam2dRaceLine._may_parallel`）。走行中は plan() の周期にコアを残す
    :param k_us: アンダーステア勾配 K（学習値。曲率の上限 `kappa_limit` に入れる）
    """
    m_in, m_out = wall_margins(p)
    return dict(half_width=vehicle.half_width, margin=m_in, margin_out=m_out, lam=LINE_LAM,
                passes=LINE_PASSES, max_width=MAX_TRACK_WIDTH,
                # コーナーで車体の角が経路の外へ張り出すぶんを余裕に足す
                # （`nav/raceline.body_allowance`）
                front_overhang=vehicle.front_overhang, rear_overhang=vehicle.rear_overhang,
                # 薄い壁の先端を車体がかすめないか、外形で確かめる（`rl_mod._BodyCheck`）
                footprint=vehicle.footprint or None,
                time_iters=LINE_TIME_ITERS,
                kappa_max=kappa_limit(p, vehicle, None if grip is None else grip.get("a_lat"), k_us),
                refine_evals=LINE_REFINE_EVALS if refine else 0,
                refine_starts=LINE_REFINE_STARTS, refine_parallel=parallel,
                **speed_kwargs(p, vehicle, grip))


def _optimize_line(trinary: np.ndarray, resolution: float, origin: tuple[float, float],
                   cl: cl_mod.Centerline | np.ndarray, p: dict[str, float],
                   vehicle, refine: bool = True, grip: dict | None = None,
                   parallel: bool = False, k_us: float = 0.0) -> rl_mod.RaceLine:
    """レーシングラインを引く（**ワーカースレッドで走る**。地図の写しだけを触る）。

    `cl` が中心線でなく点列なら、保存済み地図の中心線として測り直してから引く。
    ★ 最小時間への寄せと車体外形の検査で、Pi では数百ms〜1s かかる。`plan()` の中で
    回すと指令が途切れる（`cmd_deadman_ms` 150ms）。
    """
    grid = occgrid_from_trinary(trinary, resolution=resolution, origin=origin, seq=0)
    if not isinstance(cl, cl_mod.Centerline):
        cl = cl_mod.build(grid, cl, step=PATH_STEP, max_width=MAX_TRACK_WIDTH)
    return rl_mod.optimize(grid, cl, **line_kwargs(p, vehicle, refine, grip, parallel, k_us))


def pursuit_config(p: dict[str, float], vehicle) -> PursuitConfig:
    return PursuitConfig(
        wheelbase=vehicle.wheelbase, max_steer=vehicle.max_steer,
        lookahead_k=p["look_k"], lookahead_min=p["look_min"], delay_s=steer_delay(p, vehicle),
        speed_preview_s=p["speed_preview"], ff_gain=p["steer_ff"],
        steer_map=vehicle.steer_map)


def steer_delay(p: dict[str, float], vehicle) -> float:
    """舵の遅延補償の時間 [s] = 同定した舵・ヨーの遅れ ＋ 指令が届くまで ＋ 手の補正 `delay_trim`。

    追従に使う姿勢は車速とジャイロで「今」へ進めてある（`Slam2dNav.pose_now`）ので、
    姿勢の古さの手当ては要らず、指令を出してから曲率に効くまでの遅れだけを見込む。
    """
    return max(0.0, vehicle.steer_delay_s + cmd_latency(vehicle) + p["delay_trim"])


def mpc_config(p: dict[str, float], vehicle) -> MPCConfig:
    """遅延補償は Pure Pursuit と同じ `steer_delay`（どちらも「今」へ進めた姿勢を使うので、見込む遅れは同じ）。"""
    return MPCConfig(
        wheelbase=vehicle.wheelbase, max_steer=vehicle.max_steer,
        steer_rate=steer_rate_for(vehicle.cmd_steer_rate_limit_rad_s),
        horizon=int(p["mpc_horizon"]), dt=p["mpc_dt"], delay_s=steer_delay(p, vehicle),
        q_y=p["mpc_q_y"], q_psi=p["mpc_q_psi"], r_d=p["mpc_r_d"],
        steer_map=vehicle.steer_map, servo_gain=vehicle.steer_servo_gain,
        speed_preview_s=p["speed_preview"])


# ── 重い計算（ライン・道路グラフ）を回す別プロセス ──
#
# ★ ワーカーはスレッドではなく**別プロセス**。ライン生成は Python のループと numpy の長い1回の
#   呼び出し（距離場など）でできていて、その間 GIL を離さない。スレッドだと `plan()` が待たされ、
#   Mac の sim.bench でも 1 周期の最大が 74ms → 140〜170ms に伸びた。デッドマンは 150ms で、
#   Pi は 2〜3 倍遅い。別プロセスなら GIL を共有しないので `plan()` は止まらない（Pi 5 は 4 コア）。
#   - 起動は `spawn`（`fork` は ZeroMQ のソケットやスレッドを持ったまま複製してしまう）
#   - 子は優先度を下げる（計画と SLAM のコアを奪わない）
#   - プロセスを作れない環境ではスレッドに落ちる（走れないよりは遅い方がよい）
#   - planner ごとに作らず使い回す（起動に約 1 秒かかる。同時に走る planner は 1 つ）
#   - 仕上げの計算（ライン・道路グラフ。数秒〜十数秒）と、**急ぎの計算**（障害物を避ける線の
#     引き直し・停止経路。数十〜数百ms）は別のワーカーに分ける。1本だと急ぎが仕上げの後ろに
#     並び、止まれる速度まで減速しながら待つ羽目になる（`submit_job(urgent=True)`）
_WORKERS: dict[bool, Executor] = {}
_WORKER_IS_PROCESS = False


def _worker_init() -> None:
    try:
        os.nice(5)
    except OSError:
        pass


def _shutdown_worker(urgent: bool | None = None) -> None:
    for k in ([urgent] if urgent is not None else list(_WORKERS)):
        w = _WORKERS.pop(k, None)
        if w is not None:
            w.shutdown(wait=False, cancel_futures=True)


def kill_worker(urgent: bool) -> None:
    """ワーカーを走っている計算ごと止める（次に投げたときに作り直す）。

    `Future.cancel()` は始まっていない計算しか取り消せない。走っている計算を捨てただけだとワーカーは
    それを最後まで回し続け、次に投げた計算がその後ろに並ぶ（実機で地図を読み直すたびに、経路が
    できるまで 36〜48 秒待った。`surge_20261031_062217`）。
    """
    w = _WORKERS.pop(urgent, None)
    if w is None:
        return
    # ★ 公開の API でプロセスを止める口は 3.14 の `terminate_workers` まで無い
    procs = list((getattr(w, "_processes", None) or {}).values())
    w.shutdown(wait=False, cancel_futures=True)
    for pr in procs:
        try:
            pr.terminate()
        except Exception:                           # noqa: BLE001  既に終わっている
            pass


def worker_pool(urgent: bool = False) -> Executor:
    """重い計算を投げる先（仕上げ用と急ぎ用に1つずつを使い回す。上のコメント）。"""
    global _WORKER_IS_PROCESS
    if urgent not in _WORKERS:
        try:
            if os.environ.get("SURGE_LINE_WORKER", "process") != "process":
                raise OSError("SURGE_LINE_WORKER でスレッドを指定")
            _WORKERS[urgent] = ProcessPoolExecutor(
                max_workers=1, mp_context=multiprocessing.get_context("spawn"),
                initializer=_worker_init)
            _WORKER_IS_PROCESS = True
        except (OSError, ValueError, ImportError) as e:
            print(f"# ライン生成を別プロセスで回せない（{e}）。スレッドで回す——計算中は plan() が"
                  "待たされる", file=sys.stderr, flush=True)
            _WORKERS[urgent] = ThreadPoolExecutor(max_workers=1, thread_name_prefix="line")
            _WORKER_IS_PROCESS = False
        atexit.register(_shutdown_worker)
    return _WORKERS[urgent]


def submit_job(fn, *args, urgent: bool = False, **kwargs):
    """`fn(*args)` を別プロセスへ投げて `Future` を返す。プロセスが落ちていたら作り直して投げ直す。

    `urgent=True` は急ぎの計算（走行中に結果を待っている）用で、仕上げの計算とは別のワーカーで回す。
    """
    try:
        return worker_pool(urgent).submit(fn, *args, **kwargs)
    except Exception:                               # noqa: BLE001  BrokenProcessPool など
        _shutdown_worker(urgent)
        return worker_pool(urgent).submit(fn, *args, **kwargs)


#: 自己位置のヒント（地図のクリック）を有効とみなす時間 [s]
_LOC_HINT_TTL_S = 120.0
#: 走行中に自己位置を信用できなくなり、止まったまま（`_STILL_SPEED`未満）これだけ続いたら、
#: 今の推定姿勢を種に`LOCATE`（全域探索）へ戻る。凍結地図の上の追跡は予測の周りの±0.4m・±15°
#: しか探さないので、それより外へずれると追跡のままでは戻れない
LOST_RELOCATE_S = 1.0
#: 自己位置の見張り（`_watch_pose`）: 疑わしくなくても全域の探索で照らし合わせる間隔 [s]
_WD_PERIOD_S = 5.0
#: 見張りの全域探索を何周期に分けるか（走行中は計画の時間に足されるので LOCATE より細かく。Pi で 1 塊 約 25ms）
_WD_CHUNKS = 12
#: 外した点（地図に無い物・壁の向こう）の割合がこれを超えたら疑わしい（誤った姿勢に貼り付くと増える）
_WD_DROPPED = 0.35
#: 全域の最良に乗り換える条件: 今の姿勢の得点が最良のこの割合未満・最良の得点がこれ以上・2 位（別の場所）が
#: 最良のこの割合未満（曖昧なら乗り換えない）
_WD_SWITCH_RATIO = 0.75
_WD_MIN_SCORE = 0.6
_WD_UNIQUE_RATIO = 0.85
#: 有効な点がこれ未満の点群は「何も見えていない」（持ち上げられた・覆われた）。その後の見失いは推測航法で続けない
_BLANK_POINTS = 60
#: 車体の傾き（`pitch`・`roll`、重力で補正済み）がこれを超えて `_TILT_CYCLES` 周期続いたら、持ち上げられた疑い。
#: 坂道ショートカット（②）より大きく、でこぼこ道（⑦）の一瞬の傾きは拾わない
_TILT_RAD = math.radians(20.0)
_TILT_CYCLES = 3
#: 走行の途中で見失い、候補が絞れない（似た場所が複数）とき、反応型（FTG）で這う距離 [m] と速さ [m/s]。
#: 見える物が変わると候補が分かれる。決勝では人がクリックで教えられない
_CRAWL_M = 0.6
_CRAWL_SPEED = 0.4
#: 地図の確定（ループ閉じ）で、1周期に焼き直すキーフレームの数（1個約5ms、Pi 5）
FREEZE_CHUNK = 8
_STILL_SPEED = 0.1
#: `LOCATE`の探索中に車が動いていたら探索をやり直す（候補は周期ごとの点群で1つずつ仕上げる
#: ので、動くと候補ごとに別の場所で仕上げて、古い姿勢を採ってしまう）
_LOCATE_MOVE_SPEED = 0.05
_LOCATE_MOVE_YAW_RATE = 0.05
#: 動いたと確定するまでに必要な連続周期数。クリック直後の微動（人が車に触れた・揺れ）で毎回 0% に
#: 戻らないよう、これ未満の間は探索を進めず待つだけにする（候補は動いた点群で仕上げない）
_LOCATE_MOVE_CYCLES = 3
#: クリックのヒントで絞り込む半径 [m]。クリックは真の位置から外れやすいので、失敗したら次の段へ広げ、
#: 最後はヒント無し（全域）へ落とす。最初の段は `LocalizeConfig.hint_radius`（0.4m）と同じ
_LOC_HINT_RADII = (0.4, 0.8, 1.2)
#: 同じ点の再クリックとみなす距離 [m]（探索を捨てない）
_LOC_HINT_SAME_M = 0.15
#: 解除後に止まるまでに転がる距離の見積もりに使う減速度 [m/s²]（実測は 2.1 前後。小さめに取って広く探す）
_DISENGAGE_DECEL = 1.5
#: 解く直前の姿勢での照合（`_locate_at_pose`）が、その姿勢からこれ以上動いた答えを返したら採らない（別の所へ
#: 吸い込まれた。種からの探索に任せる）[m]・[rad]。止まっている車を人が少し動かした程度は受ける
_LOCATE_POSE_TOL_M = 0.3
_LOCATE_POSE_TOL_RAD = 0.35


#: 手で決める限界（`lat_max`・`accel_max`・`brake_max`）の既定値。読み込んだ時点の `config/vehicle.toml` の同定値から
#: 決める（GUI の既定値は宣言に要るので、クラスを作る前に 1 回だけ読む）
_FIXED_DEFAULTS = fixed_defaults(Vehicle.load())


def _advanced(o: obs_mod.Obstacle, dt: float) -> obs_mod.Obstacle:
    """動く物（`vx, vy` が 0 でない）を `dt` 秒ぶん進めた位置。止まっている物はそのまま。"""
    if not (o.vx or o.vy):
        return o
    dx, dy = o.vx * dt, o.vy * dt
    pts = None if o.pts is None else o.pts + np.array([dx, dy])
    return o._replace(x=o.x + dx, y=o.y + dy, pts=pts)


class Slam2dRaceLine(Planner):
    id = "slam2d_raceline"
    #: GUI のモード選択には出さない（分岐のないコースも `slam2d_route` の自動経路で走れる。こちらは
    #: `slam2d_route` の土台と `sim.bench` 用に残してある）
    listed = False
    name = "レーシングライン(slam2d)"
    description = "slam2d(車体非依存の汎用SLAM)で地図を作り、アウトインアウトの経路で周回する"
    #: GUI が地図パネル・地図ライブラリを出す planner（`registry.catalog`）
    map_ui = True

    params = (
        ParamSpec(group=GROUP_EXPLORE, key="explore_laps", label="地図を作る周回数", min=1, max=4, step=1,
                  default=2, unit="周",
                  note="★1周だと動く物が地図から消えない。2周が既定"),
        ParamSpec(group=GROUP_EXPLORE, key="explore_speed", label="地図作成中の速度", min=0.1, max=1.5,
                  default=0.45, step=0.05, unit="m/s",
                  note="この段は Follow the Gap で走る。速いと点群が歪んで地図が荒れる"),
        ParamSpec(group=GROUP_EXPLORE, key="explore_gap_min", hidden=True, label="通れると見なす距離", min=0.2, max=3.0,
                  default=0.6, step=0.05, unit="m",
                  note="★この距離以上が続く方向を「隙間」と数える。**道幅の半分より"
                       "小さくすること**"),
        ParamSpec(group=GROUP_EXPLORE, key="explore_bubble", hidden=True, label="安全バブル半径", min=0.05, max=0.6,
                  default=0.12, step=0.01, unit="m",
                  note="最近傍の周りを侵入禁止にする半径。**車線の半幅より小さく**"),

        ParamSpec(group=GROUP_EXPLORE, key="wall_weight", hidden=True, label="壁の残りやすさ", min=2.0, max=16.0,
                  default=WALL_HIT_WEIGHT, step=1.0,
                  note="壁 = 当たり×この値 ≧ 素通り。**地図の壁が点線になる・経路が壁を抜けるなら上げる**"
                       "（作っている地図にその場で効く）。上げるほど壁が太り道が狭くなる。"
                       "★地図を確定した後と、保存済みの地図には効かない（作り直す）"),

        ParamSpec(group=GROUP_LINE, key="line_margin", label="壁からの余裕（カーブの内側）", min=0.0, max=0.4,
                  default=_LINE_MARGIN_DEFAULT, step=0.01, unit="m",
                  note="車体半幅に足す安全代。地図の誤差・局在化の誤差・追従の誤差をここで飲む。"
                       "車体外形と地図の壁の距離もこれ以上に保つ。★3m/sでは追従が±10cm振れ、"
                       "0.05では広いオーバル（normal）で衝突した。0.08で0回"),

        ParamSpec(group=GROUP_LINE, key="line_margin_out", label="壁からの余裕（カーブの外側）", min=0.0, max=0.4,
                  default=_LINE_MARGIN_DEFAULT, step=0.01, unit="m",
                  note="カーブの外側の壁に取る余裕（`nav/raceline.side_margins`）。出口で外へ膨らむなら上げる。"
                       "直線は内側・外側の小さい方なので、狭い近道は通れなくならない（カーブの出口から 1m は外側を続ける）。"
                       "★外側を上げるとカーブで使える幅が減り、急なカーブの半径が小さくなりうる。"
                       "経路から外れたときに減速するしきい値も、ずれた側の余裕の 0.8 倍"),

        ParamSpec(group=GROUP_LINE, key="kappa_track", hidden=True, label="追従の余裕（曲率）", min=0.0, max=1.0,
                  default=KAPPA_TRACK, step=0.05, unit="1/m",
                  note="★経路に許す曲率 = その半径を曲がる速さで車が出せる曲率（同定した舵の効き、"
                       "アンダーステアで割り引く）− この値。追従がずれを直す舵をこのぶん残す。"
                       "0.4 は実機の記録で追従が使った修正の曲率（内向き p95 0.37〜0.38）から。"
                       "道幅が足りず開けない所は、いちばん緩い線になり、走行中の表示に『舵の余裕が足りない区間』と出る"),
        ParamSpec(group=GROUP_SPEED, key="v_max", label="最高速度", min=0.2, max=6.0, default=2.0,
                  step=0.05, unit="m/s",
                  note="★io_node の --max-speed を超えても Pi 側で切り捨てられるだけ。"
                       "★上限は STM32 の速度上限（6m/s）に合わせてある。4.6m/s より上は実機で未検証（5m/s 超は逆起電力で加速が落ちる）"
                       "（2026-11-02 の記録で 4.06m/s まで。4m/s でも電流は指令どおり出ており、巡航のトルクは"
                       "上限の約15%）。長い直線の無いコースでは上げても縮まない。"
                       "★約4.3m/s より上は、後輪 MD をトルクモードの過速度のしきい値 270 rad/s の版"
                       "（BLDC/ProgramV4 の OVERSPEED_DIRECT_IQ_RAD_S）に書き換えてから。古い版は後輪の周速 5.4m/s"
                       "（180 rad/s）が 50ms 続くと止まってラッチする（空転込みで後輪は車速の 1.25 倍前後まで回る）"),
        ParamSpec(group=GROUP_SPEED, key="v_min", label="最低速度", min=0.1, max=1.0, default=0.35,
                  step=0.05, unit="m/s", note="いちばんきついコーナーでもこれ以下にしない"),
        ParamSpec(group=GROUP_SPEED, key="speed_ff", hidden=True, label="速度指令の前倒し", min=0, max=1, step=1,
                  default=1, unit="",
                  note="★1で、STM32 の速度PIの遅れ（同定値から約0.16s）を見込んで目標速度を前倒しする"
                       "（`nav/speedctl.py`）。0 だと経路の速度をそのまま送り、コーナーへ 0.3〜0.5m/s"
                       "速く入る（『速度の先読み』だけが効く）"),
        ParamSpec(group=GROUP_SPEED, key="speed_fb", hidden=True, label="速度のずれの戻し", min=0.0, max=2.0,
                  default=1.0, step=0.1, unit="",
                  note="車速が経路の速度から外れたぶんを、この倍率で目標へ足し戻す（前倒しが 1 のとき）"),

        ParamSpec(group=GROUP_SPEED, key="launch", kind="bool", label="ローンチコントロール", min=0, max=1, step=1,
                  default=0, unit="",
                  note="★1で、発進（止まってから経路の速度に届くまで）を STM32 のローンチコントロールで行う"
                       "（目標速度のランプと速度PIを迂回し、全開＋TCで経路の速度まで加速。PIの立ち上がり"
                       "ぶん約0.2秒早い）。経路に乗っていて、前が空いていて、舵がほぼ真っすぐのときだけ"
                       "要求する。既定は 0（速度PIで発進）——今は手動操作でだけ使う方針（2026-10-10）"),

        ParamSpec(group=GROUP_STEER, key="ctrl_mode", kind="choice", choices=("Pure Pursuit", "MPC"), label="追従方式", min=0, max=1,
                  step=1, default=0, unit="",
                  note="★1で舵をMPC（経路座標の線形化自転車モデル＋舵レート制約、`nav/mpc.py`）で決める。"
                       "速度は経路のプロファイルのまま。既定は0（Pure Pursuit）。MPCは実機で検証済み"),
        ParamSpec(group=GROUP_STEER, key="mpc_horizon", hidden=True, label="MPC 予測ステップ数", min=5, max=40, step=1,
                  default=20, unit="",
                  note="予測区間 = ステップ数×刻み。長いほど先のコーナーに備えるが重い"),
        ParamSpec(group=GROUP_STEER, key="mpc_dt", hidden=True, label="MPC 刻み", min=0.03, max=0.2, step=0.01,
                  default=0.1, unit="s", note="1ステップの時間"),
        ParamSpec(group=GROUP_STEER, key="mpc_q_y", hidden=True, label="MPC 横偏差の重み", min=1, max=1000, step=10,
                  default=100, unit="", note="上げると経路に寄るが舵が忙しくなる"),
        ParamSpec(group=GROUP_STEER, key="mpc_q_psi", hidden=True, label="MPC 向き偏差の重み", min=0, max=200, step=1,
                  default=30, unit="",
                  note="経路の向きからのずれの重み。上げると進入で向きを早く揃える"),
        ParamSpec(group=GROUP_STEER, key="mpc_r_d", hidden=True, label="MPC 舵の変化の重み", min=0.01, max=20, step=0.1,
                  default=5.0, unit="", note="上げると舵が滑らかで遅れる"),
        ParamSpec(group=GROUP_STEER, key="look_k", hidden=True, label="前方注視の速度係数", min=0.0, max=2.0,
                  default=0.45, step=0.05, unit="s",
                  note="Ld = 係数×速度 + 最小値。上げると滑らかだがコーナーで内を切る。"
                       "★既定0.7は狭いコースで内を切りすぎた（2m/sのtoyotaで衝突10回・"
                       "横偏差16cm、0.45にすると衝突0・6.2cmで舵も滑らかになった）"),
        ParamSpec(group=GROUP_STEER, key="look_min", hidden=True, label="前方注視の最小値", min=0.15, max=1.5,
                  default=0.30, step=0.05, unit="m",
                  note="低速時の注視距離。小さすぎると舵が振動する"),
        ParamSpec(group=GROUP_STEER, key="delay_trim", hidden=True, label="遅延補償の補正", min=-0.05, max=0.3,
                  default=0.0, step=0.01, unit="s",
                  note="★舵の遅延補償は同定値（舵のむだ時間＋ヨーの遅れ＋通信、約0.05s）から決まる（Pure Pursuit・MPC 共通）。"
                       "ここはそれに足す補正。追従に使う姿勢は車速とジャイロで『今』へ進めてあるので、"
                       "以前の『遅延補償』（`delay_s`、0.15 前後。姿勢の古さの手当て込み）とは意味が違うので、"
                       "キーを変えてある（保存済みの `delay_s` は読まない）"),
        ParamSpec(group=GROUP_STEER, key="tick", hidden=True, label="点群の合間も追従を更新", min=0, max=1, step=1,
                  default=1, unit="",
                  note="★1で、点群（10Hz）の合間も 50Hz で舵と速度を計算し直す（姿勢は車速とジャイロで"
                       "進める）。0 だと 10Hz——3m/s では 1 周期に 30cm 進む間、同じ舵のまま"),
        ParamSpec(group=GROUP_STEER, key="steer_ff", hidden=True, label="曲率フィードフォワード", min=0.0, max=1.0, default=0.8,
                  step=0.1, unit="",
                  note="★Pure Pursuit は注視区間で平均した曲率で曲がるので、S字で内側を切り続ける"
                       "（3m/sで±15cm）。足元の経路の曲率に差し替える重み。0で従来どおり。"
                       "0.5ではチケイン（circuit_chicane_a）で内を切って衝突、0.8で0回"),
        ParamSpec(group=GROUP_SPEED, key="speed_preview", hidden=True, label="速度の先読み（前倒し 0 のとき）", min=0.0,
                  max=1.0, default=0.1, step=0.05, unit="s",
                  note="『速度指令の前倒し』が 0 のときだけ効く。遅延補償の位置からこの時間ぶん先の"
                       "速度をそのまま指令する（旧方式）"),
        ParamSpec(group=GROUP_SAFETY, key="join_speed", hidden=True, label="経路に乗るまでの速度", min=0.2, max=1.5,
                  default=0.5, step=0.05, unit="m/s",
                  note="★合流の一時経路（`_join_back`）を作れなかったときだけ使う上限。普段は走り出し・乗り直しも"
                       "合流の一時経路を周回と同じ速度の計画で走る（2026-11-09。以前はこの値で乗るまで抑えていた。"
                       "追従だけで乗りに行くと最高速のまま大回りして壁に当たった、toyota/toyota2 の sim.bench 2026-09-29）"),
        ParamSpec(group=GROUP_SAFETY, key="min_score", hidden=True, label="自己位置の信頼下限", min=0.1, max=0.8,
                  default=0.35, step=0.01, unit="",
                  note="★スキャンマッチの一致度がこれを切ったら（見失いが推測航法での続行の"
                       "時間を超えたら）止まる"),
        ParamSpec(group=GROUP_SAFETY, key="coast_s", hidden=True, label="推測航法で続行する時間", min=0.0, max=3.0,
                  default=1.5, step=0.1, unit="s",
                  note="★自己位置を見失っても（壁越しに別の部屋が見えた等）、これ以内は推測航法"
                       "（車速+ジャイロ）の姿勢で経路を追い続ける。0で従来どおり即停止"),
        ParamSpec(group=GROUP_SAFETY, key="coast_speed", hidden=True, label="推測航法中の速度上限", min=0.2, max=2.0,
                  default=0.8, step=0.05, unit="m/s",
                  note="推測航法で続行している間はこの速度に抑える"),
        ParamSpec(group=GROUP_SAFETY, key="max_cross", label="横偏差の上限", min=0.1, max=1.5, default=0.5,
                  step=0.05, unit="m", note="経路からこれだけ離れたら止まる"),
        ParamSpec(group=GROUP_SAFETY, key="obstacle_stop", label="障害物で止まる距離", min=0.0, max=4.0,
                  default=0.0, step=0.1, unit="m",
                  note="★これから通る帯に動く物が居たら制動する。0で無効"),
        ParamSpec(group=GROUP_SAFETY, key="obstacle_pad", hidden=True, label="壁の近くを無視する幅", min=0.05, max=0.6,
                  default=0.25, step=0.01, unit="m",
                  note="★壁からこの範囲に落ちた点は動的障害物と見なさない。**経路が壁にいちばん寄る所の"
                       "壁までの距離より大きければ、そこまで自動で詰める**（下限 0.15。経路の上の物が"
                       "見えなくなるため）。この外に1点でも落ちた塊は、10cm 壁寄りの点まで数える"),
        ParamSpec(group=GROUP_AVOID, key="obstacle_avoid", kind="bool", label="障害物を避ける", min=0, max=1, step=1,
                  default=0, unit="",
                  note="★1で、経路を塞ぐ障害物を横へ避ける（止まらずに済むなら止まらない）。"
                       "避けられなければ止まり、Hybrid A* で後退・切り返しも使って抜ける。"
                       "0 なら従来どおり（『障害物で止まる距離』だけ）"),
        ParamSpec(group=GROUP_AVOID, key="sight_use", label="見通しの中で止まれる速度に抑える", min=0.0,
                  max=1.0, default=0.0, step=0.05, unit="",
                  note="★既定は 0（抑えない）。『障害物を避ける』か『障害物で止まる距離』が有効なときだけ効く。1.0 で、経路の先が"
                       "見えている距離の中で止まれる速度に抑える（壁の先端を回るヘアピンは 0.6m 先までしか"
                       "見えない）。費用は 1 周 +10〜25%（シム）。0.5 なら『見えている距離の 2 倍で止まれる』"
                       "速度で +0〜8%——陰に障害物が居れば、減速はするが当たる（シムで 0.6m/s で接触）。"
                       "0 で抑えない。★見ているのは経路の線上だけ。内側の壁に寄った障害物は 1.0 でも"
                       "見えるのが遅れて当たりうる"),
        ParamSpec(group=GROUP_AVOID, key="avoid_margin",label="障害物との余裕", min=0.0, max=0.4,
                  default=0.20, step=0.01, unit="m",
                  note="障害物の縁から車体側面までの余裕。自己位置と障害物の位置の誤差をここで飲む"),
        ParamSpec(group=GROUP_AVOID, key="avoid_clear", hidden=True, label="車体外形の合格線", min=0.0, max=0.2,
                  default=0.05, step=0.01, unit="m",
                  note="避ける経路で車体外形と壁・障害物の距離がこれを切ったら、その避け方は使わない"),
        ParamSpec(group=GROUP_AVOID, key="avoid_speed", hidden=True, label="余裕ぎりぎりで避ける速度", min=0.2, max=2.5,
                  default=1.0, step=0.05, unit="m/s",
                  note="★障害物・壁との余裕が『車体外形の合格線』ちょうどのときの速度。余裕がそれより"
                       "15cm 以上広ければ抑えず（曲率で決まる速度のまま）、その間は余裕に比例して上げる"),
        ParamSpec(group=GROUP_AVOID, key="overtake", hidden=True, label="追い抜きの計画（Frenet 格子）", min=0,
                  max=1, step=1, default=1, unit="",
                  note="★1 で、障害物・他車の今と先の位置（速度から予測）に重ならない横ずれの候補を毎周期まとめて"
                       "作り、いちばん速いものに乗る（`nav/overtake.py`）。避ける間に速度を抑えない。抜けない前の車には"
                       "止まらず付いていく。0 で従来の横ずらし（`avoid.plan_offset`）"),
        ParamSpec(group=GROUP_AVOID, key="ot_static", hidden=True, label="障害物を今の位置で止まっていると見て避ける",
                  min=0, max=1, step=1, default=0, unit="",
                  note="★A/B 用（比べ終えたら消す）。1 で、追い抜きの計画を速度・予測・学習なしの静的な部分経路"
                       "（`overtake.plan_static`）にする。前の車には『その手前で止まれる速度』だけで付いていく"),
        ParamSpec(group=GROUP_AVOID, key="obstacle_predict", hidden=True, label="動く障害物の通り道を見込む", min=0, max=1,
                  step=1, default=0, unit="",
                  note="★実験。1で、速度のある障害物（等速で動くと見る）の通り道ぜんぶを避ける。"
                       "シム（sim.bench --mover）では 0 との差が試行のばらつきに埋もれた"),
        ParamSpec(group=GROUP_AVOID, key="avoid_len_min", hidden=True, label="避け始める長さの下限", min=0.3, max=3.0,
                  default=0.8, step=0.1, unit="m",
                  note="横へずれ始めてからずれ切るまでの距離の下限。速いほど・ずれが大きいほど長くなる"),
        ParamSpec(group=GROUP_AVOID, key="stuck_s", hidden=True, label="スタックとみなす時間", min=0.5, max=5.0,
                  default=1.5, step=0.1, unit="s",
                  note="進めと言っているのに止まっている時間がこれを超えたら、Hybrid A* で抜ける"),
        ParamSpec(group=GROUP_AVOID, key="detour_ahead", hidden=True, label="抜けた先の目標の距離", min=0.3, max=2.0,
                  default=1.2, step=0.1, unit="m",
                  note="Hybrid A* の目標を、障害物の後ろ（車体後端が抜ける位置）からこれだけ先の経路上に置く"),
        ParamSpec(group=GROUP_AVOID, key="detour_budget_ms", hidden=True, label="Hybrid A* の時間予算", min=20.0,
                  max=150.0, default=60.0, step=10.0, unit="ms",
                  note="★1回の経路探索の上限。plan() 全体が auto_cmd_stale_ms（200ms）を超えると中継側が最大制動に読み替える"),
        ParamSpec(group=GROUP_AVOID, key="detour_speed", hidden=True, label="Hybrid A* で抜ける速度", min=0.15,
                  max=0.8, default=0.5, step=0.05, unit="m/s",
                  note="止まってから Hybrid A* で障害物の先へ抜ける間の巡航速度。上げるほど早く抜けるが、"
                       "壁・障害物すれすれを通るので追従の誤差も増える"),
        ParamSpec(group=GROUP_AVOID, key="avoid_wait", hidden=True, label="止まってから抜け始めるまで", min=0.2,
                  max=3.0, default=0.3, step=0.1, unit="s",
                  note="塞がれて止まってから Hybrid A* に入るまでの待ち。その半分の時点で、横へ避ける"
                       "経路をもう一度引いてみる。短いほど早く動き出すが、どく物（人・他車）も待たずに迂回する"),
        ParamSpec(group=GROUP_SAFETY, key="md_fault_speed", hidden=True, label="駆動MD無応答中の速度上限", min=0.2,
                  max=3.0, default=1.0, step=0.05, unit="m/s",
                  note="★後輪のモータドライバが片方だけ無応答（低電圧など）の間はこの速度に抑えて走り続ける"
                       "（制動が約半分になる。実測 −2.5→−1.4 m/s²）。両方とも無応答なら 0 を指令して戻るのを待つ"),
        ParamSpec(group=GROUP_SAFETY, key="batt_low_s", hidden=True, label="駆動電池の電圧低下で止まるまで", min=0.5,
                  max=10.0, default=2.0, step=0.5, unit="s",
                  note="STM32 の駆動電池の電圧低下の警告がこれだけ続いたら、線を追いながら止まる（解除して入れ直すまで"
                       "走らない）。実機では警告から約 7 秒で MD が落ちて舵が効かなくなった"),
        ParamSpec(group=GROUP_SAFETY, key="md_fault_s", hidden=True, label="片輪無応答で止まるまで", min=1.0,
                  max=60.0, default=10.0, step=1.0, unit="s",
                  note="片輪の無応答がこれだけ続いたら、止まって戻るのを待つ（戻れば走り出す）"),
        # ── 横グリップの学習（`nav/grip.py`） ──
        ParamSpec(group=GROUP_GRIP, key="grip_learn", kind="bool", label="路面の限界を走りながら決める", min=0, max=1,
                  step=1, default=0, unit="",
                  note="★0 = 固定（同定値に決まった余裕を掛けて使う。今までと同じ）。1 = 走行中の車の反応から"
                       "横・加速・減速の上限を決める。横はコースで 1 つ: 上限を 1 段（8%）上げて 1 周走り、"
                       "計画で縮むはずの時間の 6 割以上ラップが縮んだら採用、縮まなければ戻して終える"
                       "（線から外れる・リアが滑るといった兆候が出た段はすぐやめる）。"
                       "加速・減速は横の使い具合ごとの包絡で、計画に付いて行けたかで上げ下げする。"
                       "値は地図の横（<地図名>.grip.json）に保存する"),
        ParamSpec(group=GROUP_GRIP, key="lat_max", show_if={"grip_learn": (0.0,)}, label="横加速度の上限",
                  min=1.0, max=8.0, step=0.05, default=_FIXED_DEFAULTS[0], unit="m/s²",
                  note="★『路面の限界を走りながら決める』が OFF のときに使う横の上限（ラインの速度・曲率の上限）。"
                       "既定は同定値（vehicle.toml の [limits]）× 0.9。床が違う会場では走りながら合わせる"),
        ParamSpec(group=GROUP_GRIP, key="accel_max", show_if={"grip_learn": (0.0,)}, label="加速度の上限",
                  min=0.5, max=6.0, step=0.05, default=_FIXED_DEFAULTS[1], unit="m/s²",
                  note="『路面の限界を走りながら決める』が OFF のときに使う前への加速の上限。既定は同定値 × 0.95"),
        ParamSpec(group=GROUP_GRIP, key="brake_max", show_if={"grip_learn": (0.0,)}, label="減速度の上限",
                  min=0.5, max=6.0, step=0.05, default=_FIXED_DEFAULTS[2], unit="m/s²",
                  note="『路面の限界を走りながら決める』が OFF のときに使う減速の上限（コーナー手前の制動・解除後に止める"
                       "減速の元）。既定は同定値 × 0.9"),
        ParamSpec(group=GROUP_GRIP, key="grip_init", hidden=True, label="初期値（同定値に対する割合）", min=0.5, max=1.2,
                  step=0.05, default=0.85, unit="×",
                  note="学習の出発点 = 同定値 `mu`×g × これ。保存した値があるときは、そちらを使う"),
        ParamSpec(group=GROUP_GRIP, key="grip_max", show_if={"grip_learn": (1.0,)}, label="上げてよい上限", min=2.0, max=8.0, step=0.1,
                  default=6.0, unit="m/s²",
                  note="学習で横の限界をここより上げない"),
        ParamSpec(group=GROUP_GRIP, key="grip_reline", hidden=True, label="学習値でラインを引き直す",
                  min=0, max=1, step=1, default=0, unit="",
                  note="★1 = 学習が落ち着いたら、学習した限界でラインを引き直して乗り移る。既定は 0: "
                       "シムで衝突は出なくなった（15 本）が、路面によって遅くなる（μ0.70 で −1〜2%、"
                       "μ0.30 で +2.5%）。`PROGRESS.md` 2026-10-12 夜の節"),
        ParamSpec(group=GROUP_STEER, key="us_learn", hidden=True, label="舵の効きの低下を走りながら決める", min=0,
                  max=1, step=1, default=1, unit="",
                  note="★1 = 速く曲がると同じ舵でも曲がり方が足りなくなる度合い（アンダーステア勾配 K、床で変わる）を周回中に"
                       "推定し、MPC・Pure Pursuit の舵の換算に入れる（`nav/understeer.py`）。地図と一緒に保存する。0 = 使わない"),
        ParamSpec(group=GROUP_GRIP, key="grip_down_only", kind="bool", show_if={"grip_learn": (1.0,)},
                  label="下げる方向だけ許す", min=0, max=1, step=1,
                  default=0, unit="",
                  note="★1 = 上げない（本番の計測走行向け）。前兆が出たとき・加速や減速が出なかった"
                       "ときに下げる層だけ働く。減速を強く求めて測ることもしない"),
    )

    #: 保存済み地図を読んだとき、中心線からラインを引き直すか（`slam2d_route` は自前で作る）
    _reline_on_load = True

    # ── 状態の部品（`raceline_parts.py`）──
    #
    # 状態は責務ごとの部品に分けて持つ（属性の定義と初期値は部品の宣言にある）。分ける前の属性名は
    # テスト・`sim.bench`・`slam2d_route` が使っているので、`Alias` で部品へつないで残す

    # 周回数（`LapCounter`）
    laps = Alias("_lapc", "laps")
    _lap_idx = Alias("_lapc", "lap_idx")
    _lap_hits = Alias("_lapc", "lap_hits")
    _overrun = Alias("_lapc", "overrun")
    _prev_idx = Alias("_lapc", "prev_idx")
    _lap_s = Alias("_lapc", "lap_s")
    _lap_gate = Alias("_lapc", "lap_gate")
    _lap_gate_ref = Alias("_lapc", "lap_gate_ref")
    _lap_gate_idx = Alias("_lapc", "lap_gate_idx")
    _lap_frac = Alias("_lapc", "lap_frac")

    # 地図の作成・凍結・確定・保存・読み込み（`MapState`）
    _build_step = Alias("_mapc", "build_step")
    _build_error = Alias("_mapc", "build_error")
    _freeze_requested = Alias("_mapc", "freeze_requested")
    _freeze_iter = Alias("_mapc", "freeze_iter")
    _build_job = Alias("_mapc", "build_job")
    _loaded_centerline_xy = Alias("_mapc", "loaded_centerline_xy")
    _load_error = Alias("_mapc", "load_error")
    _load_failed = Alias("_mapc", "load_failed")
    _saved_map_name = Alias("_mapc", "saved_map_name")
    _active_map_name = Alias("_mapc", "active_map_name")
    _save_error = Alias("_mapc", "save_error")

    # 障害物を避ける一時経路・追い抜き（`AvoidState`）
    _avoid = Alias("_avoidc", "avoid")
    _avoid_path = Alias("_avoidc", "avoid_path")
    _avoid_base = Alias("_avoidc", "avoid_base")
    _avoid_ms = Alias("_avoidc", "avoid_ms")
    _ot_prev = Alias("_avoidc", "ot_prev")
    _ot_base = Alias("_avoidc", "ot_base")
    _ot_scum = Alias("_avoidc", "ot_scum")
    _ot_nrm = Alias("_avoidc", "ot_nrm")
    _opp_trail = Alias("_avoidc", "opp_trail")
    _ot_spread = Alias("_avoidc", "ot_spread")
    _ot_spread_t = Alias("_avoidc", "ot_spread_t")
    _ot_status = Alias("_avoidc", "ot_status")
    _ot_lead = Alias("_avoidc", "ot_lead")
    _ot_lead_u = Alias("_avoidc", "ot_lead_u")
    _acc = Alias("_avoidc", "acc")
    _avoid_ms_hist = Alias("_avoidc", "avoid_ms_hist")
    _ghosts = Alias("_avoidc", "ghosts")
    _avoid_fail = Alias("_avoidc", "avoid_fail")
    _avoid_why = Alias("_avoidc", "avoid_why")
    _avoid_how = Alias("_avoidc", "avoid_how")
    _avoid_room_path = Alias("_avoidc", "avoid_room_path")
    _elastic_job = Alias("_avoidc", "elastic_job")
    _elastic_base = Alias("_avoidc", "elastic_base")

    # 周期ごとの追従・経路への合流（`FollowState`）
    _hint = Alias("_followc", "hint")
    _sff_t = Alias("_followc", "sff_t")
    _tick_ctx = Alias("_followc", "tick_ctx")
    _tick_raw = Alias("_followc", "tick_raw")
    _tick_path = Alias("_followc", "tick_path")
    _joined = Alias("_followc", "joined")
    _join_tried = Alias("_followc", "join_tried")
    _join_ok = Alias("_followc", "join_ok")
    _off_t = Alias("_followc", "off_t")
    _rejoins = Alias("_followc", "rejoins")
    _launch_armed = Alias("_followc", "launch_armed")
    _dt = Alias("_followc", "dt")

    # 保存済み地図の上で自己位置を探す（`LocateState`）
    _located_lost = Alias("_locc", "located_lost")
    _localizer = Alias("_locc", "localizer")
    _gmatch = Alias("_locc", "gmatch")
    _loc_cands = Alias("_locc", "loc_cands")
    _loc_scored = Alias("_locc", "loc_scored")
    _loc_scorer = Alias("_locc", "loc_scorer")
    _loc_hint = Alias("_locc", "loc_hint")
    _loc_hint_t = Alias("_locc", "loc_hint_t")
    _loc_hint_stage = Alias("_locc", "loc_hint_stage")
    _loc_move_n = Alias("_locc", "loc_move_n")
    _locate_seed = Alias("_locc", "locate_seed")
    _locate_pose = Alias("_locc", "locate_pose")
    _locate_seed_r = Alias("_locc", "locate_seed_r")

    # 障害物の検出・止まる/抜ける判断（`ObstacleState`）
    _obs_free = Alias("_obsc", "obs_free")
    _obs_near = Alias("_obsc", "obs_near")
    _obs_wdist = Alias("_obsc", "obs_wdist")
    _obs_free_key = Alias("_obsc", "obs_free_key")
    _obs_pad = Alias("_obsc", "obs_pad")
    _obs_pad_ref = Alias("_obsc", "obs_pad_ref")
    _hit_now = Alias("_obsc", "hit_now")
    _vel_tracker = Alias("_obsc", "vel_tracker")
    _obs_t = Alias("_obsc", "obs_t")
    _detour_side = Alias("_obsc", "detour_side")
    _v_now = Alias("_obsc", "v_now")
    _blocked_t = Alias("_obsc", "blocked_t")
    _stuck_t = Alias("_obsc", "stuck_t")
    _brake_hold = Alias("_obsc", "brake_hold")
    _prev_obs = Alias("_obsc", "prev_obs")
    _obs = Alias("_obsc", "obs")

    # 経路から作って使い回す物（`RouteCache`）
    _sight = Alias("_routec", "sight")
    _sight_ref = Alias("_routec", "sight_ref")
    _sight_seq = Alias("_routec", "sight_seq")
    _sighted = Alias("_routec", "sighted")
    _sighted_src = Alias("_routec", "sighted_src")
    _sighted_key = Alias("_routec", "sighted_key")
    _sight_msg = Alias("_routec", "sight_msg")
    _tight_key = Alias("_routec", "tight_key")
    _tight_ref = Alias("_routec", "tight_ref")
    _tight_msg = Alias("_routec", "tight_msg")
    _room = Alias("_routec", "room")
    _room_key = Alias("_routec", "room_key")
    _room_ref = Alias("_routec", "room_ref")
    _body = Alias("_routec", "body")
    _body_seq = Alias("_routec", "body_seq")
    _speed_key = Alias("_routec", "speed_key")

    # 安全系の見張りと灯火（`SafetyState`）
    _coast_t = Alias("_safec", "coast_t")
    _lost_still_t = Alias("_safec", "lost_still_t")
    _speed_now = Alias("_safec", "speed_now")
    _yaw_rate_now = Alias("_safec", "yaw_rate_now")
    _still_steer_t = Alias("_safec", "still_steer_t")
    _prev_steer = Alias("_safec", "prev_steer")
    _signals = Alias("_safec", "signals")
    _md_t = Alias("_safec", "md_t")
    _batt_t = Alias("_safec", "batt_t")
    _batt_stop = Alias("_safec", "batt_stop")

    # Hybrid A* の迂回（`DetourState`）
    _detour = Alias("_detourc", "detour")
    _detour_error = Alias("_detourc", "detour_error")
    _detour_tries = Alias("_detourc", "detour_tries")

    # ラインの引き直し（`LineState`）
    _line_job = Alias("_linec", "line_job")
    _line_built = Alias("_linec", "line_built")
    _line_next = Alias("_linec", "line_next")
    _line_next_key = Alias("_linec", "line_next_key")

    # GUI へ配る地図（`MapPublish`）
    _map = Alias("_mappubc", "map")
    _map_seq = Alias("_mappubc", "map_seq")
    _map_frozen = Alias("_mappubc", "map_frozen")
    _map_dirty = Alias("_mappubc", "map_dirty")
    _map_ver = Alias("_mappubc", "map_ver")

    # 学習を走行へつなぐ状態（`GripState`）
    _us_saved = Alias("_gripc", "us_saved")
    _grip_on = Alias("_gripc", "grip_on")
    _grip_name = Alias("_gripc", "grip_name")
    _grip_line = Alias("_gripc", "grip_line")
    _grip_gate = Alias("_gripc", "grip_gate")
    _grip_gate_t = Alias("_gripc", "grip_gate_t")
    _grip_ax = Alias("_gripc", "grip_ax")
    _grip_u = Alias("_gripc", "grip_u")
    _grip_catch = Alias("_gripc", "grip_catch")
    _grip_vp = Alias("_gripc", "grip_vp")
    _grip_quiet_ns = Alias("_gripc", "grip_quiet_ns")
    _grip_quiet_why = Alias("_gripc", "grip_quiet_why")
    _grip_sat_ns = Alias("_gripc", "grip_sat_ns")
    _grip_sat_cross = Alias("_gripc", "grip_sat_cross")
    _grip_cache = Alias("_gripc", "grip_cache")
    _grip_tight_arr = Alias("_gripc", "grip_tight_arr")
    _grip_tight_ref = Alias("_gripc", "grip_tight_ref")
    _grip_tight_key = Alias("_gripc", "grip_tight_key")
    _grip_hold_cap = Alias("_gripc", "grip_hold_cap")
    _grip_plain = Alias("_gripc", "grip_plain")
    _grip_ver = Alias("_gripc", "grip_ver")
    _grip_tok = Alias("_gripc", "grip_tok")
    _grip_capped = Alias("_gripc", "grip_capped")
    _grip_saved = Alias("_gripc", "grip_saved")
    _grip_save_t = Alias("_gripc", "grip_save_t")

    def __init__(self) -> None:
        #: 状態の部品（上の `Alias` の行き先）。`reset()` より先に作る
        self._lapc = LapCounter()
        self._mapc = MapState()
        self._avoidc = AvoidState()
        self._followc = FollowState()
        self._locc = LocateState()
        self._obsc = ObstacleState()
        self._routec = RouteCache()
        self._safec = SafetyState()
        self._detourc = DetourState()
        self._linec = LineState()
        self._mappubc = MapPublish()
        self._gripc = GripState()
        self._last_p: dict[str, float] | None = None
        #: 自動運転に入っているか（`planning_node` が毎周期 `set_engaged` で渡す）。
        #: **入っていない EXPLORE は人のラジコンでの地図作成**として扱う。
        #: `set_engaged` を呼ばない呼び出し元（ベンチ・テスト）では従来どおり FTG で走る
        self._engaged = True
        self._mpc = MPCFollower()
        self._sff = speedctl.SpeedFF()
        self._sff_catch = speedctl.SpeedFF()        # 追いつく間の速度指令（経路を毎回作るので別に持つ）
        #: `speedctl.ref_command` に渡すプロファイルの加速度と、それを作った `path.v`
        self._ref_acc: np.ndarray | None = None
        self._ref_acc_src: np.ndarray | None = None
        #: プロファイルと同じ曲率（`raceline.speed_kappa`）と、それを作った `path.xy`（計画の横の使い具合に使う）
        self._ref_k: np.ndarray = np.zeros(0)
        self._ref_k_src: np.ndarray | None = None
        #: `_side_margin` の写し: ((経路の xy の id, 内側, 外側), (左の余裕, 右の余裕))
        self._side_cache: tuple | None = None
        self.vehicle = Vehicle.load()
        #: 横グリップの学習（`nav/grip.py`、`grip_learn` が 1 の間だけ働く）。舵角から出る曲率に
        #: 掛ける遅れはヨーの応答ぶん（舵そのものの遅れは実舵角に入っている）
        self._grip = self._grip_make()
        #: アンダーステア勾配の学習（`nav/understeer.py`、`us_learn` が 1 の間だけ働く）。遅れはヨーの応答ぶん
        self._us = UndersteerLearner(
            self.vehicle.steer_map,
            lag_s=(2.0 * self.vehicle.yaw_damping / self.vehicle.yaw_natural_freq_rad_s
                   if self.vehicle.yaw_natural_freq_rad_s > 1e-6 else 0.0),
            lock=self.vehicle.max_steer * self.vehicle.steer_servo_gain)
        self._us_saved = (0.0, 0.0)
        #: 学習を路面の記録から始めたか（`_grip_load_surface`）と、そのときの記録 `(横, 減速, 比)`。
        #: 記録の値はこの路面で確かめた天井として扱い、その上は試さない
        #: 計画のラップ [s] と、それを出した `path.v`（`GripLearner` へ渡す）
        self._grip_plan: tuple = (None, -1.0, 0.0, 0.0)
        self._grip_on = False
        self.ftg = FollowTheGap()
        self.slam = Slam2dNav(resolution=MAP_RES, size_m=MAP_SIZE_M,
                              lidar_x=self.vehicle.lidar_x, lidar_y=self.vehicle.lidar_y,
                              max_range=MAP_MAX_RANGE)
        self.reset()

    # ── 状態 ──

    def reset(self) -> None:
        self.phase = EXPLORE
        self._reloc_race = False
        self._crawl_left = 0.0
        self._kidnap_suspect = False
        self._wd_job = None
        self._wd_since = 0.0
        self._wd_note = ""
        # 部品を宣言どおりの初期値へ戻す（ワーカーの計算は下の `_drop_job` で取り消す）
        self._lapc.reset()
        self._mapc.reset()
        self._avoidc.reset()
        self._followc.reset()
        self._locc.reset()
        self._obsc.reset()
        self._routec.reset()
        self._safec.reset()
        self._detourc.reset()
        self._linec.reset()
        self._mappubc.reset()
        self.slam.reset()
        self.ftg.reset()
        self.centerline: cl_mod.Centerline | None = None
        self.path: rl_mod.RaceLine | None = None
        self._mpc.reset()
        self._sff.reset()
        # 別プロセスで引き直している避ける経路（`avoid.plan_elastic`）を取り消す
        self._drop_job("_elastic_job")
        #: LiDAR から車体の外形を出るまでの距離（`body_mask.body_ranges`）。障害物の判定で車体のすぐ脇の点を使わない。
        #: 部品にせず毎回ここで作る: `self.vehicle` は作った後に差し替えられることがある（`sim.bench --assume`）
        self._body_rng = body_ranges(self.vehicle.footprint, self.vehicle.lidar_x, self.vehicle.lidar_y)
        # 地図の読み込み・ラインの形を決める設定（`LINE_KEYS`）の変更で引き直しているライン（`_submit_line`）を取り消す
        self._drop_job("_line_job")
        # BUILD で引いているライン（`_build`）を取り消す
        self._drop_job("_build_job")
        # 地図の版は向こうの定数で決まる（`MapPublish.map_seq` の注記）
        self._map_seq = -_MAP_EVERY
        # 学習の状態は、戻す前に今の値を地図の横へ保存する（`_grip_save` は戻す前の地図名・保存済みの鍵を読む）
        self._grip_save()
        self._gripc.reset()
        self._grip.reset()
        self._us.reset()
        # 速度の作り直しの鍵に入れる通し番号は戻さず 1 つ進める（分ける前の `getattr(self, "_grip_tok", 0) + 1` と同じ。
        # 前の走行の鍵と重ならないようにするため）
        self._grip_tok += 1

    def on_vehicle_state(self, vs: VehicleState) -> None:
        """`planning_node`が`vehicle_state`を受けるたびに呼ぶ（100Hz）。

        点ごとの脱スキュー（`slam2d/core/deskew.py`）に使う twist の履歴を
        SLAM へ流し込む。`plan()`は10Hzでしか呼ばれないので、ここで
        受けておかないと1周100msのあいだの回頭の変化が追えない。
        横グリップの学習（`nav/grip.py`）の前兆もここで見る（100Hz）。
        """
        self.slam.on_vehicle_state(vs)
        if self._grip_on and self.phase == RACE:
            self._grip_observe(vs)
        if self.phase == RACE and (self._last_p or {}).get("us_learn", 0) > 0:
            self._us_observe(vs)

    def set_engaged(self, engaged: bool) -> None:
        self._engaged = bool(engaged)

    def release_stop_decel(self, p: dict[str, float]) -> float | None:
        """走行中に解除されたとき、経路に沿って止める減速度 [m/s²]（`planning_node._begin_release`）。

        RACE で経路を追っているときだけ。値は今の走りの減速の上限（学習中は学習値・GUI で決めた値）×
        `RELEASE_DECEL_USE`。周回中のコーナーの手前と同じ減速を、舵で経路を追いながら使うので滑らない。
        """
        if self.phase != RACE or self.path is None:
            return None
        return RELEASE_DECEL_USE * self._lim(p).a_brake

    def on_disengage(self) -> None:
        """自動運転を解いた（`planning_node` が `reset()` の代わりに呼ぶ）。

        地図作成中なら**地図を残して**人のラジコンでの地図作成へ移る——FTG で走らせて
        いる途中に人が操作を奪っても、それまでの地図を捨てない。

        保存済みの地図で走っていた（RACE・LOCATE・停止・駐車など）なら、**その地図を読み直して
        LOCATE からやり直す**。作り直すと地図作成（EXPLORE）に戻り、人が engage し直した瞬間に
        FTG で走り出していた。読み直すので、前回の舵・追従・回避の状態は残らない
        （次に engage したとき前回の舵の続きから動き出さない）。今の姿勢は探索の種にする
        （車を動かされていたら外れ、全域探索に落ちる）。
        それ以外は従来どおり作り直す。
        """
        self._load_failed = False
        if self.phase == EXPLORE and self.slam.trajectory:
            self.ftg.reset()
            return
        name = self._active_map_name
        if name and self.phase != EXPLORE:
            pose = (self.slam.pose.x, self.slam.pose.y, self.slam.pose.yaw)
            v = abs(self._speed_now)          # reset() が 0 に戻す前に取る
            self.reset()
            self.request_load(name)
            if not self._load_error:
                # ★ 種（位置だけ）からの探索は Pi で 3〜12 秒かかり、会場の試走では解くたびに待ち、「見つからない」も
                #   続いた（`surge_20261031_044100`）。車はたいてい解いた場所に止まっているので、まず向きまで含めた
                #   姿勢で 1 回照合する（`_locate_at_pose`）。外れたら種からの探索に落ちる
                self._locate_seed = pose[:2]
                self._locate_pose = pose
                # ★ 解いてから止まるまで転がる（3.75m/s・2.1m/s² で約 3m）。種の周り 0.4m では真の位置が
                #   範囲に入らず、必ず全域探索に落ちていた（`surge_20261114_043625`）。
                #   転がる距離（v²/2a）に余裕を足して絞る
                self._locate_seed_r = min(5.0, max(0.5, v * v / (2.0 * _DISENGAGE_DECEL) + 0.5))
                return
        self.reset()

    def request_freeze(self) -> None:
        self._freeze_requested = True

    def request_clear(self) -> None:
        self.reset()

    def request_load(self, name: str) -> None:
        """保存済み地図（`raspi/auto/mapstore.py`）を読み込み、地図作成
        （EXPLORE/BUILD）を経ずに`LOCATE`から走り始める。

        `reset()`を経由しない——地図を作り直すわけではないので、この呼び出し
        だけで前回の`_loc_hint`（直前に押したクリック）を捨てる必要は無い
        （むしろ「クリック→レーシングライン走行」の順で押した意思を活かす）。
        """
        self._locate_pose = None
        self._locate_seed_r = None
        loaded = mapstore.load_map(name)
        if (loaded is not None and self._reline_on_load and len(loaded.raceline_xy) < 3):
            self._load_error = f"地図『{name}』にはレーシングラインが無い"
            self._load_failed = True
            return
        if loaded is None:
            # ★ 走らせない。GUI の「レーシングライン走行」は読み込みと engage を同じ
            #   メッセージで送るので、黙って今の段（EXPLORE）に残ると、読めない地図を
            #   指定しただけで FTG の地図作成走行が始まった
            self._load_error = f"地図『{name}』を読み込めない"
            self._load_failed = True
            return
        self._load_failed = False
        grid = occgrid_from_trinary(
            loaded.trinary, resolution=loaded.resolution,
            origin=(loaded.origin_x, loaded.origin_y), seq=self.slam.next_seq())
        # ★ 作ったばかりの地図で走り出すなら、**今どこに居るかはもう分かっている**。
        #   その姿勢を探索の種にする（車を動かされていたら外れるので、
        #   `_locate()`が失敗したら種を捨てて全域探索に落ちる）。
        #   保存地図は今の格子をそのまま書き出したものなので座標系も一致する
        self._locate_seed = ((self.slam.pose.x, self.slam.pose.y)
                             if name == self._saved_map_name else None)
        self._active_map_name = name
        self.slam.replace_grid_for_race(grid)
        # ラインが無い地図（経路を作れないまま保存した地図）は、経路を自前で作る planner
        # （`slam2d_route`）でだけ走れる
        self.path = None
        if len(loaded.raceline_xy) >= 3:
            v = loaded.raceline_v
            if len(v) != len(loaded.raceline_xy):   # 速度はどのみち `_retime` が作り直す
                v = np.zeros(len(loaded.raceline_xy))
            self.path = rl_mod.RaceLine(
                xy=loaded.raceline_xy, v=v, kappa=rl_mod.curvature(loaded.raceline_xy),
                length=mapstore.polyline_length(loaded.raceline_xy))
        self._loaded_centerline_xy = loaded.centerline_xy
        self.centerline = None
        # ★ 保存したラインの形は地図を作ったときのコードと設定のまま。中心線から今の
        #   設定で引き直す（重いのでワーカーで。できるまでは保存したラインで走る）
        self._drop_job("_line_job")
        self._line_built = None
        self._line_next = None
        self._submit_line(self._last_p or {s.key: s.default for s in self.params})
        self._speed_key = None            # 速度は今の設定で作り直す（`_retime`）
        self._grip_load(name)
        self.phase = LOCATE
        self._localizer = None
        self._loc_cands = None
        self._load_error = ""
        self.laps = 0
        self._hint = -1
        self._map_dirty = True

    def request_clear_grip(self, name: str) -> None:
        """保存済み地図の学習値だけを消す（GUI の「学習値を消す」）。

        `mapstore.clear_grip` は telemetry_node も呼ぶが、**こちらでも消す**。
        走行中は planner が学習値を持っており、次に `_grip_save()` が走ると
        消したファイルをそのまま書き戻すため（telemetry_node → `auto/ctrl` →
        ここ、の順は保証されない）。地図・経路・経由点・仕上げた経路の写しには触らない。

        消したあとは `_grip_load(name)` で、その地図を初めて読んだときと同じ状態
        （同定値、または路面の記録があればそこ）から始め直す。`_grip_name` を
        いったん空にするのは、`_grip_load` の冒頭の `_grip_save()` に**今の古い値**を
        書かせないため。
        """
        mapstore.clear_grip(name)
        if name != getattr(self, "_grip_name", ""):
            return
        self._grip_name = ""
        self._grip_load(name)

    def _submit_line(self, p: dict[str, float]) -> None:
        """読み込んだ地図の中心線から、今の設定でラインを引き直す（ワーカーへ投げる）。"""
        cl = self._loaded_centerline_xy
        if not self._reline_on_load or cl is None or len(cl) < 20:
            return
        g = self.slam.grid
        self._drop_job("_line_job")
        kw = self._grip_line_kw()
        self._grip_line = self._grip_learned() if kw is not None else None
        self._line_job = submit_job(
            _optimize_line, g.trinary().copy(), g.resolution, tuple(g.origin),
            np.asarray(cl).copy(), dict(p), self.vehicle, True, kw, self._may_parallel(), self._us_k(p))
        self._line_built = line_key(p)

    def _may_parallel(self) -> bool:
        """経路の仕上げをコア2つで回してよいか（`line_kwargs` の `parallel`）。車が動く段階
        （地図作成・走行・迂回・駐車）では使わない。計算の途中で走り出せば、その計算の間だけは2つ使う"""
        return self.phase not in MOVING_PHASES

    def _drop_job(self, name: str) -> None:
        """ワーカーの計算の結果を捨てる。まだ始まっていなければ取り消す（ワーカーは1本なので、
        古い計算が列に残っていると新しい計算がそのぶん待たされる）。"""
        job = getattr(self, name, None)
        if job is not None:
            job.cancel()
        setattr(self, name, None)

    def _poll_line(self) -> None:
        """地図の読み込みで引き直したラインができていれば差し替える（`request_load`）。"""
        job = self._line_job
        if job is None or not job.done():
            return
        self._line_job = None
        try:
            self._line_next = job.result()
        except Exception as e:                      # noqa: BLE001  今のラインで走り続ける
            self._load_error = f"ラインを引き直せなかった（今のラインで走る）: {e}"
            return
        if self._grip_line is not None and self._grip_worse(self.path, self._line_next):
            self._line_next = None                  # 学習値で引いた線が曲がり切れない。今の線のまま
            return
        self._load_error = ""
        if self.phase != RACE or self.path is None:
            self._adopt_line()                      # まだ走っていない。その場で差し替える

    def _adopt_line(self) -> None:
        new, self._line_next = self._line_next, None
        if new is None:
            return
        self.path = new
        self._hint = -1
        self._prev_idx = -1
        self._speed_key = None
        self._map_dirty = True
        self._grip_quiet(self._grip_gate_t, "線を乗り換えた直後")
        self._grip.new_line()

    def _try_adopt_line(self, vs: VehicleState, p: dict[str, float]) -> None:
        """裏で引き直したラインへ、**乗り移れる場所に来たら**差し替える（RACE 中）。

        ★ できた瞬間には差し替えない。新旧の線は数十cm 離れている所があり、3m/s で走って
        いる途中に足元の経路が横へ跳ぶ（sim.bench で横偏差の最大 26〜33cm が出ていたのはこれ）。
        新しい線が今の姿勢のすぐそばを同じ向きで通り、そこでの速度が今の車速から無理なく
        つながる所（新旧の線は1周に何度か交わる）まで待つ。止まっていればすぐ差し替える。
        """
        new = self._line_next
        if new is None or self._avoid is not None:
            return
        if abs(vs.speed) > 0.1:
            if new.v is None or self._line_next_key != self._skey(p):
                new = self._line_next = rl_mod.retime(new, **self._spd(p, new))
                self._line_next_key = self._skey(p)
            x, y, yaw = self.slam.pose_now(vs)
            j = nearest_index(new, x, y)
            if (math.hypot(new.xy[j, 0] - x, new.xy[j, 1] - y) > _ADOPT_DIST
                    or _heading_err(new, j, yaw) > _ADOPT_YAW
                    or vs.speed > float(new.v[j]) + 0.3):
                return
            self._adopt_line()
            self._hint = j
            self._retime(p)
            return
        self._adopt_line()

    def request_locate_hint(self, x: float, y: float) -> None:
        old, self._loc_hint = self._loc_hint, (x, y)
        self._loc_hint_t = time.monotonic()
        if (old is not None and math.hypot(x - old[0], y - old[1]) <= _LOC_HINT_SAME_M
                and (self._localizer is not None or self._loc_cands is not None)):
            return                 # 同じ点の再クリック。進行中の探索は捨てない
        self._loc_hint_stage = 0
        self._localizer = None     # 探索中なら絞り込んでやり直す
        self._loc_cands = None

    # ── 本体 ──

    def plan(self, scan: Scan, vs: VehicleState | None,
             p: dict[str, float], dt: float) -> AutoState:
        st = self._plan(scan, vs, p, dt)
        st.accel_limit = self._ramp(p, st.accel_limit)
        return st

    def _ramp(self, p: dict[str, float], ramp: float) -> float:
        """STM32 へ送る目標車速のランプ [m/s²]（0 = 指定なし）を、今の加速・減速の上限で締める。

        ランプの天井 `[safety] cmd_accel_limit_m_s2` は学習の天井でもあるので、実際に出せる値より高い。指定なしのまま停止・見失い・前兆で車速を一気に下げると、その傾きで下がって
        後輪がロックする（fwsim でランプ 4.0 のロック 0.49s、3.0 で 0.08s）。走りの上限（学習中は学習値、
        `_lim`）の `_RAMP_MARGIN` 倍で頭打ちにする（前倒しの指令が計画の傾きを少し超えるぶん）。"""
        top = auto_ramp(self.vehicle, self._lim(p))
        return top if ramp <= 0.0 else min(ramp, top)

    def _plan(self, scan: Scan, vs: VehicleState | None,
              p: dict[str, float], dt: float) -> AutoState:
        st = AutoState(mode=self.id, planner=self.name, phase=self.phase)
        self._dt = dt
        self._last_p = p
        self._tick_ctx = self._tick_path = None
        self._speed_now = vs.speed if vs is not None else 0.0
        self._last_vs = vs
        self._yaw_rate_now = vs.yaw_rate if vs is not None else 0.0
        self._poll_line()

        if vs is None:
            st.reason = "車両状態がまだ届いていない"
            return st

        if self._freeze_iter is not None:
            # 地図の確定の途中。追跡は止める（地図は最後にまとめて差し替わる）
            self.slam.idle(yaw_rate=vs.yaw_rate, speed=vs.speed)
            st.pose_x, st.pose_y, st.pose_yaw = self.slam.pose
            st.laps = self.laps
            return self._freeze_step(st)

        if self.phase == LOCATE and not self._load_failed:
            # ★ 姿勢が分かるまで追跡（`slam.update`）は回さない。回しても毎周期「見失い」で、
            #   3周期目からは探し直しの総当たりまで走って結果は捨てられる（LOCATE の
            #   `plan()` の6割）。姿勢は `_locate` が `set_pose` で入れる
            self.slam.idle(yaw_rate=vs.yaw_rate, speed=vs.speed)
            st.pose_x, st.pose_y, st.pose_yaw = self.slam.pose
            st.laps = self.laps
            return self._locate(st, scan, p)

        # ★ 回頭はジャイロ、前進は`speed`（射影済み・ローパス済みの値）。
        #   `wheel_speed[]`は低速でばたつくので渡してはいけない
        if self.phase == EXPLORE:
            # 確定した後は替えない（ラインと地図が食い違う）
            self.slam.set_wall_weight(p.get("wall_weight", WALL_HIT_WEIGHT))
        u = self.slam.update(scan, dt, yaw_rate=vs.yaw_rate, speed=vs.speed)
        st.pose_x, st.pose_y, st.pose_yaw = u.pose.x, u.pose.y, u.pose.yaw
        st.match_score = u.score
        st.match_hits = self.slam.wall_hits
        st.lap_progress = self.slam.lap_progress()
        st.laps = self.laps

        if self._load_failed:
            st.reason = f"{self._load_error}。地図を選び直すか、自動運転を解除してください"
            return st
        if self.phase == LOCATED:
            return self._located(st, u.lost)
        if self.phase == EXPLORE:
            return self._explore(st, scan, vs, p, dt, u.lost)
        if self.phase == BUILD:
            return self._build(st, p)
        if self.phase == DONE:
            return self._done(st)
        self._hit_now = False
        self._watch_blank(scan)
        self._wd_note = ""
        if self._watch_pose(st, scan, u, p):
            u = u._replace(lost=False)
        st = self._race(st, scan, vs, p, u.lost)
        if self._wd_note:
            st.reason = f"{self._wd_note}・{st.reason}"
        self._record_state(st, p)
        self._signal_step(st)
        # 速度を追従の値より抑えた（障害物・推測航法など）・制動するなら、目標車速のランプは
        # 指定しない（＝STM32 の上限で動かす。プロファイルの緩い傾きのままだと減速が遅れる）
        if st.brake or not st.ready or st.target_speed < self._tick_raw - 1e-6:
            # 横グリップの前兆で落としている間だけは、落とす速さを指定する（`_grip_cap`）
            g = self._grip_cap() if self._grip_capped and st.ready and not st.brake else None
            st.accel_limit = g[1] if g is not None else 0.0
        self._arm_tick(st, p)
        return st

    def _record_state(self, st: AutoState, p: dict[str, float]) -> None:
        """記録（MCAP）から判断を追うための内部状態を `AutoState` に載せる（RACE 段）。GUI は使わない。

        - 追い抜き（`nav/overtake.py`）の判定と先行車。使っていない（`overtake`・`obstacle_avoid` が 0）間は空
        - アンダーステアの学習（`nav/understeer.py`）の K と舵の上限の横加速度を `grip` に（`us_learn` が 1 の間だけ）
        """
        if p.get("overtake", 0) > 0 and p.get("obstacle_avoid", 0) > 0:
            st.overtake = self._ot_status
            st.avoid_ms = round(self._avoid_ms, 2)
            lead = self._ot_lead
            if lead is not None:
                st.ot_lead_s = round(float(lead.s_lo), 3)
                st.ot_lead_d = round(0.5 * (float(lead.d_lo) + float(lead.d_hi)), 3)
                st.ot_lead_u = round(float(lead.u), 3)
        if p.get("us_learn", 0) > 0:
            us = self._us
            st.grip = {**st.grip, "us_k": round(us.k, 6), "us_ready": 1.0 if us.ready else 0.0,
                       "us_lock": round(us.a_lock or 0.0, 3)}

    # ── 点群の合間の追従 ──

    def _arm_tick(self, st: AutoState, p: dict[str, float]) -> None:
        """この周期の判断が「経路を追っているだけ」なら、点群の合間も追従を更新できるようにする。

        制動・停止・Hybrid A*・経路に乗る前の判断は 10Hz のまま（`_tick_ctx` が `None`）。
        速度を抑えた理由（推測航法・MD の異常・障害物の手前）は、抑えた値を上限として持ち越す。
        """
        path = self._tick_path
        if (path is None or p["tick"] <= 0 or not st.ready or st.brake or st.launch
                or self.phase != RACE):
            return
        # 横グリップの前兆で落とした値は持ち越さない（`tick` が 100Hz の最新の値を直に読む）
        cap = (st.target_speed if st.target_speed < self._tick_raw - 1e-6 and not self._grip_capped
               else math.inf)
        self._tick_ctx = (path, p, cap, self._hint)

    def tick(self, vs: VehicleState | None) -> tuple[float, float | None, float] | None:
        """点群の合間（`planning_node` の 50Hz の定期送信）に舵と速度を計算し直す。

        姿勢は直近の SLAM の結果を車速とジャイロで今へ進めたもの。**追従だけ**をやり直す
        （障害物・自己位置の判断は `plan()` のまま）。戻り値は `(舵角, 目標速度, 目標車速のランプ)`、
        更新しないなら `None`。目標速度が `None` なら速度は `plan()` の値のまま。ランプ 0 は指定なし。
        """
        ctx = self._tick_ctx
        if ctx is None or vs is None:
            return None
        path, p, cap, hint = ctx
        pose = self.slam.pose_now(vs)
        pp = self._follow(path, pose, vs, p, pursuit_config(p, self.vehicle), hint)
        if not path.closed or p["speed_ff"] <= 0:
            return pp.steer, None, self._ramp(p, 0.0)   # 停止点へ向かう経路の速度は `plan()` が決める
        speed, ramp = self._speed_cmd(path, pp.index, pose, vs, p)
        sat = self._cross_cap(pp, path, vs, p)
        if speed > sat:
            speed, ramp = sat, 0.0
        if speed > cap:
            speed, ramp = cap, 0.0                 # 抑えた値へは STM32 の上限で向かう
        g = self._grip_cap()
        if g is not None and g[0] < speed:
            return pp.steer, g[0], self._ramp(p, g[1])     # 横グリップの前兆（`nav/grip.py`）
        return pp.steer, speed, self._ramp(p, ramp)

    def _cross_cap(self, pp, path: rl_mod.RaceLine | None, vs: VehicleState, p: dict[str, float]) -> float:
        """経路から壁の側へ外れているときの速度の上限 [m/s]（掛からなければ inf。`_SAT_CROSS_FRAC`）。
        経路に乗るまで（`_joined` でない）は掛けない（合流の一時経路・`_join_cap` が受け持つ）。"""
        if not self._joined:
            return math.inf
        if abs(pp.cross_track) >= _SAT_CROSS_FRAC * self._side_margin(path, pp.index, pp.cross_track, p):
            return max(p["v_min"], _SAT_SLOW * abs(vs.speed))
        return math.inf

    def _side_margin(self, path: rl_mod.RaceLine | None, i: int, cross: float, p: dict[str, float]) -> float:
        """経路の点 `i` で、横偏差 `cross`（左が正）の側の壁からの余裕 [m]（`raceline.side_margins`。カーブの内側・
        外側で別。直線は小さい方）。経路が無ければ内外の小さい方。"""
        m_in, m_out = wall_margins(p)
        if path is None or len(path) < 3 or not 0 <= i < len(path) or abs(m_in - m_out) < 1e-9:
            return min(m_in, m_out)
        key = (id(path.xy), m_in, m_out)
        if self._side_cache is None or self._side_cache[0] != key:
            step = path.length / (len(path) if path.closed else max(1, len(path) - 1))
            self._side_cache = (key, rl_mod.side_margins(path.xy, path.closed, step, m_in, m_out))
        ml, mr = self._side_cache[1]
        return float(ml[i] if cross >= 0.0 else mr[i])

    def _speed_cmd(self, path: rl_mod.RaceLine, index: int, pose, vs: VehicleState,
                   p: dict[str, float]) -> tuple[float, float]:
        """`(目標速度 [m/s], 目標車速のランプ [m/s²])`（`nav/speedctl.py`）。ランプ 0 は指定なし。

        STM32 の加速度フィードフォワードが有効（`Vehicle.speed_ff_firmware`、★v0.21）なら、
        プロファイルの速度とその傾きをそのまま渡す（`speedctl.ref_command`）。無効なら、速度PIの
        遅れを Pi 側で見込んで前倒しした目標速度（`speedctl.SpeedFF`、ランプは指定しない）。
        """
        j = nearest_index(path, pose[0], pose[1], index, window=8)
        pos = speedctl.arc_index(path, j, pose[0], pose[1])
        t = int(vs.t_capture)
        dt = (t - self._sff_t) / 1e9 if self._sff_t and t else 0.0
        self._sff_t = t
        cfg = speedctl.config_from_vehicle(self.vehicle, k_fb=p["speed_fb"], cmd_delay_s=self._cmd_delay())
        # 今ここで前へ使ってよい加速度（摩擦円の残り）
        n = len(path)
        kap = float(np.abs(path.kappa[j])) if len(path.kappa) == n else 0.0
        lim = self._lim(p)
        # 横の限界（摩擦円の半径）。学習していればその場所の値、していなければ同定値
        grip = self._grip_levels(path)
        grip = grip[1] if grip is not None else None
        a_grip = float(grip[j]) if grip is not None else fixed_grip(p, self.vehicle)
        if self._grip_on:
            if self._ref_acc_src is not path.v:
                self._ref_acc, self._ref_acc_src = speedctl.path_accel(path), path.v
            if self._ref_k_src is not path.xy:
                # プロファイルと同じ曲率（`raceline.speed_kappa`）で、計画の横の使い具合を出す
                self._ref_k, self._ref_k_src = rl_mod.speed_kappa(path.xy, path.closed), path.xy
            self._grip_ax = float(self._ref_acc[j])
            self._grip_vp = speedctl._lerp(path.v, pos, path.closed)
            k_s = float(self._ref_k[j]) if len(self._ref_k) == n else kap
            self._grip_u = float(path.v[j]) ** 2 * k_s / max(a_grip, 1e-6)
        # 横の使い具合は、線の曲率から出す値と実測（ヨーレート × 車速）の大きい方。線より強く曲がっている
        # （線から外れて戻る・舵の遅れ・リアが出始めた）ときは、実際に使っている横のぶん前へ使える力が減る
        u = max(max(vs.speed, 0.0) ** 2 * kap, abs(float(vs.speed) * float(vs.yaw_rate))) / max(a_grip, 1e-6)
        if self._grip_on and self._grip.map.acc:
            a_room = rl_mod.env_at(self._grip.map.acc, u)      # 学習した包絡のその横の使い具合の値
        else:
            a_room = lim.a_accel * math.sqrt(max(0.0, 1.0 - u * u))
        self._grip_catch = vs.speed < float(path.v[j]) - _CATCH_UP_GAP
        if self._grip_catch:
            # 車速がプロファイルよりずっと低い（迂回の後・走り出し・減速の後）。今の車速から
            # 摩擦円の中で追いつく速度へ置き換えてから前倒しする（`speedctl.catch_up`）
            local = speedctl.catch_up(path, j, vs.speed, a_accel=lim.a_accel,
                                      a_grip=grip if grip is not None else fixed_grip(p, self.vehicle))
            if self.vehicle.speed_ff_firmware:
                return _room_cap(speedctl.ref_command(local, pos, vs.speed, lead_s=self._ref_lead(),
                                                      catch_s=self.vehicle.speed_loop_tau_s), vs.speed, a_room)
            return self._sff_catch.command(local, pos, vs.speed, dt, cfg, a_room=a_room), 0.0
        if self.vehicle.speed_ff_firmware:
            if self._ref_acc_src is not path.v:
                self._ref_acc, self._ref_acc_src = speedctl.path_accel(path), path.v
            return _room_cap(speedctl.ref_command(path, pos, vs.speed, lead_s=self._ref_lead(),
                                                  acc=self._ref_acc, catch_s=self.vehicle.speed_loop_tau_s),
                             vs.speed, a_room)
        return self._sff.command(path, pos, vs.speed, dt, cfg, a_room=a_room), 0.0

    def _cmd_delay(self) -> float:
        """指令を決めてから STM32 が受理するまでの時間 [s]: 次の指令までの半周期（`CMD_HZ`）＋
        通信（同定の遅延試験）。"""
        return 0.5 / CMD_HZ + cmd_latency(self.vehicle)

    def _ref_lead(self) -> float:
        """指令を決めてからフィードフォワードのトルクに効くまでの時間 [s]: `_cmd_delay` ＋STM32 が
        目標車速の傾きに掛けるローパスの時定数（`Vehicle.speed_ff_filter_s`）。どれも実測か既知の
        定数で、合わせ込む係数は無い。"""
        return self._cmd_delay() + self.vehicle.speed_ff_filter_s

    # ── EXPLORE ──

    def _explore(self, st: AutoState, scan: Scan, vs: VehicleState,
                 p: dict[str, float], dt: float, lost: bool) -> AutoState:
        lap_msg = ""
        lap_done, explore_done = self._check_lap(p)
        if explore_done:
            # ループ閉じの最適化と地図の焼き直しは 360 キーフレームで約 2 秒かかる。
            # `plan()` を止めないよう、1周期に少しずつ進める（`_freeze_step`）
            self._freeze_iter = self.slam.freeze_steps(FREEZE_CHUNK)
            return self._freeze_step(st)
        if self._overrun is not None:
            d0, n0 = self._overrun
            lap_msg = (f"出発点を越えて継ぎ目を照合している（ループ閉じ "
                       f"{self.slam.loop_closures - n0}/{LAP_OVERRUN_LOOPS}本・"
                       f"{self.slam.distance - d0:.1f}/{LAP_OVERRUN_MAX_M:.0f}m）")
        elif lap_done:
            lap_msg = f"{self.laps}周目を検出した"

        if not self._engaged:
            return self._explore_manual(st, vs, p, dt, lost, lap_msg)

        fp = FollowTheGap.merged({
            "max_speed": p["explore_speed"],
            "gap_min": p["explore_gap_min"],
            "bubble_m": p["explore_bubble"],
        })
        sub = self.ftg.plan(scan, vs, fp, dt)

        st.ready = sub.ready
        st.brake = sub.brake
        st.target_speed = sub.target_speed
        st.target_steer = sub.target_steer
        st.heading = sub.heading
        st.gap_start_deg = sub.gap_start_deg
        st.gap_end_deg = sub.gap_end_deg
        st.bubble_start_deg = sub.bubble_start_deg
        st.bubble_end_deg = sub.bubble_end_deg
        st.free_ahead = sub.free_ahead
        st.nearest = sub.nearest
        st.nearest_deg = sub.nearest_deg
        st.valid_ratio = sub.valid_ratio

        want = int(p["explore_laps"])
        head = f"地図作成 {self.laps}/{want}周（{st.lap_progress:.2f}周ぶん回頭）"
        if self.slam.grid.out_of_bounds > OUT_OF_BOUNDS_WARN:
            head += f"・★地図からはみ出している（{self.slam.grid.out_of_bounds}本）"
        if lost:
            st.reason = f"{head}・自己位置を見失っている"
        elif lap_msg:
            st.reason = f"{head}・{lap_msg}"
        else:
            st.reason = f"{head}・{sub.reason}"
        return st

    def _freeze_step(self, st: AutoState) -> AutoState:
        """地図の確定（`Slam2dNav.freeze_steps`）を1段進める。終われば BUILD へ。
        確定の間は追跡（`slam.update`）を回さず、指令は出さない（`ready=False`）。"""
        try:
            next(self._freeze_iter)
            st.reason = "地図を確定している（ループ閉じの反映）"
            return st
        except StopIteration:
            self._freeze_iter = None
        self.phase = st.phase = BUILD
        self._build_step = 0
        st.reason = "地図を確定した。経路を作っている"
        return st

    def _explore_manual(self, st: AutoState, vs: VehicleState, p: dict[str, float], dt: float,
                        lost: bool, lap_msg: str) -> AutoState:
        """人のラジコンで地図を作っている（自動運転に入っていない EXPLORE）。

        指令は出さない（`ready=False`。MANUAL の指令はそのまま STM32 へ行く）。SLAM は
        `plan()` の冒頭で走り方に関係なく更新されているので、ここは案内を出すだけ。
        周回の自動判定もそのまま効き、出発点へ戻れば BUILD へ進む。
        """
        moving = abs(vs.steer_actual - self._prev_steer) > math.radians(1.0)
        self._prev_steer = vs.steer_actual
        if abs(vs.speed) < 0.03 and moving:
            self._still_steer_t += dt
        else:
            self._still_steer_t = max(0.0, self._still_steer_t - dt)

        want = int(p["explore_laps"])
        head = (f"手動で地図作成 {self.laps}/{want}周（{st.lap_progress:.2f}周ぶん回頭）。"
                f"ラジコンで{want}周走って出発点へ戻るか、『地図を確定』を押す")
        notes = []
        if self.slam.grid.out_of_bounds > OUT_OF_BOUNDS_WARN:
            notes.append(f"★地図からはみ出している（{self.slam.grid.out_of_bounds}本）")
        if lost:
            notes.append("自己位置を見失っている（ゆっくり走る）")
        if self._still_steer_t > 2.0:
            notes.append("★停車中の据え切りはステアMDが過熱する。走りながら切る")
        if lap_msg:
            notes.append(lap_msg)
        st.reason = "・".join([head] + notes)
        return st

    def _check_lap(self, p: dict[str, float]) -> tuple[bool, bool]:
        if self._freeze_requested:
            self._freeze_requested = False
            if self._overrun is None:       # 走り足しの途中なら周回はもう数えてある
                self._lap_idx.append(len(self.slam.trajectory))
                self.laps = max(1, self.laps)
            self._overrun = None
            return True, True
        if self._overrun is not None:
            d0, n0 = self._overrun
            if (self.slam.loop_closures - n0 >= LAP_OVERRUN_LOOPS
                    or self.slam.distance - d0 >= LAP_OVERRUN_MAX_M):
                self._overrun = None
                return False, True
            return False, False
        if not self.slam.trajectory:
            return False, False

        want = int(p["explore_laps"])
        target = self.laps + 1
        ok = (self.slam.lap_progress() >= LAP_TURN_RATIO * target
              and self.slam.distance >= LAP_MIN_DIST * target
              and self._near_start())
        self._lap_hits = self._lap_hits + 1 if ok else 0
        if self._lap_hits < LAP_CONFIRM:
            return False, False

        self._lap_hits = 0
        self.laps += 1
        self._lap_idx.append(len(self.slam.trajectory))
        if self.laps >= want:
            # すぐには確定せず、出発点を越えて継ぎ目のループ拘束を取る（`LAP_OVERRUN_*`）
            self._overrun = (self.slam.distance, self.slam.loop_closures)
        return True, False

    def _near_start(self) -> bool:
        sx, sy, syaw = self.slam.trajectory[0]
        x, y, yaw = self.slam.pose
        if math.hypot(x - sx, y - sy) > LAP_NEAR_M:
            return False
        d = (yaw - syaw + math.pi) % (2.0 * math.pi) - math.pi
        return abs(math.degrees(d)) <= LAP_YAW_DEG

    # ── BUILD ──

    def _build(self, st: AutoState, p: dict[str, float]) -> AutoState:
        if self._build_error:
            st.reason = self._build_error
            return st
        try:
            if self._build_step == 0:
                traj = self._last_lap()
                if len(traj) < 20:
                    raise ValueError(f"軌跡が短すぎる（{len(traj)}点）")
                self.centerline = cl_mod.build(
                    self.slam.grid, traj, step=PATH_STEP,
                    max_width=MAX_TRACK_WIDTH)
                self._build_step = 1
                self._map_dirty = True
                st.reason = "経路を作っている 1/2（中心線）"
                return st

            assert self.centerline is not None
            if self._build_job is None:
                g = self.slam.grid
                self._build_job = submit_job(
                    _optimize_line, g.trinary().copy(), g.resolution, tuple(g.origin),
                    self.centerline, dict(p), self.vehicle, False)   # 仕上げは走り出してから
            if not self._build_job.done():
                st.reason = "経路を作っている 2/2（レーシングライン）"
                return st
            job, self._build_job = self._build_job, None
            self.path = job.result()
            self._speed_key = speed_key(p)
        except Exception as e:                      # noqa: BLE001
            self._build_error = f"経路を作れなかった: {e}"
            st.reason = self._build_error
            return st

        self.phase = st.phase = DONE
        self._hint = -1
        self._map_dirty = True
        self._saved_map_name = self._auto_save_map()
        self._active_map_name = self._saved_map_name
        base = (f"経路ができた（{len(self.path)}点・"
                f"1周 {self.path.length:.1f}m・"
                f"{self.path.v.min():.2f}〜{self.path.v.max():.2f} m/s）。")
        if self.path.short:
            base += "★道が狭く、車体と壁の余裕を確保できない所がある。"
        elif self.path.unknown_short:
            base += UNKNOWN_SHORT_NOTE
        st.reason = base + (
            f"地図を『{self._saved_map_name}』として保存した。"
            "レーシングライン走行で開始してください"
            if self._saved_map_name else self._save_error)
        return st

    def _auto_save_map(self) -> str:
        """BUILD完了時に自動で地図を保存する。名前は日時から生成する。

        `mapstore.save_map()`は`slam2d`を知らない純粋なファイルI/O層——
        ここは`Slam2dRaceLine`自身が`OccGrid`/`RaceLine`を直接持っているので、
        `telemetry_node._maps_save()`のような`AutoMap`往復（pack/unpack）を
        経由せず呼べる。失敗しても例外は投げない（保存できなくても地図作成
        自体は完了しているので、`DONE`段の判断は続けられるべき）。
        """
        name = time.strftime("course_%Y%m%d_%H%M%S")
        try:
            g = self.slam.grid
            # 経路が無くても地図は保存する（`slam2d_route` が経路を作れなかったとき。
            # ラインが空の地図は `slam2d_route` でだけ読める）
            mapstore.save_map(
                name, resolution=g.resolution, origin_x=g.origin[0], origin_y=g.origin[1],
                trinary=g.trinary(),
                centerline_xy=(self.centerline.xy if self.centerline is not None
                              else np.zeros((0, 2))),
                raceline_xy=self.path.xy if self.path is not None else np.zeros((0, 2)),
                raceline_v=self.path.v if self.path is not None else np.zeros(0))
        except Exception as e:                      # noqa: BLE001
            self._save_error = f"地図の自動保存に失敗: {e}"
            return ""
        return name

    # ── DONE ──

    def _done(self, st: AutoState) -> AutoState:
        """地図と経路ができて保存済み。**人間が「レーシングライン走行」を
        押すまでここで待つ。** BUILD完了直後に自動でRACEへ進まないのは、
        地図内の好きな場所へ車を動かし直す間を作るため——
        「レーシングライン走行」を押すと`request_load()`が呼ばれ、
        `LOCATE`（自己位置復元）から始まる。
        """
        if not self._saved_map_name:
            st.reason = (f"経路はできたが、{self._save_error or '地図を保存できていない'}。"
                         "地図パネルから手動で保存してください")
            return st
        st.reason = (f"地図『{self._saved_map_name}』を保存した。"
                     "レーシングライン走行で開始してください（車を動かしてもよい）")
        return st

    def _last_lap(self) -> np.ndarray:
        traj = self.slam.trajectory_array()
        if len(self._lap_idx) >= 2:
            a, b = self._lap_idx[-2], self._lap_idx[-1]
            if b - a >= 20:
                return forward_traj(traj[a:b])
        return forward_traj(traj)

    # ── LOCATE ──

    def _locate(self, st: AutoState, scan: Scan, p: dict[str, float]) -> AutoState:
        """保存済み地図のどこに車が居るか分からない状態から自己位置を復元する。

        グローバルローカリゼーション（`slam2d.core.localize.GlobalLocalizer`）は
        1周期に候補角度1つぶんしか進めない（計算コストを1周期に収める設計、
        `localize.py`のモジュールdocstring参照）ので、この段の間は車両を
        `ready=False`で静止させたまま複数周期にわたって`step()`を呼び続ける。

        段: 動いていれば待つ → 解く直前の姿勢で照合（1回だけ）→ 粗探索 → 候補を1周期に1つ仕上げる
        → 仕上げた候補から決める。
        """
        crawl = getattr(self, "_crawl_left", 0.0)
        if crawl > 0.0:
            return self._locate_crawl(st, scan, p)
        if self._locate_wait_still(st):
            return st
        pts = self.slam.deskew_scan(scan)
        # ヒントは「クリック→読み込み」の意思なので読み込みでは捨てないが、古いものは使わない
        # （別の地図・別の出発点で、ずっと前のクリックに探索が絞られないように）
        if self._loc_hint is not None and time.monotonic() - self._loc_hint_t > _LOC_HINT_TTL_S:
            self._loc_hint = None
        seeded = self._loc_hint is None and self._locate_seed is not None

        if self._locate_pose is not None and self._loc_cands is None and self._localizer is None:
            guess, self._locate_pose = self._locate_pose, None
            best = self._locate_at_pose(pts, guess, p)
            if best is not None:
                return self._adopt_locate(st, best)

        if self._loc_cands is None and not self._locate_coarse(st, pts, seeded):
            return st
        if not self._locate_refine_one(st, pts):
            return st
        return self._locate_decide(st, seeded, p)

    def _locate_crawl(self, st: AutoState, scan: Scan, p: dict[str, float]) -> AutoState:
        """反応型（FTG）で `_CRAWL_SPEED` 以下で `_crawl_left` だけ進む。進み切ったら止まって探し直す。"""
        self._crawl_left -= abs(self._speed_now) * self._dt
        if self._crawl_left <= 0.0:
            self._crawl_left = 0.0
            self.ftg.reset()
            st.ready, st.brake, st.target_speed = True, True, 0.0
            st.reason = "進み終えた。止まって自己位置を探し直す"
            return st
        fp = FollowTheGap.merged({"max_speed": min(_CRAWL_SPEED, p["explore_speed"]),
                                  "gap_min": p["explore_gap_min"], "bubble_m": p["explore_bubble"]})
        sub = self.ftg.plan(scan, self._last_vs, fp, self._dt)
        st.ready, st.brake = sub.ready, sub.brake
        st.target_speed = min(sub.target_speed, _CRAWL_SPEED)
        st.target_steer = sub.target_steer
        st.reason = f"自己位置の候補を絞るため反応型でゆっくり進む（残り {self._crawl_left:.2f}m）"
        return st

    def _locate_wait_still(self, st: AutoState) -> bool:
        """車が動いている間は探さない。待つなら `st.reason` を書いて True。"""
        if (abs(self._speed_now) > _LOCATE_MOVE_SPEED
                or abs(self._yaw_rate_now) > _LOCATE_MOVE_YAW_RATE):
            # 動いている間は探さない（途中までの候補は別の場所の点群で仕上げたもの）。
            # 動きが続く（_LOCATE_MOVE_CYCLES 周期）なら、止まってから最初からやり直す。
            # 1〜2 周期の微動は探索を進めず待つだけ（捨てない）
            self._loc_move_n += 1
            if self._loc_move_n >= _LOCATE_MOVE_CYCLES:
                self._localizer = None
                self._loc_cands, self._loc_scored = None, []
            st.reason = "自己位置を探している。車が動いている間は待つ（止まってから探索する）"
            return True
        self._loc_move_n = 0
        return False

    def _locate_coarse(self, st: AutoState, pts, seeded: bool) -> bool:
        """粗探索を1周期ぶん進める。終わって候補が揃ったら True（`_loc_cands` に載せる）。
        まだ・候補が無いなら `st.reason` を書いて False。"""
        if self._localizer is None:
            hint = self._loc_hint or self._locate_seed
            radius = (_LOC_HINT_RADII[self._loc_hint_stage] if self._loc_hint is not None
                      else self._locate_seed_r)
            self._localizer = self._new_localizer(pts, hint, radius)
            if self._localizer.done and self._loc_hint is not None:
                self._widen_hint()      # この半径に空きセルが無い。広げて次周期に探す
                self._localizer = None
                st.reason = "自己位置の探索範囲に空きセルが無い。ヒントの探索半径を広げる"
                return False
            if self._localizer.done:
                st.reason = ("自己位置の探索範囲に空きセルが無い。"
                             "地図の選択かクリックしたヒントを見直してください")
                return False

        if not self._localizer.step(pts):
            rtxt = (f"・ヒント半径 {_LOC_HINT_RADII[self._loc_hint_stage]:.1f}m"
                    if self._loc_hint is not None else "")
            st.reason = f"自己位置を探索中（{self._localizer.progress * 100:.0f}%{rtxt}）"
            return False

        cands = self._localizer.candidates(LOCATE_CANDIDATES)
        self._loc_fine = getattr(self._localizer, "fine", False)
        self._localizer = None
        if not cands:
            if seeded:
                self._locate_seed = None      # 種の周りに候補が無い。全域で探し直す
            self._widen_hint()
            st.reason = "自己位置の候補が見つからない"
            return False
        self._loc_cands, self._loc_scored = list(cands), []
        self._loc_scorer = LocateScorer(self.slam.grid)
        return True

    def _new_localizer(self, pts, hint, radius):
        """全域の探索器。C があれば分枝限定法（全域を 1°・4cm で厳密に、`_LOCATE_CHUNKS` 周期で）、無ければ総当たり。"""
        g = self.slam.grid
        if gm_mod.available():
            if self._gmatch is None or self._gmatch.seq != g.seq:
                self._gmatch = gm_mod.GlobalMatcher(g)
            r = radius if radius is not None else (LocalizeConfig().hint_radius if hint is not None else None)
            job = self._gmatch.begin(pts, LOCATE_CANDIDATES, hint=hint, radius=r, chunks=_LOCATE_CHUNKS,
                                     min_score=_LOCATE_MIN_SCORE_BB)
            return _GmLocalizer(job)
        return GlobalLocalizer(g, hint=hint, hint_radius=radius)

    def _locate_refine_one(self, st: AutoState, pts) -> bool:
        """候補を1つ仕上げる。全部仕上げ終わったら True、まだ残っていれば `st.reason` を書いて False。"""
        # ★ 粗探索（0.2m間隔・15°刻み）の得点だけで決めない。上位候補を
        #   それぞれ総当たり＋Gauss-Newton で仕上げ、**全点に対する当たり率と残差RMS**
        #   （`locate_score`）で比べる。粗い尺度では並ぶ候補（オーバルの反対側の直線など）も、
        #   仕上げるとはっきり差がつく（`slam2d/core/localize.py`参照）。
        #   1候補の仕上げは Pi で数十ms かかるので **1周期に1候補**（まとめると
        #   指令が `cmd_deadman_ms` を超えて途切れる。停止中なので点群は変わらない）
        fine = getattr(self, "_loc_fine", False)
        for _ in range(_LOCATE_REFINE_PER_CYCLE if fine else 1):
            if not self._loc_cands:
                break
            c = self._loc_cands.pop(0)
            win = {"trans": gm_mod.REFINE_TRANS, "rot": gm_mod.REFINE_ROT} if fine else {}
            ref = self.slam.refine(pts, Pose2D(c.x, c.y, c.yaw), **win)
            if ref is not None:
                fit = self._loc_scorer.fit(pts, ref.pose, self.slam.lidar_xy)
                self._loc_scored.append((locate_score(ref), locate_score_robust(fit), ref))
        if self._loc_cands:
            st.reason = f"自己位置の候補を仕上げている（残り {len(self._loc_cands)}）"
            return False
        return True

    def _locate_decide(self, st: AutoState, seeded: bool, p: dict[str, float]) -> AutoState:
        """仕上げた候補から自己位置を決める（決められなければ理由を書いて探し直しへ）。"""
        scored, self._loc_cands, self._loc_scored = self._loc_scored, None, []
        if not scored:
            if seeded:
                self._locate_seed = None
            self._widen_hint()
            st.reason = "自己位置の候補を仕上げられなかった"
            return st
        best, why = pick_locate(scored, hinted=self._loc_hint is not None or seeded)
        if why in ("ambiguous", "low") and self._engaged and getattr(self, "_reloc_race", False):
            # 走行の途中で見失った: クリックを待たず、少し這って見える物を変えてから探し直す
            self._locate_seed = None
            self._crawl_left = _CRAWL_M
            st.reason = ("自己位置の候補が絞れない。ゆっくり進んで探し直す" if why == "ambiguous"
                         else "自己位置が見つからない。ゆっくり進んで探し直す")
            return st
        if why == "ambiguous":
            if seeded:
                self._locate_seed = None
            st.reason = ("自己位置の候補が複数あり絞り込めない"
                         "（左右対称・繰り返し形状の疑い）。"
                         "地図パネルをタップしておおよその位置を教えてください")
            return st
        if best is None or best.inlier < p["min_score"]:
            if seeded:
                self._locate_seed = None      # 種が外れている。全域で探し直す
            self._widen_hint()
            top = max(scored, key=lambda t: max(t[0], t[1]))
            st.reason = (f"自己位置が見つからない（最良の当たり率 {top[2].inlier:.2f}・"
                         f"点数 {max(top[0], top[1]):.2f}）。車の周りの障害物を離すか、"
                         "地図パネルをタップして位置を教えてください")
            return st
        return self._adopt_locate(st, best)

    def _widen_hint(self) -> None:
        """ヒントで絞った探索が外れたとき、次の周期から半径を広げる。最後の段で外れたらヒントを捨てて全域へ。
        （`ambiguous` は広げても悪化するだけなので呼ばない。地図のタップを促す）"""
        if self._loc_hint is None:
            return
        self._loc_hint_stage += 1
        if self._loc_hint_stage >= len(_LOC_HINT_RADII):
            self._loc_hint = None
            self._loc_hint_stage = 0

    def _locate_at_pose(self, pts, guess: tuple[float, float, float], p: dict[str, float]):
        """`guess` の周りだけを照合し、地図に十分合って `guess` から大きく動いていなければ結果を返す（`None` = 外れ）。"""
        ref = self.slam.refine(pts, Pose2D(*guess))
        if ref is None:
            return None
        fit = LocateScorer(self.slam.grid).fit(pts, ref.pose, self.slam.lidar_xy)
        best, _ = pick_locate([(locate_score(ref), locate_score_robust(fit), ref)], hinted=True)
        if best is None or best.inlier < p["min_score"]:
            return None
        x, y, yaw = best.pose
        dyaw = math.atan2(math.sin(yaw - guess[2]), math.cos(yaw - guess[2]))
        if math.hypot(x - guess[0], y - guess[1]) > _LOCATE_POSE_TOL_M or abs(dyaw) > _LOCATE_POSE_TOL_RAD:
            return None
        return best

    def _adopt_locate(self, st: AutoState, best) -> AutoState:
        """`_locate` で決めた姿勢を採り、LOCATED（engage 中なら RACE）へ進む。"""
        self.slam.set_pose(*best.pose)
        # ★ `st.match_score`は`plan()`冒頭の`slam.update()`（古い姿勢からの追跡で未知の領域を指して
        #   失敗する）の値のまま残っている。求め直した値に置き換えないとRACEへ切り替わった瞬間だけ「一致度0」になる
        st.match_score = best.inlier
        st.pose_x, st.pose_y, st.pose_yaw = best.pose
        if not self._engaged:
            # 「自己位置を特定」だけ押された。走り出さず、人が「走行を開始」を押すのを待つ
            self.phase = st.phase = LOCATED
            self._locate_seed = None
            self._locate_seed_r = None
            self._loc_hint = None
            self._located_lost = 0
            self._map_dirty = True
            st.reason = f"自己位置を特定した（一致度 {best.inlier:.2f}）。『走行を開始』で出発する"
            return st
        self._begin_race(st)
        st.reason = f"自己位置を復元した（一致度 {best.inlier:.2f}）。走行を開始する"
        return st

    def _begin_race(self, st: AutoState) -> None:
        """`LOCATE`/`LOCATED`から`RACE`へ入る（走り出しの状態を初期化する）。"""
        self.phase = st.phase = RACE
        self._opp_trail = []             # 覚えた相手の線は地図の座標。別の地図・走り出し前のものは捨てる
        self._ot_spread, self._ot_spread_t = None, -math.inf
        self._reloc_race = False
        self._crawl_left = 0.0
        self._kidnap_suspect = False
        self._wd_job = None
        self._locate_seed = None
        self._locate_seed_r = None
        # クリックのヒントは使い切り（残すと、次に読む別の地図の探索までその周りに絞る）
        self._loc_hint = None
        self._prev_idx = -1
        self._lap_s = 0.0
        self._lap_gate = None
        self._lap_frac = -1.0
        self._hint = -1
        self._joined = False
        self._join_tried = False
        self._join_ok = False
        self._off_t = 0.0
        self._rejoins = 0
        self._map_dirty = True

    def _located(self, st: AutoState, lost: bool) -> AutoState:
        """自己位置を特定済みで走行開始を待つ。追跡は回し続け（他車が動いても地図に対して追える）、
        見失い続けたら今の姿勢を種に`LOCATE`からやり直す。自動運転に入ったら`RACE`へ。"""
        st.ready = False
        self._located_lost = self._located_lost + 1 if lost else 0
        if self._located_lost >= LOCATED_LOST_CYCLES:
            self._back_to_locate()
            st.phase = LOCATE
            st.reason = "自己位置を見失った。探し直す"
            return st
        if self._engaged:
            self._begin_race(st)
            st.reason = "走行を開始する"
            return st
        st.reason = "自己位置を特定済み。『走行を開始』で出発する"
        return st

    # ── RACE ──

    def _race(self, st: AutoState, scan: Scan, vs: VehicleState,
              p: dict[str, float], lost: bool) -> AutoState:
        if self.phase == DETOUR:
            return self._detour_step(st, scan, vs, p)
        if self.path is None:
            st.reason = "経路がまだ無い"
            return st
        # ★ `line_margin` はラインの形を決める。走行中に変えたら引き直す（速度だけ作り直すと、
        #   障害物の帯と回避の余裕は新しい値をすぐ使うので表示・線・判定が食い違う）。
        #   できるまでは今のラインで走る
        self._grip_begin(vs, p)
        if (self._line_built is not None and self._line_job is None
                and (line_key(p) != self._line_built or self._grip_line_stale())):
            self._submit_line(p)
        self._try_adopt_line(vs, p)
        self._retime(p)

        coasting = self._localization_ok(st, lost, p)
        if coasting is None:
            return st

        pose = self.slam.pose
        if not self._joined and not self._join_tried and self._avoid is None:
            # 走り出し・乗り直し: 今の位置と向きから経路へ合流する一時経路を引き、周回と同じ速度の計画で乗りに行く
            self._join_tried = True
            self._join_ok = self._join_back(self.path, p)
        pp, hit, dist = self._track(st, scan, vs, p, self.path, pose)
        self._count_lap(self.path, pp.index)
        st.laps = self.laps

        if self._off_route(st, pp, vs, p, self.path):
            return st

        st.ready = True
        st.target_speed = pp.speed
        st.free_ahead = dist if hit is not None else math.inf
        self._join_cap(st, pp, self._avoid_path or self.path, pose, p)
        st.target_speed = min(st.target_speed, self._cross_cap(pp, self._tick_path or self.path, vs, p))
        if coasting:
            st.target_speed = min(st.target_speed, p["coast_speed"])
        if self._low_batt(st, vs, p):
            return st
        md_note = self._md_fault(st, vs, p)
        if md_note is None:
            return st

        if self._obstacle_response(st, hit, dist, vs, p, self.path, pp.index):
            return st

        st.launch = self._launch_ok(st, vs, hit, coasting, md_note, p)
        grip_note = self._grip_end(st, vs, p, self.path, pp, hit, coasting, md_note)
        st.reason = (f"{self.laps}周走行中・速度 {st.target_speed:.2f} m/s・"
                     f"横偏差 {pp.cross_track * 100:+.0f}cm"
                     + ("" if self._joined else "・経路に乗るまで減速")
                     + self._avoid_note() + self._coast_note(coasting, p) + md_note
                     + self._sight_note(self.path, p) + self._tight_note(self.path, p) + grip_note
                     + self._us_note(p)
                     + (f"・★{self._load_error}" if self._load_error else ""))
        return st

    def _tight_note(self, path: rl_mod.RaceLine, p: dict[str, float]) -> str:
        """経路に「車が曲がり切れない区間」が残っていれば、その注記（経路ごとに1回だけ測る）。

        道幅が足りず、半径を `kappa_limit` まで開けなかった所。そこは舵が上限に張り付き、
        出口で外へ膨らむ（実車で確認）。`line_margin` を詰めるか、コースを広げるしかない。
        """
        # ★ 経路は `id()` ではなく**物そのもの**で見分ける（`is`）。`id()` は、差し替えで古い配列が
        #   解放された直後に新しい配列へ使い回されることがあり、古い結果を出してしまう
        lim = self._kappa_lim(p)
        key = (round(lim, 3),)
        if self._tight_ref is not path.xy or self._tight_key != key:
            self._tight_ref = path.xy
            length, ratio = rl_mod.tight_sections(path.xy, path.closed, lim)
            self._tight_key = key
            # 上限は追従の余裕（`kappa_track`）を引いた値なので、超えても曲がれないとは限らない。舵が上限に張り付きやすい
            self._tight_msg = (f"・★舵の余裕が足りない区間 {length:.1f}m（曲率が上限の {ratio * 100:.0f}%、"
                               f"半径 {1.0 / max(ratio * lim, 1e-6) * 100:.0f}cm）" if length > 0.0 else "")
            if path.unknown_short:
                self._tight_msg += "・★未知を壁とみなすと車体の余裕が足りない所がある"
        return self._tight_msg

    def _launch_ok(self, st: AutoState, vs: VehicleState, hit, coasting: bool, md_note: str,
                   p: dict[str, float]) -> bool:
        """ローンチコントロール（`AutoState.launch`）を要求してよいか。

        要求している間、STM32 は `target_speed` が車速より 0.5m/s 以上速い加速を、目標速度のランプと
        速度PIを迂回して全開＋TC で行う（1回の要求で1回。始める・終える判定は STM32）。

        要求するのは**発進だけ**: 止まった（`_LAUNCH_ARM_SPEED` 未満）あと、経路の速度に届くまで。
        周回中のコーナーの立ち上がりでは要求しない。全開で加速してよいのは、`target_speed` が経路の
        速度そのもの（乗り直し・推測航法・障害物・MD の異常で抑えていない）で、舵がほぼ真っすぐの
        ときだけ——TC が保つスリップ率では横グリップが4割しか残らない。走り出しは経路から外れていて
        `join_speed` で乗りに行くので、実際に全開になるのは経路に乗った後（STM32 は車速を問わない）。
        途中で条件が外れれば要求を下ろし、STM32 はその場で速度PIへ戻る。
        """
        if abs(vs.speed) < _LAUNCH_ARM_SPEED:
            self._launch_armed = True
        if not (p["launch"] > 0 and self._joined and not coasting and hit is None
                and self._avoid is None and not md_note):
            return False
        if vs.speed >= st.target_speed - _LAUNCH_DONE_GAP:
            self._launch_armed = False
        return self._launch_armed and abs(st.target_steer) < _LAUNCH_STEER_MAX

    def _count_lap(self, path: rl_mod.RaceLine, index: int) -> None:
        """閉じた経路の最寄り点の添字から周回を数える（`slam2d_route` と共通）。

        数える線（ゲート）は**地図上の 1 点に固定**する: 最初に数えた経路の先頭の点（`_lap_gate`）。
        経路の継ぎ目（添字 0）は経路ごとに違う（経由点のグループは最初の経由点、自動経路は
        地図作成の出発点、引き直したラインは引き直した位置）ので、継ぎ目で数えると経路を
        切り替えるたびに数え過ぎ・数え漏れが出る。経路が替わったら、その経路でゲートに
        いちばん近い添字を数える位置にする。

        添字がゲートの手前→先へ回っても、半周も進んでいなければ数えない（走り出しの位置が
        ゲートの直前だと、動いた瞬間に「1周」と数えてしまう）。進んだ距離は
        **符号付きの巡回差**で積む——`(−1) % n` のように足すと、最寄り点が1つ戻った
        だけでほぼ1周ぶん進んだことになり、この歯止めが効かなくなる。
        """
        n = len(path)
        if self._lap_gate is None:
            self._lap_gate = (float(path.xy[0, 0]), float(path.xy[0, 1]))
        if self._lap_gate_ref is not path.xy:
            self._lap_gate_ref = path.xy
            self._lap_gate_idx = nearest_index(path, *self._lap_gate)
        # ゲートから進んだ割合 [0, 1)。経路を乗り換えても同じ地図の位置はほぼ同じ割合なので、
        # 前の周期の値を持ち越す（乗り換えた周期にゲートをまたいでも取りこぼさない）
        frac = ((index - self._lap_gate_idx) % n) / n
        prev = self._lap_frac
        if prev >= 0.0:
            self._lap_s += ((frac - prev + 0.5) % 1.0 - 0.5) * path.length
        if prev > 0.75 and frac < 0.25 and self._lap_s > 0.5 * path.length:
            self.laps += 1
            self._lap_s = 0.0
        self._lap_frac = frac
        self._prev_idx = index

    # ── 障害物: 検出・横へ避ける・止まる・Hybrid A* で抜ける（`slam2d_route` と共通） ──

    def _track(self, st: AutoState, scan: Scan, vs: VehicleState, p: dict[str, float],
               path: rl_mod.RaceLine, pose):
        """経路（障害物を避けている間は一時経路）を追い、前方を塞ぐ障害物を調べる。

        塞がれていて「避ける」が有効なら、その場で横へ避ける一時経路を引いて乗り換える
        （止まらずに済むなら止まらない）。戻り値は `(追従の結果, 塞ぐ障害物, そこまでの距離)`。
        """
        cfg = pursuit_config(p, self.vehicle)
        self._v_now = float(vs.speed)
        self._detect_obstacles(st, scan, p)
        # ★ 元の経路が替わったかは**形**（`xy`）で見る。速度だけ付け直した経路（学習値の版が進んだ・
        #   速度の設定を変えた。`retime` は `xy` を共有する）は同じ経路で、避けている途中に元の線へ
        #   戻すと障害物の側へ舵を切る
        if self._avoid is not None and (self._avoid_base is None or self._avoid_base.xy is not path.xy
                                        or self._avoid_passed(self._hint)):
            self._clear_avoid()
        elif self._avoid is not None:
            self._avoid_base = path
        self._poll_elastic(path, self._hint, vs, p)
        # ★ 追従に使う姿勢は「今」へ進めたもの（`pose` は点群の基準時刻のもので、計画の時点で
        #   数十ms 古い。3m/s なら 10cm 前後）。障害物の判定は地図の上の話なので `pose` のまま
        now = self.slam.pose_now(vs)
        # ★ 動く物も同じ時刻まで進める。姿勢は「今」へ進めるのに障害物は点群の時刻のままだと、前を走る車が
        #   その間に進んだぶん（2.3m/s・0.1s で約 0.23m）近く見え、付いていく車間・最後の砦の当たり判定（`_near_hit`）を
        #   誤る（車間を詰めて試したとき「前方 0.0m に障害物。停止」が出て止まった）
        age = self.slam.age_s(vs)
        if age > 0.0:
            self._obs = [_advanced(o, age) for o in self._obs]
        ot = self._overtake_step(path, now, vs, p)
        followed = self._avoid_path or self._with_sight(path, p)
        pp = self._follow(followed, now, vs, p, cfg, self._hint)
        if ot is not None:
            hit, dist = self._overtake_hit(ot, followed, pp.index)
            # ★ 追い抜きの計画で横へ出始めた後は、車間の制御（`_acc`）を掛けない。計画は時刻つきの当たり判定で確かめてある。
            #   車体のすぐ前で当たる物（`_overtake_hit` の `_near_hit`）は見続ける。
            #   （付いていく速さそのものを計画の速度で決める作り替えは試したが、追突が増えたので入れていない。`docs/overtake.md` §7）
            attacking = (ot.status == "avoid" and self._avoid is not None and self._avoid_how == "追い抜き"
                         and int(pp.index) in set(int(i) for i in self._avoid.window))
            self._acc = None
            if hit is None and not attacking:
                # ★ 計画が付いていく相手を出していれば、その相手と車間（Frenet の後ろ面）で付いていく。"blocked" の
                #   付いていく制御（`_follow_lead`）と同じ相手・同じ車間にする。以前は "clear" では線の横 12cm 以内の
                #   点で相手を拾い（`_moving_ahead`）、判断が周期ごとに "clear"・"blocked" と入れ替わるたびに測る車間が
                #   変わって速さが周期ごとに揺れた（sim.bench --mover、付いていく間の |Δv| 中央 0.13m/s/周期）
                lead = ot.lead
                if lead is not None and lead.moving and lead.s_lo > self.vehicle.front_overhang:
                    self._acc = (lead.src, float(lead.s_lo))
                else:
                    self._acc = self._moving_ahead(followed, pp.index, vs, p)
        else:
            self._acc = None
            hit, dist = self._blocking(followed, pp.index, vs, p)
        if hit is not None and ot is None and self._still_clear(hit, pp.index):
            hit, dist = None, math.inf
        self._hit_now = hit is not None
        if (ot is None and hit is not None and p["obstacle_avoid"] > 0
                and self._plan_avoid(path, pp.index, hit, vs, p, kappa_frac=0.6)):
            followed = self._avoid_path
            pp = self._follow(followed, now, vs, p, cfg, pp.index)
            hit, dist = self._blocking(followed, pp.index, vs, p)
        if p["speed_ff"] > 0 and followed.closed:
            speed, st.accel_limit = self._speed_cmd(followed, pp.index, now, vs, p)
            pp = pp._replace(speed=speed)
        self._tick_path, self._tick_raw = followed, pp.speed
        self._hint = pp.index
        st.target_steer = pp.steer
        st.heading = pp.steer
        st.cross_track = pp.cross_track
        st.target_x, st.target_y = pp.target
        return pp, hit, dist

    def _follow(self, path, pose, vs, p, cfg, hint):
        """舵を決める。`ctrl_mode` 1 なら MPC、0 なら Pure Pursuit。どちらも学習したアンダーステア勾配を
        舵の換算に入れる（`_us_k`）。"""
        k = self._us_k(p)
        if p["ctrl_mode"] >= 0.5:
            mcfg = mpc_config(p, self.vehicle)
            if k:
                mcfg = mcfg._replace(steer_map=mcfg.steer_map._replace(understeer=k))
            return self._mpc.follow(path, pose, vs.speed, vs.steer_actual, mcfg, hint=hint,
                                    now=vs.t_capture / 1e9 if vs.t_capture else None)
        if k:
            cfg = cfg._replace(steer_map=cfg.steer_map._replace(understeer=k))
        return follow(path, pose, vs.speed, vs.steer_actual, cfg, hint=hint)

    def _us_k(self, p: dict[str, float]) -> float:
        """追従の舵の換算に入れるアンダーステア勾配 K [rad/(m/s²)]（`us_learn` が 0 なら 0）。"""
        return self._us.k if p.get("us_learn", 0) > 0 else 0.0

    def _us_note(self, p: dict[str, float]) -> str:
        """reason の注記: 学習したアンダーステア勾配（使っていなければ空）と、MPC を使えなかった理由。"""
        if p["ctrl_mode"] >= 0.5 and self._mpc.fallback:
            return f"・MPC の代わりに Pure Pursuit（{self._mpc.fallback}）" + self._us_note_k(p)
        return self._us_note_k(p)

    def _us_note_k(self, p: dict[str, float]) -> str:
        if p.get("us_learn", 0) <= 0:
            return ""
        us = self._us
        if us.ready:
            note = f"・舵の効き K {us.k * 1000:.2f}e-3"
        elif us.prior:
            note = f"・舵の効き K {us.prior * 1000:.2f}e-3（保存値）"
        else:
            note = ""
        if us.a_lock is not None:
            note += f"・舵の上限で横 {us.a_lock:.1f}m/s²"
        return note

    def _us_observe(self, vs: VehicleState) -> None:
        """車両状態 1 つぶんをアンダーステアの学習へ渡す（100Hz）。

        **横グリップの学習のゲート（舵が上限・障害物・自己位置の戻り等）は使わない。** K は舵・ヨーレート・
        車速だけの関係で、自己位置にも経路にも依らない。標本を選ぶのは学習器自身の条件（車速・舵の速さ・
        残差）だけにする。横グリップのゲートを使うと（`surge_20261106_024246` で確認）、
        「舵が上限（の直後）」が横加速度のいちばん大きい区間（|a_y| 平均 4.3m/s²、RACE の約 35%）を捨て、
        アンダーステアが大きい標本ほど落ちる選び方になって K が 1.9e-3 → 0.5e-3 と下がり続けた
        （同じ記録をゲート無しで通すと約 2.1e-3 で安定）。"""
        t = vs.t_capture / 1e9
        self._us.observe(t, float(vs.speed), float(vs.yaw_rate), float(vs.steer_actual),
                         float(vs.accel[0]) if vs.imu_ok and len(vs.accel) > 0 else None)
        if not self._grip_on and t - self._grip_save_t > _GRIP_SAVE_S:
            self._grip_save_t = t
            self._grip_save()

    def _detect_obstacles(self, st: AutoState, scan: Scan, p: dict[str, float]) -> None:
        """障害物を検出して `self._obs`（2周期続いたもの）と `st.obstacles` に載せる。"""
        g = self.slam.grid
        base = self.path.xy if self.path is not None else None
        key = (g.seq, p["obstacle_pad"])
        if key != self._obs_free_key or base is not self._obs_pad_ref:
            # 凍結地図では変わらない。毎周期作ると格子全体の膨張で数msかかる
            self._obs_pad = pad = self._obstacle_pad(p)
            self._obs_free = obs_mod.free_mask(g, pad)
            self._obs_near = obs_mod.free_mask(g, obs_mod.near_pad(pad))
            self._obs_wdist = obs_mod.wall_distance(g)
            self._obs_free_key, self._obs_pad_ref = key, base
        pad = self._obs_pad
        pts = self.slam.deskew_scan(scan)
        if len(pts):
            # 車体の外形＋10cm 以内の点は障害物にしない（`body_mask.OBSTACLE_BODY_EXTRA_M`）
            keep = ~near_body(pts.x, pts.y, self._body_rng, self.vehicle.lidar_x, self.vehicle.lidar_y)
            if not keep.all():
                # `Points.__len__` が点の数を返すので `_replace` は使えない（NamedTuple の作り直しが長さを見る）
                pts = type(pts)(pts.x[keep], pts.y[keep], pts.hit[keep], pts.t_ref_ns, pts.corrected)
        now = obs_mod.detect(g, pts, self.slam.pose,
                             wall_pad=pad, free=self._obs_free, near=self._obs_near, wall_dist=self._obs_wdist,
                             behind=self.slam.behind_wall)
        self._obs_t += self._dt
        now = self._vel_tracker.update(self._obs_t, now)
        self._obs = obs_mod.confirm(now, self._prev_obs)
        # ★ すぐ近く（今の速度で止まれる距離＋0.6m 以内）に出た物は、2周期目を待たずに扱う。
        #   見通しの悪いコーナーの先の障害物は、見えた時点でもう 1m も無い。確認を待つ 0.1s の間に
        #   1.8m/s で 18cm 進み、止まり切れずに当たった（sim.bench の toyota）。
        #   近い物は点が多く（`min_points` は距離によらない）、単発のノイズで出ることは少ない
        if p["obstacle_avoid"] > 0 or p["obstacle_stop"] > 0:
            v = abs(self._v_now)
            near = v * v / (2.0 * max(self._lim(p).a_brake, 0.1)) + v * self._lim(p).react_s \
                + self.vehicle.front_overhang + 0.6
            px, py = self.slam.pose.x, self.slam.pose.y
            for o in now:
                if (math.hypot(o.x - px, o.y - py) - o.r <= near
                        and not any(o is c for c in self._obs)):
                    self._obs.append(o)
        self._prev_obs = now
        st.obstacles = [v for o in self._obs for v in (o.x, o.y, o.r)]

    def _obstacle_pad(self, p: dict[str, float]) -> float:
        """実際に使う「壁の近くを無視する幅」[m]: 設定 `obstacle_pad` を、経路が壁にいちばん寄る所の
        壁までの距離まで詰めたもの（`_OBS_PAD_MIN` より下へは詰めない）。

        ★ ラインは頂点で壁から「車体半幅＋`line_margin`」（0.08 なら 17cm）を通る。無視する幅が
        それより大きいと、**経路の真上に置かれた物**の点がすべて無視する帯に落ち、足元の帯へ入る
        まで見つからない。実機（`obstacle_pad` 0.25・経路から壁まで 最小 15cm）で、
        壁から 19cm に立った人の脚が 1.7m 手前から毎周 4〜9 点写っていたのに候補にならず、
        2.3m/s のまま 0.4m 手前まで来た。同じ記録を通し直すと、0.15 なら 1.8m 手前で見つかる
        （障害物の無い 654 周期の誤検出は 0 のまま）。
        """
        pad = float(p["obstacle_pad"])
        if self.path is None or pad <= _OBS_PAD_MIN:
            return pad
        g = self.slam.grid
        col, row = g.to_cell(self.path.xy[:, 0], self.path.xy[:, 1])
        ok = g.inside(col, row)
        if not ok.any():
            return pad
        dist = obs_mod.wall_distance(g)
        return min(pad, max(_OBS_PAD_MIN, float(dist[row[ok], col[ok]].min())))

    def _blocking(self, path: rl_mod.RaceLine, index: int, vs: VehicleState,
                  p: dict[str, float]) -> tuple[obs_mod.Obstacle | None, float]:
        """経路の前方を塞ぐ障害物とその距離（base_link から経路に沿って）。

        避けるときは、止まれる距離に加えて**避け始める長さ**ぶん先まで見る
        （`obstacle_stop` の距離だけでは、見つけた時にはもう横へずれる余地が無い）。
        """
        ahead = p["obstacle_stop"]
        if p["obstacle_avoid"] > 0:
            v = max(vs.speed, 0.0)
            ahead = max(ahead, v * v / (2.0 * max(self._lim(p).a_brake, 0.1)) + 0.6 * v + 1.5)
        n = len(path)
        step = path.length / (n if path.closed else max(1, n - 1))
        hit, dist = obs_mod.blocking(
            self._obs, path.xy, index,
            half_width=self.vehicle.half_width + p["line_margin"],
            ahead_m=ahead + self.vehicle.front_overhang,
            step=step, skip_m=self.vehicle.front_overhang, closed=path.closed)
        if hit is None and self._obs and (p["obstacle_avoid"] > 0 or p["obstacle_stop"] > 0):
            hit = self._near_hit(path, index, step)
            if hit is not None:
                dist = self.vehicle.front_overhang
        return hit, dist

    def _near_hit(self, path: rl_mod.RaceLine, index: int, step: float) -> obs_mod.Obstacle | None:
        """車体のすぐ前（`blocking` が飛ばす足元の帯）で、このまま進むと車体が当たる障害物。

        ★ `blocking` は base_link から前オーバーハングぶんを見ない（真横の壁の誤検出で止まらない
        ため）。そのせいで、制動している途中に障害物がこの帯へ入った周期に「塞いでいない」
        扱いになり、まだ 0.5〜1.8m/s で動いているのに制動を解いて加速指令へ戻っていた
        （実機で確認）。帯（車体半幅＋余裕）ではなく、
        これから通る経路の点に車体外形を置いて当たるかどうかで見る。
        """
        n = len(path)
        k = max(1, int(self.vehicle.front_overhang / max(step, 1e-3))) + 1
        idx = index + np.arange(1, k + 1)
        idx = idx % n if path.closed else idx[idx < n]
        if len(idx) < 2:
            return None
        xy = path.xy[idx]
        for o in self._obs:
            if self._clear_of(xy, o) < _NEAR_CLEAR:
                return o
        return None

    def _obstacle_response(self, st: AutoState, hit: obs_mod.Obstacle | None, dist: float,
                           vs: VehicleState, p: dict[str, float], path: rl_mod.RaceLine,
                           index: int) -> bool:
        """塞がれていたら止まる。止まっても避けられなければ Hybrid A* で抜ける。止めたら True。

        「避ける」が有効なら、**減速して止まるのは開いた経路（停止点へ向かう経路）でも同じ**。
        横へ避ける・Hybrid A* で抜けるのは閉じた経路だけ（`_plan_avoid`）。開いた経路で
        両方とも切ると、`obstacle_stop` が 0（既定）のとき障害物に減速も制動もしない。
        """
        slow_on = p["obstacle_avoid"] > 0
        avoid_on = slow_on and path.closed
        # ★ スタック（壁に当たった・擦った）から抜けるのは「避ける」を切っていても行う。切っていると
        #   壁に当たった後 `join_speed` で壁を押し続けて動けなかった（sim.bench --hijack）
        unstick_on = path.closed
        # ★ 駆動が入っていない間（engage 済みで人が ARM を押す前）の静止は、スタックでも
        #   「止まってから避け直す」待ちでもない。数えると ARM 前に Hybrid A* へ入り、ARM した
        #   瞬間に後退を含む操縦から始まった
        driving = bool(vs.armed)
        if hit is None:
            return self._no_obstacle(st, vs, p, path, index, unstick_on, driving)

        self._stuck_t = 0.0
        front = self.vehicle.front_overhang
        gap = max(0.0, dist - front)
        lead = self._ot_lead if self._ot_status == "blocked" else None
        if avoid_on and lead is not None and lead.moving and lead.u >= obs_mod.MOVING_MIN_SPEED:
            self._follow_lead(st, lead, gap, vs, p)
            return True
        done = self._slow_or_stop(st, hit, gap, vs, p, slow_on, avoid_on)
        if not done:
            return False
        if done == "stop" and avoid_on and driving and abs(vs.speed) < 0.05:
            self._after_stopped(st, hit, dist, vs, p, path, index)
        return True

    def _no_obstacle(self, st: AutoState, vs: VehicleState, p: dict[str, float],
                     path: rl_mod.RaceLine, index: int, unstick_on: bool, driving: bool) -> bool:
        """前方を塞ぐ障害物が無い周期（`_obstacle_response`）: 制動の保持・前の車との車間・スタックの検出。"""
        if self._brake_hold is not None:
            # 制動の途中で検出が1〜2周期途切れても解かない（すぐ近くの物は点が安定しない）
            self._brake_hold += self._dt
            if self._brake_hold <= _BRAKE_HOLD_S and abs(vs.speed) >= 0.05:
                st.brake = True
                st.target_speed = 0.0
                st.reason = "障害物で制動中（検出が途切れた。止まるまで保つ）"
                return True
        if self._acc is not None:
            # 追い抜く計画はあるが、まだ相手の真後ろ（今走る線の上）に居る。横へ出終わる前に計画が
            # 崩れても（相手の速度の推定が揺れる）止まり切れる車間を保つ
            # ★ 車間は止まり切れる車間（`_STOP_GAP`）＋空走。追い抜きの計画も同じ車間で付いていく前提で区間の入口まで
            #   付いていく候補を確かめる（`OvertakeConfig.follow_keep`）。今は計画を回していないときだけ通る
            o, d_acc = self._acc
            u = self._lead_speed(self._along_speed(o))
            gap_acc = max(0.0, d_acc - self.vehicle.front_overhang)
            v_f = self._follow_speed(u, gap_acc, vs, p, _STOP_GAP)
            if v_f < st.target_speed:
                st.target_speed = v_f
                st.reason = f"前の車（{u:.1f}m/s・{gap_acc:.1f}m 先）との車間を保つ"
        self._brake_hold = None
        self._blocked_t = 0.0
        # 進めと言っているのに止まっている（壁に擦った・段差・見えない物）。
        # ★ 「進めと言っている」は指令の大きさではなく、**止める指令でないこと＋経路の計画速度**で見る。
        #   止まった所からの追い付き（`speedctl.catch_up`）は今の車速から出発するので、車が動かないと
        #   指令が下限 0.05m/s に張り付き、指令 > 0.1 の判定に届かない
        #   （`surge_20261106_123306`: ヘアピンの壁に当たり、計画速度 1.76 のまま 19 秒止まり続けた）
        n_path = len(path)
        v_plan = float(path.v[index % n_path if path.closed else min(max(index, 0), n_path - 1)]) \
            if n_path else 0.0
        wants = st.target_speed > 0.0 and not st.brake and max(st.target_speed, v_plan) > 0.1
        # ★ 数えるのは開いた経路（停止点へ向かう経路）でも行う。抜け方（Hybrid A*）は閉じた経路だけで、
        #   開いた経路は `slam2d_route._approach_stop` が `_stuck_t` を見て止める・駐車に移る
        #   （`surge_20261124_075042`: 停止経路の急な角を曲がり切れず壁に当たり、7A で 12 秒押し続けた）
        if driving and wants and abs(vs.speed) < 0.03:
            self._stuck_t += self._dt
        else:
            self._stuck_t = 0.0
            if abs(vs.speed) > 0.2:
                self._detour_tries = 0          # 走り出せたら数え直す
        if unstick_on and self._stuck_t > p["stuck_s"] and self._detour_tries < DETOUR_TRIES:
            self._start_detour(st, path, index, None, 0.0, p, "進めない（スタック）")
            return True
        return False

    def _follow_lead(self, st: AutoState, lead, gap: float, vs: VehicleState,
                     p: dict[str, float]) -> None:
        """前を同じ向きに走る車で、今は抜ける隙が無い。止まらずに相手の速さで付いていき、
        隙ができたら（毎周期の `_overtake_step` が候補を見つけたら）抜く。車間は「相手が
        同じ減速度で止まっても止まり切れる」距離（`v² ≤ u² + 2a·余り`）"""
        self._brake_hold = None
        self._blocked_t = 0.0
        # ★ 車間は追い抜きの計画と同じ「止まり切れる車間＋空走」（`_STOP_GAP`、`OvertakeConfig.follow_keep`）。
        #   以前の `_FOLLOW_GAP`（0.7m）は「抜けない間、横へ出られる距離を残す」ためだったが、今は横へ出られるかを
        #   計画（区間の入口まで付いていく候補）が今の車間から確かめる
        u = self._lead_speed(lead.u)
        st.target_speed = min(st.target_speed, self._follow_speed(u, gap, vs, p, _STOP_GAP))
        st.brake = gap < 0.5 * _STOP_GAP and vs.speed > u
        st.reason = (f"前の車（{lead.u:.1f}m/s・{gap:.1f}m 先）に付いていく。抜ける隙ができたら抜く"
                     f"（{self._avoid_why}）")

    def _slow_or_stop(self, st: AutoState, hit: obs_mod.Obstacle, gap: float, vs: VehicleState,
                      p: dict[str, float], slow_on: bool, avoid_on: bool) -> str:
        """避けられない障害物の手前で減速し、近ければ止める。"stop"（止めた）・"slow"（減速だけ）・
        ""（何もしない）。"""
        stop_at = p["obstacle_stop"]
        if slow_on:
            # 横へ避けられなかった（避けていればここへは来ない）。障害物の手前
            # `_STOP_GAP` で止まれる速度を上限にして、滑らかに減速する。★制動距離だけで
            # 止め始めると、1.9m/s のまま 0.8m 手前まで来てから急制動した
            a = max(self._lim(p).a_brake, 0.1)
            room = max(0.0, gap - _STOP_GAP - max(vs.speed, 0.0) * self._lim(p).react_s)
            st.target_speed = min(st.target_speed, math.sqrt(2.0 * a * room))
            stop_at = max(stop_at, _STOP_GAP + 0.05)
        if stop_at <= 0.0 or gap > stop_at:
            self._brake_hold = None
            if slow_on:
                st.reason = (f"前方 {gap:.1f}m に避けられない障害物。止まれる速度へ減速"
                             + (f"（{self._avoid_why}）" if self._avoid_why else ""))
                return "slow"
            return ""
        st.brake = True
        st.target_speed = 0.0
        self._brake_hold = 0.0
        ang = math.degrees(math.atan2(hit.y - st.pose_y, hit.x - st.pose_x) - st.pose_yaw)
        ang = (ang + 180.0) % 360.0 - 180.0
        st.reason = f"前方 {gap:.1f}m（{ang:+.0f}°）に障害物。停止"
        if slow_on and not avoid_on:
            st.reason += "（停止点へ向かう経路では避けない。どくまで待つ）"
        return "stop"

    def _after_stopped(self, st: AutoState, hit: obs_mod.Obstacle, dist: float, vs: VehicleState,
                       p: dict[str, float], path: rl_mod.RaceLine, index: int) -> None:
        """障害物の手前で止まってから: 曲がれる限界の近くまで使って横へ避け直す → だめなら Hybrid A*。"""
        self._blocked_t += self._dt
        wait = p["avoid_wait"]
        if (self._blocked_t >= 0.5 * wait and p["overtake"] <= 0
                and self._plan_avoid(path, index, hit, vs, p, kappa_frac=0.9)):
            st.reason += "。止まってから避ける経路を引いた"
            self._blocked_t = 0.0
        elif hit.speed >= obs_mod.MOVING_MIN_SPEED:
            # ★ 動いている物（他車・人）は、どけば道が空く。後退・切り返しで抜けに行かず、その場で
            #   待つ（止まっている間も `_plan_avoid` を毎周期引き直し、避けられる隙ができたら避ける）
            st.reason += f"。動く障害物（{hit.speed:.1f}m/s）なので、その場で待って道が空けば避ける"
        elif self._blocked_t >= wait and self._detour_tries < DETOUR_TRIES:
            self._start_detour(st, path, index, hit, dist, p, "横へ避けられない")
        elif self._detour_tries >= DETOUR_TRIES:
            st.reason += (f"。Hybrid A* でも{DETOUR_TRIES}回抜けられなかったので待つ"
                          + (f"（{self._detour_error}）" if self._detour_error else ""))

    def _overtake_step(self, path: rl_mod.RaceLine, pose, vs: VehicleState,
                       p: dict[str, float]) -> ot_mod.OvertakeResult | None:
        """追い抜きの計画（`nav/overtake.py`）を回し、避けるなら `_avoid*` に一時経路を載せる。

        使わない設定・開いた経路なら `None`（従来の `_blocking` → `_plan_avoid`）。障害物が無く、
        避けている途中でもなければ何も計算しない（障害物の無い周回は今までと同じ処理）。

        段: 経路が変わったら弧長・法線を作り直す → 相手（今の観測＋残像）を揃える → 計画
        → 結果に従って一時経路を載せる・外す → 計算時間を記録。
        """
        if p["obstacle_avoid"] <= 0 or p["overtake"] <= 0 or not path.closed:
            return None
        self._ot_rebase(path)
        mine = self._avoid is not None and self._avoid_how == "追い抜き"
        if not self._obs and not mine:
            self._ot_prev = None
            self._ghosts = []
            self._ot_status, self._ot_lead, self._ot_lead_u = "clear", None, None
            return ot_mod.OvertakeResult("clear", None, None, [], None, 0, "")
        t0 = time.perf_counter()
        lim = self._lim(p)
        cfg = self._ot_config(p, lim)
        hint = self._hint if 0 <= self._hint < len(path) else -1
        idx = (nearest_index(path, pose[0], pose[1], hint, window=12) if hint >= 0
               else nearest_index(path, pose[0], pose[1]))
        base = self._with_sight(path, p)
        # 前後に出せる加速度は速度プロファイルと同じモデル・同じ値（学習した包絡、無ければ摩擦円）
        kw = self._spd(p, path)
        a_lat = kw.get("a_lat", lim.a_lat)
        if p.get("ot_static", 0) > 0:
            cfg = replace(cfg, env=kw.get("env"), a_accel=float(kw.get("a_accel", lim.a_accel)),
                          a_brake=float(kw.get("a_brake", lim.a_brake)))
            res = ot_mod.plan_static(path, idx, pose, float(vs.speed), base.v, a_lat, self._avoid_room(path, p),
                                     list(self._obs), cfg, prev=self._ot_prev if mine else None,
                                     s_cum=self._ot_scum, a_grip=kw.get("a_grip"))
        else:
            obs = self._ot_opponents(path)
            self._ot_calibrate(path)
            cfg = replace(cfg, follow_keep=_STOP_GAP + lim.react_s * max(float(vs.speed), 0.0),
                          env=kw.get("env"), a_accel=float(kw.get("a_accel", lim.a_accel)),
                          a_brake=float(kw.get("a_brake", lim.a_brake)), grow_learned=self._ot_spread)
            res = ot_mod.plan(path, idx, pose, float(vs.speed), base.v, a_lat, self._avoid_room(path, p),
                              obs, cfg, prev=self._ot_prev if mine else None,
                              s_cum=self._ot_scum,
                              trail=np.asarray(self._opp_trail) if self._opp_trail else None,
                              a_grip=kw.get("a_grip"))
        status = self._ot_apply(path, idx, res, mine, p)
        self._ot_status, self._ot_lead, self._ot_lead_u = status, res.lead, res.lead_u
        self._avoid_ms = (time.perf_counter() - t0) * 1000.0
        self._avoid_ms_hist.append(self._avoid_ms)
        if len(self._avoid_ms_hist) > _OT_HIST:
            del self._avoid_ms_hist[: _OT_HIST // 2]
        return res._replace(status=status)

    def _ot_rebase(self, path: rl_mod.RaceLine) -> None:
        """追う経路が変わったら、前の候補を捨てて経路の弧長・法線を作り直す。"""
        if self._ot_base is not path.xy:
            self._ot_prev = None
            self._ot_base = path.xy
            seg = np.hypot(*np.diff(np.vstack([path.xy, path.xy[:1]]), axis=0).T)
            self._ot_scum = np.concatenate([[0.0], np.cumsum(seg[:-1])])
            self._ot_nrm = cl_mod.normals(path.xy)

    def _ot_config(self, p: dict[str, float], lim: Limits) -> ot_mod.OvertakeConfig:
        v = self.vehicle
        return ot_mod.OvertakeConfig(
            half_width=v.half_width, front=v.front_overhang, rear=v.rear_overhang,
            # ★ 車の本当の限界（同定値）を渡す。`kappa_limit`（追従の余裕を引いた値）を渡すと、計画器が
            #   さらに 95% を掛けて線そのものより厳しくなり、コーナーではどの候補も曲率で落ちた
            kappa_max=v.kappa_max, a_brake=lim.a_brake, a_accel=lim.a_accel,
            margin_lat=p["avoid_margin"], margin_lat_moving=min(p["avoid_margin"], _OT_MARGIN_MOVING),
            # 付いていく車間の基準（`_no_obstacle` の `_acc`・`_follow_lead` と同じ止まり切れる車間。空走ぶんは
            # `_overtake_step` が今の速さで足す）
            follow_keep=_STOP_GAP, latency_s=lim.react_s,
            cmd_lead_s=self._ref_lead() + self.vehicle.speed_loop_tau_s)

    def _ot_opponents(self, path: rl_mod.RaceLine) -> list[obs_mod.Obstacle]:
        """計画に渡す相手: 今の観測に、動く相手の残像（`_GHOST_S` 以内）を経路に沿って進めて足す。
        動く相手の位置は `_opp_trail` に覚える。"""
        t_now = self._obs_t
        moving = [o for o in self._obs if o.speed >= obs_mod.MOVING_MIN_SPEED]
        self._ghosts = [(t, o) for t, o in self._ghosts if t_now - t <= _GHOST_S] + [(t_now, o) for o in moving]
        # 残像は、近い今の観測の点へ合流させる（障害物の数を増やすと候補が増えて計算が倍になる）
        obs = list(self._obs)
        for t, o in self._ghosts:
            dt = t_now - t
            if dt <= 0.0 or o.pts is None:
                continue
            g = ot_mod.advance_along(path, self._ot_scum, self._ot_nrm, o.pts, o.vx, o.vy, dt)
            gx, gy = float(g[:, 0].mean()), float(g[:, 1].mean())
            k = min(range(len(obs)), key=lambda i: math.hypot(obs[i].x - gx, obs[i].y - gy), default=-1)
            if k >= 0 and obs[k].pts is not None and math.hypot(obs[k].x - gx, obs[k].y - gy) < 0.5:
                # ★ 今見えている後ろ面より手前（こちら側）の残像の点は捨てる。相手が加速した後は残像が後ろに残り、
                #   相手の後ろ面が 0.2〜0.3m 近く見えた。付いていく車間の判断を誤る。目の前に直接見えている後ろ面の方が確か
                j = int(nearest_index(path, obs[k].x, obs[k].y))
                tn = np.array([self._ot_nrm[j, 1], -self._ot_nrm[j, 0]])
                c = np.array([obs[k].x, obs[k].y])
                rear = float(((obs[k].pts - c) @ tn).min())
                g = g[(g - c) @ tn >= rear - 0.02]
                if len(g):
                    obs[k] = obs[k]._replace(pts=np.vstack([obs[k].pts, g]))
            else:
                obs.append(o._replace(x=gx, y=gy, pts=g))
        # 動く相手の位置と速度を覚える（相手の線と速さを経路に沿って覚え、横のずれと進み方を予測する。
        # `overtake.line_profile`）
        for o in moving:
            self._opp_trail.append((*self._opp_ref(path, o), o.vx, o.vy, t_now))
        if len(self._opp_trail) > _OPP_TRAIL_N:
            del self._opp_trail[: len(self._opp_trail) - _OPP_TRAIL_N]
        return obs

    def _ot_calibrate(self, path: rl_mod.RaceLine) -> None:
        """相手の予測の当たり具合（`overtake.calibrate_spread`）を `_OT_CAL_PERIOD_S` ごとに測り直す（重いので毎周期はしない）。
        測れない間は前の値のまま（最初は None = 一定の割合）。"""
        if not self._opp_trail or self._obs_t - self._ot_spread_t < _OT_CAL_PERIOD_S:
            return
        self._ot_spread_t = self._obs_t
        sp = ot_mod.calibrate_spread(path, self._ot_scum, self._ot_nrm, np.asarray(self._opp_trail))
        if sp is not None:
            self._ot_spread = sp[0]

    def _opp_ref(self, path: rl_mod.RaceLine, o: obs_mod.Obstacle) -> tuple[float, float]:
        """相手の軌跡に覚える点: 見えている点の、経路に沿って最も後ろ（後ろ面）× 横の平均。

        ★以前は見えている点の重心を覚えていた。重心は自車から見える面（後ろ面だけか側面までか）で 10〜20cm 動き、
        その差分で覚えた速さと、それで予測した位置が周ごと・場面ごとに外れた（予測の外れの p90 が進む距離の 20〜50%）。
        後ろから・横から見ている間は、後端は同じ所（相手の後ろ面）を指す。予測も相手の後ろ面（`Track.s_lo`）から進める"""
        if o.pts is None or len(o.pts) < 2:
            return o.x, o.y
        j = int(nearest_index(path, o.x, o.y))
        nr = self._ot_nrm[j]
        tn = np.array([nr[1], -nr[0]])
        c = np.array([o.x, o.y])
        rel = o.pts - c
        q = c + tn * float((rel @ tn).min()) + nr * float((rel @ nr).mean())
        return float(q[0]), float(q[1])

    def _ot_take(self, path: rl_mod.RaceLine, plan: av_mod.AvoidPlan, cand, p: dict[str, float]) -> None:
        """追い抜きの一時経路を載せる。"""
        self._avoid_room_path = path
        self._avoid_path = self._avoid_timed(plan, p)
        self._avoid, self._avoid_base = plan, path
        self._avoid_how = "追い抜き"
        self._ot_prev = cand

    def _ot_apply(self, path: rl_mod.RaceLine, idx: int, res: ot_mod.OvertakeResult, mine: bool,
                  p: dict[str, float]) -> str:
        """計画の結果に従って一時経路を載せる・外す。確かめで全部落ちたら "blocked" に直して返す。"""
        status = res.status
        if status == "blocked" and res.cand is not None and abs(res.cand.dT) > 1e-3:
            # 逃げ道（相手からいちばん離れていられる候補）に乗る。確かめ（壁・曲率）は同じ
            plan = ot_mod.build(path, idx, res.cand, self._ot_scum,
                                res.lead.src if res.lead is not None else None)
            if not self._overtake_ok(path, plan, p):
                self._ot_take(path, plan, res.cand, p)
        if status == "avoid" and not (res.kept and mine):
            chosen = None
            whys = []
            for c in res.ranked:
                plan = ot_mod.build(path, idx, c, self._ot_scum,
                                    res.lead.src if res.lead is not None else None)
                why = self._overtake_ok(path, plan, p)
                if not why:
                    chosen = (c, plan)
                    break
                whys.append(why)
            if chosen is None:
                status = "blocked"
                self._avoid_why = "候補はあったが確かめで落ちた: " + "・".join(whys[:3])
            else:
                c, plan = chosen
                self._ot_take(path, plan, c, p)
        if status == "clear" and mine:
            self._clear_avoid()
            self._ot_prev = None
        if status == "blocked":
            self._avoid_why = self._avoid_why if res.why == "" else res.why
        return status

    def _follow_speed(self, u: float, gap: float, vs: VehicleState, p: dict[str, float],
                      keep: float = _FOLLOW_GAP) -> float:
        """前を速さ `u` で走る相手に、車体前端からの車間 `gap` [m] で付いていける速度の上限（追い抜きの計画を
        回していないとき）。相手が同じ減速度で止まっても、車間 `keep` を残して止まり切れる
        （`v² ≤ u² + 2a·(gap − keep − 空走)`）。"""
        a = max(self._lim(p).a_brake, 0.1)
        u = max(u, 0.0)
        room = gap - keep - max(vs.speed, 0.0) * self._lim(p).react_s
        if room >= 0.0:
            return math.sqrt(u * u + 2.0 * a * room)
        return max(0.0, u * (1.0 + room / keep))

    def _lead_speed(self, u_track: float) -> float:
        """付いていく相手の速さ: 追い抜きの計画が覚えた速さで予測した今の速さ（`OvertakeResult.lead_u`）。追跡の生の速さが
        それより `_LEAD_U_TOL` 以上遅いときは生の速さ（相手が急に止まった・覚えたのと違う走り方をしている）。

        ★以前は追跡（EKF）の生の速さだけを使っていた。相手がほぼ一定の速さで走っていても 0.1 秒ごとに ±0.3〜0.5m/s 揺れ、
        その揺れで付いていく速さの上限が上下して自車の速さが 1.9〜2.6m/s と揺れ、車間も狙い（0.69m）より広い 0.8〜1.0m に
        なっていた（sim.bench --mover、相手 0.7 倍）。揺れで下がるたびに余計に減速し、抜くのに要る車間も広がる"""
        lu = self._ot_lead_u
        if lu is None or not math.isfinite(lu):
            return u_track
        return lu if u_track > lu - _LEAD_U_TOL else u_track

    def _along_speed(self, o: obs_mod.Obstacle) -> float:
        """障害物の速度の、車の向きの成分 [m/s]（負 = こちらへ向かってくる）。"""
        yaw = self.slam.pose[2]
        return o.vx * math.cos(yaw) + o.vy * math.sin(yaw)

    def _moving_ahead(self, followed: rl_mod.RaceLine, index: int, vs: VehicleState,
                      p: dict[str, float]) -> tuple[obs_mod.Obstacle, float] | None:
        """今走る線（避けている間は一時経路）の上に、今の位置で居る動く相手と、そこまでの経路に沿った距離。

        相手の**見えている点**が線から横に「車体半幅＋3cm」以内に入っていれば線の上に居るとする。
        ★ 重心＋半径の円（`obs_mod.blocking`）で見ると、斜め後ろから見た車は半径が 20cm 近くに
        なり、横へ出終わって並んでいる最中も「線の上」と出て、車間の上限で止まった（sim.bench --mover）。
        """
        moving = [o for o in self._obs if o.speed >= obs_mod.MOVING_MIN_SPEED and o.pts is not None]
        if not moving:
            return None
        v = max(vs.speed, 0.0)
        ahead = v * v / (2.0 * max(self._lim(p).a_brake, 0.1)) + v * self._lim(p).react_s + 1.5
        n = len(followed)
        step = followed.length / max(n, 1)
        k = np.arange(0, int((ahead + self.vehicle.front_overhang) / step) + 1)
        idx = (index + k) % n if followed.closed else (index + k)[(index + k) < n]
        xy = followed.xy[idx]
        tn = np.gradient(xy, axis=0)
        tn /= np.maximum(np.hypot(*tn.T), 1e-9)[:, None]
        best: tuple[obs_mod.Obstacle, float] | None = None
        for o in moving:
            d2 = ((o.pts[:, None, :] - xy[None, :, :]) ** 2).sum(axis=2)
            j = np.argmin(d2, axis=1)
            rel = o.pts - xy[j]
            lat = np.abs(rel[:, 0] * tn[j, 1] - rel[:, 1] * tn[j, 0])
            on = (lat < self.vehicle.half_width + 0.03) & (j > 0) & (j < len(idx) - 1)
            if not on.any():
                continue
            dist = float((j[on] * step + (rel[on] * tn[j[on]]).sum(axis=1)).min())
            if dist > self.vehicle.front_overhang and (best is None or dist < best[1]):
                best = (o, dist)
        return best

    def _overtake_ok(self, path: rl_mod.RaceLine, plan: av_mod.AvoidPlan, p: dict[str, float]) -> str:
        """格子の候補を直交座標で確かめる: 曲率・車体外形と壁・見えている静止物の点。通れば ""、
        落ちたらその理由。"""
        idx = plan.window
        if len(idx) < 2:
            return ""
        n = len(path)
        ext = np.concatenate([[(idx[0] - 1) % n], idx, [(idx[-1] + 1) % n]])
        k_new = np.abs(plan.path.kappa[ext])
        k_old = np.abs(path.kappa[ext]) if len(path.kappa) == n else k_new * 0.0
        k_lim = np.maximum(self.vehicle.kappa_max, k_old + 0.12 * self.vehicle.kappa_max)
        if bool((k_new > k_lim).any()):
            return f"曲率{float((k_new / k_lim).max()) * 100:.0f}%"
        wxy = plan.path.xy[ext]
        body = self._body_check()
        wall = body.clearance(wxy)
        base = body.clearance(path.xy[ext])
        if bool((wall < np.minimum(p["avoid_clear"], base - 0.02)).any()):
            return f"壁{float(wall.min()) * 100:.0f}cm"
        static = p.get("ot_static", 0) > 0
        for o in self._obs:
            if (static or o.speed < obs_mod.MOVING_MIN_SPEED) and o.pts is not None:
                c = av_mod.clearance_to_points(wxy, self._footprint(), o.pts)
                if c < p["avoid_clear"]:
                    return f"障害物{c * 100:.0f}cm"
        return ""

    def _overtake_hit(self, ot: ot_mod.OvertakeResult, followed: rl_mod.RaceLine,
                      index: int) -> tuple[obs_mod.Obstacle | None, float]:
        """追い抜きの計画を使うときの「塞ぐ障害物」とその距離。

        通れる計画がある（"clear"・"avoid"）なら、塞ぐのは車体のすぐ前で当たる物だけ（`_near_hit`。
        計画の外れに備えた最後の砦）。帯の判定（`_blocking`）は使わない——前を走る車は今の位置では
        経路の上に居ても、追いつく頃には先へ進んでいる。通れない（"blocked"）なら、経路のままだと
        最初に当たる相手（付いていく・止まる相手）。
        """
        if ot.status == "blocked" and ot.lead is not None and ot.lead.s_lo > self.vehicle.front_overhang:
            return ot.lead.src, ot.lead.s_lo
        # ★ 並んでいる相手で「通れない」と出ても止まらない（止まると、避けない相手に当てられる）。
        #   車体のすぐ前で当たる物だけを見る
        if not self._obs:
            return None, math.inf
        n = len(followed)
        step = followed.length / max(n, 1)
        hit = self._near_hit(followed, index, step)
        return (hit, self.vehicle.front_overhang) if hit is not None else (None, math.inf)

    def _plan_avoid(self, path: rl_mod.RaceLine, index: int, hit: obs_mod.Obstacle,
                    vs: VehicleState, p: dict[str, float], *, kappa_frac: float) -> bool:
        if not path.closed:
            return False                  # 停止点へ向かう開いた経路では止まるだけ
        self._avoid_room_path = path
        t0 = time.perf_counter()
        v = self.vehicle
        cfg = av_mod.AvoidConfig(
            half_width=v.half_width, front=v.front_overhang, rear=v.rear_overhang,
            kappa_max=v.kappa_max, footprint=tuple(v.footprint),
            # 避けた後の経路で `_blocking` が同じ障害物を拾わないよう、経路の余裕より広く取る
            margin=max(p["avoid_margin"], p["line_margin"]) + 0.01,
            clear=p["avoid_clear"], len_min=p["avoid_len_min"], kappa_frac=kappa_frac,
            predict=p["obstacle_predict"] > 0)

        speed = max(vs.speed, 0.0)
        ahead = speed * speed / (2.0 * max(self._lim(p).a_brake, 0.1)) + 0.6 * speed + 3.5
        # ★ 検出した中心は**見えている表面の点の重心**で、実物の中心より手前に寄る。円柱の
        #   半周が見えていると、実物は重心から推定半径の約1.4倍まで広がる。そのぶん大きく
        #   扱わないと、避けている途中で見る角度が変わるたびに「まだ塞いでいる」と判定されて
        #   止まった（sim.bench の toyota、半径10cmの円柱）
        #   遠くで見つけたときは点が少なく半径を大きく過小評価する（10cm の円柱が 3.6cm に
        #   見えた）ので下限を置く
        def grown(o: obs_mod.Obstacle) -> obs_mod.Obstacle:
            return obs_mod.Obstacle(o.x, o.y, max(_OBS_GROW * o.r, _OBS_MIN_R), o.n, None, o.vx, o.vy)
        grow = [grown(o) for o in self._obs]
        target = grown(hit)
        # ★ 引けなかった直後は、車か障害物が動く（または使ってよい曲率が変わる）まで引き直さない。
        #   （見えている間、毎周期 10Hz で同じ計算をやり直さないため）
        key = (round(hit.x, 1), round(hit.y, 1), kappa_frac)
        if (self._avoid_fail is not None and self._avoid_fail[0] == key
                and self._avoid_fail[2] is path.xy):
            n = len(path)
            moved = abs((index - self._avoid_fail[1] + n // 2) % n - n // 2) * path.length / n
            if moved < 0.2:
                return False
        timed: list[tuple[av_mod.AvoidPlan, rl_mod.RaceLine]] = []   # 使える避け方と、その速度つきの経路
        why: list[str] = []

        def lap_time(plan: av_mod.AvoidPlan) -> float:
            """この避け方で1周する時間（速度を付けて測る。速い避け方を選ぶ）。"""
            rl = self._avoid_timed(plan, p)
            # ★ 今の速度から、この避け方の速度まで落とせないなら使わない（1m/s まで落とす避け方を
            #   3m/s・2.6m 手前で採ると、速すぎるまま横へ振って外れる）。止まれる速度へ減速を続け、
            #   遅くなってから引き直す
            if speed > float(rl.v[index]) + 0.3:
                why.append(f"{'左' if plan.offset > 0 else '右'}{abs(plan.offset) * 100:.0f}cm:"
                           f"減速が間に合わない({float(rl.v[index]):.1f}m/s)")
                return math.inf
            timed.append((plan, rl))
            return rl_mod._travel_time(rl.xy, rl.v, rl.closed)

        plan = av_mod.plan_offset(path, index, target, grow, self._body_check(), cfg,
                                  v_now=speed, ahead_m=ahead, score=lap_time, diag=why,
                                  room=self._avoid_room(path, p))
        self._avoid_ms = (time.perf_counter() - t0) * 1000.0
        chosen = next((rl for q, rl in timed if q is plan), None)
        if chosen is None:
            plan = None                    # 通れる避け方はあったが、どれも減速が間に合わない
        if plan is None:
            self._avoid_fail = (key, index, path.xy)
            self._avoid_why = "・".join(why[:6])
            # 決まった形では通らない。窓の中の線を引き直す計算を別プロセスへ投げる（結果は
            # `_poll_elastic` が次の周期以降に受け取る。それまでは止まれる速度へ減速を続ける）
            if self._elastic_job is None:
                self._elastic_base = path.xy
                self._elastic_job = submit_job(
                    av_mod.plan_elastic, path, index, target, grow, self._body_check(), cfg,
                    v_now=speed, room=self._avoid_room(path, p),
                    # 線の候補どうしを比べる速度。候補は点が違うので、学習中は全体の値（スカラー）を渡す
                    speed=speed_kwargs(p, self.vehicle, self._grip_scalar()),
                    v_tight=p["avoid_speed"], ahead_m=ahead, urgent=True)
            return False
        self._avoid_fail = None
        self._avoid_path = chosen
        self._avoid, self._avoid_base = plan, path
        self._avoid_how = "横ずらし"
        return True

    def _poll_elastic(self, path: rl_mod.RaceLine, index: int, vs: VehicleState,
                      p: dict[str, float]) -> None:
        """別プロセスで引き直した避ける経路（`avoid.plan_elastic`）ができていれば、使えるか確かめて乗る。

        計算の間に状況が変わっていたら捨てる: 経路が差し替わった・もう別の避け方に乗っている・
        車がずらし始めの点を過ぎた・今の速度からその経路の速度まで落とせない。
        """
        job = self._elastic_job
        if job is None or not job.done():
            return
        self._elastic_job = None
        try:
            plan = job.result()
        except Exception as e:                      # noqa: BLE001  避けられなかった扱い（止まる側）
            self._avoid_why = f"引き直しに失敗: {e!r}"[:80]
            return
        if plan is None:
            self._avoid_why = (self._avoid_why + "・引き直しても通れない")[:160]
            return
        if self._elastic_base is not path.xy or self._avoid is not None or index < 0:
            return
        n = len(path)
        if (int(plan.window[0]) - index) % n > n // 2:
            return                                  # もうずらし始めを過ぎた
        self._avoid_room_path = path
        rl = self._avoid_timed(plan, p)
        if max(vs.speed, 0.0) > float(rl.v[index]) + 0.3:
            return
        self._avoid_path = rl
        self._avoid, self._avoid_base = plan, path
        self._avoid_fail = None
        self._avoid_how = "引き直し"

    def _avoid_room(self, path: rl_mod.RaceLine, p: dict[str, float]):
        """経路の各点から左・右へずらせる量 [m]（`avoid.plan_offset` の `room`）。経路と地図ごとに1回作る。

        道幅（法線方向のレイ）から、車体半幅・合格線・コーナーで車体の角が張り出すぶんを引く。
        """
        g = self.slam.grid
        key = (g.seq, p["avoid_clear"])
        if self._room_ref is not path.xy or self._room_key != key:
            self._room_ref = path.xy
            nrm = cl_mod.normals(path.xy)
            left, right = cl_mod.measure(g, path.xy, nrm, MAX_TRACK_WIDTH)
            v = self.vehicle
            keep = (v.half_width + p["avoid_clear"]
                    + rl_mod.body_allowance(rl_mod.curvature(path.xy, True), v.front_overhang,
                                            v.rear_overhang))
            self._room = (np.maximum(left - keep, 0.0), np.maximum(right - keep, 0.0))
            self._room_key = key
        return self._room

    def _sight_cap(self, path: rl_mod.RaceLine, p: dict[str, float]) -> np.ndarray | None:
        """見通しで決まる速度の上限（点ごと）。障害物に対応しない設定なら `None`（抑えない）。

        ★ 壁の先端を回るヘアピンでは、頂点の先が 0.6m 手前まで見えない。そこへ 1.6m/s で入ると、
        先に障害物が居ても止まり切れない（sim.bench の toyota で衝突）。「見えている
        距離の中で止まれる速度」を上限にする。障害物に対応しない（`obstacle_avoid`・`obstacle_stop`
        とも 0）なら掛けない——何も居ない前提のコースで遅くする理由が無い。
        """
        use = float(p["sight_use"])
        if use <= 0.0 or (p["obstacle_avoid"] <= 0 and p["obstacle_stop"] <= 0):
            return None
        g = self.slam.grid
        if self._sight_ref is not path.xy or self._sight_seq != g.seq:
            # ★ 経路の点が見えるかだけを見る（`half_width` は渡さない）。車体が通る帯の両端まで
            #   求めると、凸の角では内側の端が必ず壁の陰になり、どの頂点も這う速度になる
            #   （toyota で 1 周 13.2→25.7s）。内側の壁に寄った障害物は見えるのが遅れる——残る危険
            self._sight = rl_mod.sight_distance(g, path.xy, path.closed)
            self._sight_ref, self._sight_seq = path.xy, g.seq
        lim = self._lim(p)
        # `use` < 1 は「見えている距離の 1/use 倍までなら止まれる」＝当たるとしても減速しきる
        # 手前まで、という緩めた保証。車体前端が届く手前 `_SIGHT_GAP` で止まる前提
        # 空走時間には、障害物を確かめる 1 周ぶんを足す。★「近い物は 2 周期目を待たずに扱う
        #   （`_detect_obstacles`）ので二重」と見て外すと、頂点の先の障害物に 0.9m/s で当たった
        #   （sim.bench の toyota。外す前は 0.2m 手前で止まる）。内側の壁の陰の物は
        #   経路の点より遅れて見え、点群 1 周の取得にも 0.1s かかるぶんを、この項が吸っている
        return rl_mod.sight_speed(self._sight / use, a_brake=lim.a_brake,
                                  react_s=lim.react_s + SCAN_PERIOD_S,
                                  reserve=(self.vehicle.front_overhang + _SIGHT_GAP) / use)

    def _with_sight(self, path: rl_mod.RaceLine, p: dict[str, float]) -> rl_mod.RaceLine:
        """経路の速度に見通しの上限を掛けたもの（`_sight_cap`。掛けないなら `path` そのまま）。"""
        cap = self._sight_cap(path, p)
        if cap is None:
            return path
        key = (self._skey(p), p["obstacle_avoid"] > 0, p["obstacle_stop"] > 0, p["sight_use"],
               self.slam.grid.seq)
        if self._sighted_src is not path or self._sighted_key != key:
            hold = self._grip_hold(path)
            if hold is not None:
                cap = np.minimum(cap, hold)
            self._sighted = self._timed(path, p, cap)
            self._sighted_src, self._sighted_key = path, key
            # 追う速度での 1 周と、上限が無いときの 1 周（`_sight_note`）
            t_free = rl_mod._travel_time(path.xy, path.v, path.closed)
            t_cap = rl_mod._travel_time(self._sighted.xy, self._sighted.v, path.closed)
            self._sight_msg = (f"・★見通しの上限で 1周 {t_cap:.1f}s（上限なし {t_free:.1f}s）"
                               if path.closed and t_cap > t_free * _SIGHT_NOTE_RATIO else "")
        return self._sighted

    def _sight_note(self, path: rl_mod.RaceLine, p: dict[str, float]) -> str:
        """見通しの上限で 1 周が目立って遅くなっていれば、その注記（追う速度での見積もり）。

        経路選択の「見積もり」は上限を掛ける前の線のもの。障害物対応が有効だと実際に追う速度は
        それより遅く、実機では表示 6.2s に対して 8.1s の速度を追っていた。
        """
        return self._sight_msg if self._with_sight(path, p) is not path else ""

    def _avoid_timed(self, plan: av_mod.AvoidPlan, p: dict[str, float]) -> rl_mod.RaceLine:
        """避ける経路に速度を付ける: 曲率で決まる速度（`retime`）と、余裕で決まる上限（`speed_cap`）。
        見通しの上限は元の経路のものを使う（避ける経路は元の経路と同じ添字で、形もほぼ同じ）。"""
        base = self._avoid_room_path if self._avoid_room_path is not None else plan.path
        rl = self._lock_capped(plan.path, p, self._sight_cap(base, p))
        if p["overtake"] > 0:
            return rl                      # 避ける間も速度は曲率と摩擦だけで決める
        cap = av_mod.speed_cap(plan.clearance, p["avoid_clear"], p["avoid_speed"], p["v_max"])
        return av_mod.cap_speed(rl, plan.window, cap, self._lim(p).a_brake, self._lim(p).a_accel)

    def _join_back(self, path: rl_mod.RaceLine, p: dict[str, float]) -> bool:
        """今の位置と**向き**から経路へ合流する一時経路（`avoid.join_in`）に乗せる。乗せた・要らなければ True。

        長さは `_JOIN_LENGTHS` から、曲率が `kappa_limit`（舵で出せる曲率 − 追従の余裕）以下で車体が壁から
        `_JOIN_MIN_CLEAR` 以上離れる中で、速度を付けた 1 周の見積もり時間がいちばん短いものを採る。速度は周回と
        同じ計画（`_lock_capped`: 横・前後の上限・舵の上限）なので、**合流の間も出せる最大の速度で走る**
        （STM32 へは今の車速から `catch_up` で追いつく指令になる）。速度を抑えずに追従だけで乗りに行くと
        大回りして壁に当たる（sim.bench）ので、曲がり方そのものを計画する。作れない（向きが `_JOIN_MAX_HEADING` 超・どの長さも曲がり切れないか壁に
        当たる・開いた経路）なら False（呼び出し側は `join_speed` で乗る）。
        """
        if not path.closed or len(path) < 4:
            return False
        x, y, yaw = self.slam.pose
        j = nearest_index(path, x, y)
        nrm = cl_mod.normals(path.xy)[j]
        d0 = float((x - path.xy[j, 0]) * nrm[0] + (y - path.xy[j, 1]) * nrm[1])
        k = (j + 1) % len(path)
        tang = math.atan2(path.xy[k, 1] - path.xy[j, 1], path.xy[k, 0] - path.xy[j, 0])
        eps = (yaw - tang + math.pi) % (2.0 * math.pi) - math.pi
        self._hint = j
        if abs(d0) < _BLEND_MIN and abs(eps) < math.radians(3.0):
            return True                                  # もう経路の上
        if abs(eps) > _JOIN_MAX_HEADING:
            return False
        body = self._body_check()
        here = float(body.clearance(np.array([[x, y], [x + 0.05 * math.cos(yaw), y + 0.05 * math.sin(yaw)]]))[0])
        need = min(_JOIN_MIN_CLEAR, here - 0.01)
        kap_lim = self._kappa_lim(p)
        best = None
        for length in _JOIN_LENGTHS:
            plan = av_mod.join_in(path, j, d0, math.tan(eps), length, body)
            if plan.clearance < need:
                continue
            if float(np.abs(plan.path.kappa[plan.window]).max()) > kap_lim:
                continue
            rl = self._lock_capped(plan.path, p, None)
            seg = np.hypot(*np.diff(np.vstack([rl.xy, rl.xy[:1]]), axis=0).T)
            t = float(np.sum(seg / np.maximum(rl.v, 0.05)))
            if best is None or t < best[0]:
                best = (t, plan, rl)
        if best is None:
            return False
        _, plan, rl = best
        self._avoid_path = rl
        self._avoid, self._avoid_base = plan, path
        return True

    def _blend_back(self, path: rl_mod.RaceLine, p: dict[str, float]) -> None:
        """今の横ずれから滑らかに経路へ戻る一時経路に乗せる。向きも合わせて合流する `_join_back` を先に試し、
        作れなければ `avoid.blend_in`（`join_speed` で抑える）。"""
        if not path.closed:
            return
        if self._join_back(path, p):
            self._join_tried = self._join_ok = True
            return
        x, y, _ = self.slam.pose
        j = nearest_index(path, x, y)
        nrm = cl_mod.normals(path.xy)[j]
        d0 = float((x - path.xy[j, 0]) * nrm[0] + (y - path.xy[j, 1]) * nrm[1])
        self._hint = j
        if abs(d0) < _BLEND_MIN:
            # ★ ほぼ経路の上に抜けたなら戻り経路は要らない（横ずれ 0cm でも 1.5m を
            #   `join_speed` で走ってしまう）
            return
        plan = av_mod.blend_in(path, j, d0, max(0.8, 6.0 * abs(d0)), self._body_check())
        rl = rl_mod.retime(plan.path, **self._spd(p, plan.path))
        self._avoid_path = av_mod.cap_speed(rl, plan.window, p["join_speed"], self._lim(p).a_brake,
                                            self._lim(p).a_accel)
        self._avoid, self._avoid_base = plan, path

    def _still_clear(self, hit: obs_mod.Obstacle, index: int) -> bool:
        """避けている障害物が「塞いでいる」と出ても、避ける経路の残りで車体が当たらないなら True。

        ★ 遠くで見つけたときは点が少なく半径を小さく見積もる。近づいて見積もりが大きく
        なると、帯（車体半幅＋余裕＋半径）の判定では「まだ塞いでいる」と出て、避けている
        途中で止まった（sim.bench の toyota で2周目）。当たるかどうかを今見えている点で直接測る。
        """
        a = self._avoid
        if a is None or a.obstacle is None or self._avoid_path is None:
            return False
        if math.hypot(hit.x - a.obstacle.x, hit.y - a.obstacle.y) > 0.35 + hit.r:
            return False                       # 別の障害物
        n = len(self._avoid_path)
        end = int(a.window[-1])
        k = (end - index) % n
        idx = (index + np.arange(k + 2)) % n
        return self._clear_of(self._avoid_path.xy[idx], hit) >= _NEAR_CLEAR

    def _clear_of(self, xy: np.ndarray, o: obs_mod.Obstacle) -> float:
        """経路の点列 `xy` に車体を置いたときの、障害物 `o` との余裕 [m]。

        ★ 見えている点があればそれで測る。重心と半径の円で測ると、近づくにつれて重心が
        手前へ約10cm動き、半径（重心からの最大距離）も点のばらつきで膨らんで、横へ避けている
        途中に「当たる」と出て止まった（sim.bench の toyota・半径10cm の円柱で毎周）。
        """
        if o.pts is not None:
            return av_mod.clearance_to_points(xy, self._footprint(), o.pts)
        return av_mod.clearance_along(xy, self._footprint(), [o])

    def _avoid_passed(self, index: int) -> bool:
        """車が避ける窓の終わりを過ぎたか（元の経路へ戻してよい）。"""
        assert self._avoid is not None and self._avoid_path is not None
        n = len(self._avoid_path)
        d = (index - int(self._avoid.window[-1])) % n
        return 0 < d < n // 2

    def _hazard_now(self) -> bool:
        """ハザードを出す状況か。ここでは出さない（駐車を持つ `Slam2dRoute` が上書きする）。"""
        return False

    def _signal_step(self, st: AutoState) -> None:
        """灯火を `st` へ書く。障害物に対応している間は パッシング → 避ける側のウィンカー。"""
        a = self._avoid
        avoiding = a is not None and a.obstacle is not None
        # 前の車に付いていく間（真後ろで追い抜きを待つ・隙が無くて付いていく）も障害物への対応中
        following = self._acc is not None or self._ot_status == "blocked"
        obstacle = (self._hit_now or avoiding or following or self.phase == DETOUR
                    or self._brake_hold is not None)
        side = 0
        if avoiding:
            side = 1 if a.offset > 0 else -1
        elif self.phase == DETOUR:
            side = self._detour_side
        st.passing, st.winker_left, st.winker_right = self._signals.update(
            self._dt, obstacle=obstacle, side=side, hazard=self._hazard_now(),
            follow=following)

    def _clear_avoid(self) -> None:
        self._avoid = self._avoid_path = self._avoid_base = None

    def _avoid_note(self) -> str:
        if self._avoid is None:
            return ""
        if self._avoid.obstacle is None:
            return f"・経路へ戻っている（横ずれ {self._avoid.offset * 100:+.0f}cm から）"
        side = "左" if self._avoid.offset > 0 else "右"
        return (f"・★障害物を{side}へ {abs(self._avoid.offset) * 100:.0f}cm 避けている"
                f"（{self._avoid_how}・余裕 {self._avoid.clearance * 100:.0f}cm）")

    def _body_check(self) -> rl_mod._BodyCheck:
        g = self.slam.grid
        if self._body is None or self._body_seq != g.seq:
            self._body = rl_mod._BodyCheck(g, self._footprint(), closed=False)
            self._body_seq = g.seq
        return self._body

    def _footprint(self) -> tuple:
        v = self.vehicle
        if v.footprint:
            return tuple(v.footprint)
        return ((v.front_overhang, v.half_width), (v.front_overhang, -v.half_width),
                (-v.rear_overhang, -v.half_width), (-v.rear_overhang, v.half_width))

    def _start_detour(self, st: AutoState, path: rl_mod.RaceLine, index: int,
                      hit: obs_mod.Obstacle | None, dist: float, p: dict[str, float],
                      why: str, extra: float = 0.0) -> None:
        """止まって、経路上の障害物の先の姿勢を目標に Hybrid A*（`ParkToPoint`）へ引き継ぐ。

        `extra` [m] は目標をさらに先へ置く距離（経路から横へ離れているぶん、乗るまでに長さが要る）。
        """
        order, s_fwd = av_mod.forward_order(path, index)
        ahead = p["detour_ahead"] + extra
        if hit is not None:
            ahead += dist + hit.r + self.vehicle.rear_overhang
        k = min(int(np.searchsorted(s_fwd, ahead)), len(order) - 2)
        j, j2 = int(order[k]), int(order[k + 1])
        gx, gy = float(path.xy[j, 0]), float(path.xy[j, 1])
        gyaw = math.atan2(float(path.xy[j2, 1]) - gy, float(path.xy[j2, 0]) - gx)
        x, y, yaw = self.slam.pose
        c, s = math.cos(-yaw), math.sin(-yaw)
        lx, ly = c * (gx - x) - s * (gy - y), s * (gx - x) + c * (gy - y)
        lyaw = (gyaw - yaw + math.pi) % (2.0 * math.pi) - math.pi
        self._detour = ParkToPoint()
        self._detour.request_park_target(lx, ly, lyaw)
        self._detour_side = 0 if abs(ly) < 0.15 else (1 if ly > 0 else -1)
        self._detour_error = ""
        self._detour_tries += 1
        self._clear_avoid()
        self._blocked_t = self._stuck_t = 0.0
        self.phase = st.phase = DETOUR
        st.brake = True
        st.target_speed = 0.0
        st.reason = f"{why}。Hybrid A* で {math.hypot(lx, ly):.1f}m 先の経路へ抜ける"

    def _detour_step(self, st: AutoState, scan: Scan, vs: VehicleState,
                     p: dict[str, float]) -> AutoState:
        assert self._detour is not None
        pp = {s.key: s.default for s in ParkToPoint.params}
        # `ParkToPoint.merged` を通らないので、上限はここで掛ける（Pi は Mac より 5〜8 倍遅い）
        pp["plan_budget_ms"] = min(float(p["detour_budget_ms"]), 150.0)
        pp["cruise_speed"] = p["detour_speed"]
        pp["pos_tol_m"] = _DETOUR_POS_TOL
        pp["yaw_tol_deg"] = _DETOUR_YAW_TOL_DEG
        pp["max_maneuver_s"] = _DETOUR_MAX_S
        t0 = time.perf_counter()
        pst = self._detour.plan(scan, vs, pp, self._dt)
        ms = (time.perf_counter() - t0) * 1000.0
        pst.mode, pst.planner, pst.phase = self.id, self.name, DETOUR
        pst.pose_x, pst.pose_y, pst.pose_yaw = st.pose_x, st.pose_y, st.pose_yaw
        pst.match_score = st.match_score
        pst.laps = self.laps
        self._detect_obstacles(pst, scan, p)
        if self._detour.done or self._detour.failed:
            ok = self._detour.done
            self._detour_error = "" if ok else pst.reason
            self._detour = None
            self.phase = pst.phase = RACE
            self._hint = -1
            self._joined = False
            self._join_tried = self._join_ok = False
            pst.brake = True
            pst.target_speed = 0.0
            if ok and self.path is not None:
                self._blend_back(self.path, p)
            pst.reason = ("Hybrid A* で抜けた。経路に滑らかに戻る" if ok
                          else f"Hybrid A* で抜けられなかった（{self._detour_error}）。止まって待つ")
            return pst
        pst.reason = f"迂回（Hybrid A*、{ms:.0f}ms）: {pst.reason}"
        return pst

    # ── 自己位置の見張り（誤った姿勢への貼り付き・車を動かされた） ──

    def _watch_blank(self, scan: Scan) -> None:
        """何も見えない点群（持ち上げた・覆った）を数える。見えたまま見失ったのと区別する（`_localization_ok`）。"""
        n = int(np.count_nonzero(np.asarray(scan.dist, dtype=np.float64) > 0.0))
        if n < _BLANK_POINTS:
            self._kidnap_suspect = True
        # 実機で手に持つと、LiDAR は傾いて床や天井を拾うので空にはならない。車体の傾きで見る
        vs = self._last_vs
        tilted = vs is not None and max(abs(vs.pitch), abs(vs.roll)) > _TILT_RAD
        self._tilt_n = getattr(self, "_tilt_n", 0) + 1 if tilted else 0
        if self._tilt_n >= _TILT_CYCLES:
            self._kidnap_suspect = True

    def _watch_pose(self, st: AutoState, scan: Scan, u, p: dict[str, float]) -> bool:
        """走行中に全域の探索（分枝限定法）で今の姿勢を照らし合わせ、はっきり良い別の姿勢があれば乗り換える。

        ★ 凍結地図の追跡は、合わない点を「地図に無い物」として外すので、離れた所へ置き直されると残りの点で
        **誤った姿勢に貼り付き**、見失いにならないまま走り続けた（`sim.bench --place`、2026-11-19 の基準値で
        3 件とも戻らず）。疑わしいとき（外した点が多い・一致度が低い・見失い）と `_WD_PERIOD_S` ごとに、
        点群 1 つを `_WD_CHUNKS` 周期に分けて全域で探し、その点群の時刻の姿勢と比べる。乗り換えたら True。
        """
        if not gm_mod.available() or self.phase != RACE:
            self._wd_job = None
            return False
        self._wd_since = getattr(self, "_wd_since", 0.0) + self._dt
        job = getattr(self, "_wd_job", None)
        if job is None:
            suspicious = (u.lost or u.score < p["min_score"] + 0.1 or self.slam.filter_doubt
                          or self.slam.dropped_ratio > _WD_DROPPED)
            if not (suspicious or self._wd_since >= _WD_PERIOD_S):
                return False
            g = self.slam.grid
            if self._gmatch is None or self._gmatch.seq != g.seq:
                self._gmatch = gm_mod.GlobalMatcher(g)
            pts = self.slam.deskew_scan(scan)
            self._wd_pts, self._wd_pose0 = pts, tuple(self.slam.pose)
            # 乗り換えるのは今の姿勢より得点が高い候補だけなので、今の姿勢の得点を下限にする（枝刈りが早く効く）
            floor = max(_LOCATE_MIN_SCORE_BB, self._gmatch.score_at(pts, self._wd_pose0))
            self._wd_job = self._gmatch.begin(pts, LOCATE_CANDIDATES, chunks=_WD_CHUNKS, min_score=floor)
            self._wd_since = 0.0
            return False
        if not job.step():
            return False
        self._wd_job = None
        cands = job.result()
        if not cands:
            return False
        best = cands[0]
        x0, y0, yaw0 = self._wd_pose0
        near = (math.hypot(best.x - x0, best.y - y0) <= 0.3
                and abs(math.atan2(math.sin(best.yaw - yaw0), math.cos(best.yaw - yaw0))) <= math.radians(10.0))
        if near or best.score < _WD_MIN_SCORE:
            return False
        cur = self._gmatch.score_at(self._wd_pts, self._wd_pose0)
        others = [c for c in cands[1:] if math.hypot(c.x - best.x, c.y - best.y) > 1.0
                  or abs(math.atan2(math.sin(c.yaw - best.yaw), math.cos(c.yaw - best.yaw))) > math.radians(60.0)]
        if cur >= _WD_SWITCH_RATIO * best.score or (others and others[0].score >= _WD_UNIQUE_RATIO * best.score):
            return False
        # 仕上げて、LOCATE と同じ尺度（`pick_locate`、全点が地図に乗るか）で今の姿勢と比べる。今の姿勢も同じ窓で
        # 仕上げる（追跡の姿勢は少しずれていることがあり、そのままだと不利に比べてしまう）
        win = {"trans": gm_mod.REFINE_TRANS, "rot": gm_mod.REFINE_ROT}
        ref = self.slam.refine(self._wd_pts, Pose2D(best.x, best.y, best.yaw), **win)
        ref_cur = self.slam.refine(self._wd_pts, Pose2D(x0, y0, yaw0), **win)
        if ref is None or ref.inlier < p["min_score"]:
            return False
        g = self.slam.grid
        if getattr(self, "_wd_scorer_seq", None) != g.seq:
            self._wd_scorer, self._wd_scorer_seq = LocateScorer(g), g.seq
        scored = [(locate_score(r), locate_score_robust(self._wd_scorer.fit(self._wd_pts, r.pose, self.slam.lidar_xy)), r)
                  for r in (ref, ref_cur) if r is not None]
        pick, _why = pick_locate(scored)
        if pick is not ref:
            return False
        # 点群の時刻の姿勢 → 今: 点群の時刻からの動き（追跡が出した相対の動き）を新しい姿勢に足す
        x1, y1, yaw1 = self.slam.pose
        c0, s0 = math.cos(-yaw0), math.sin(-yaw0)
        dx, dy = c0 * (x1 - x0) - s0 * (y1 - y0), s0 * (x1 - x0) + c0 * (y1 - y0)
        dyaw = yaw1 - yaw0
        bx, by, byaw = ref.pose
        cb, sb = math.cos(byaw), math.sin(byaw)
        self.slam.set_pose(bx + cb * dx - sb * dy, by + sb * dx + cb * dy, byaw + dyaw)
        self.wd_switches = getattr(self, "wd_switches", 0) + 1
        self._begin_race(st)
        st.pose_x, st.pose_y, st.pose_yaw = self.slam.pose
        self._wd_note = (f"自己位置を全域の探索で直した（{math.hypot(bx - x0, by - y0):.1f}m 離れた姿勢へ。"
                         f"得点 {cur:.2f} → {best.score:.2f}）")
        return True

    def _localization_ok(self, st: AutoState, lost: bool, p: dict[str, float]) -> bool | None:
        """自己位置を信用して走れるか。`None` = 止まる、`True` = 推測航法で続行、`False` = 正常。

        見失い（`lost`）や一致度の低下が `coast_s` 以内なら、推測航法の姿勢（見失った周期は
        frontend が予測をそのまま採る）で経路を追い続ける。1周期でも止めると、壁越しに
        別の部屋が一瞬見えただけで急停止する。経路に乗る前（自己位置の復元直後）は続行しない。
        """
        if not (lost or st.match_score < p["min_score"]):
            self._kidnap_suspect = False
            if self._coast_t > 0.0:
                # 見失いから戻った周期は、自己位置が最大で探し直しの幅（数十cm）跳ぶ。直後の横偏差を
                # 横グリップの前兆（線から外れた）と取り違えない
                self._grip_quiet(self._grip_gate_t, "自己位置が戻った直後")
            self._coast_t = 0.0
            self._lost_still_t = 0.0
            return False
        self._coast_t += self._dt
        # ★ 何も見えない点群（持ち上げられた）の後の見失いは、車を置き直された疑い。推測航法の姿勢は当てに
        #   ならないので続行せず止まって探す（基準値では続行の 1.5 秒で壁に当たっていた）
        if (self._joined and p["coast_s"] > 0.0 and self._coast_t <= p["coast_s"]
                and not getattr(self, "_kidnap_suspect", False)):
            return True
        st.reason = (f"自己位置が信用できない（一致度 {st.match_score:.2f} < "
                     f"{p['min_score']:.2f}"
                     + (f"・{self._coast_t:.1f}s 続いた" if p["coast_s"] > 0.0 else "") + "）")
        # 走り続けていない（止まっている）のに信用できない状態が続くなら、追跡の探索幅の外へ
        # ずれている。今の姿勢を種にして全域探索へ戻る（ここへ来た時点で指令は止めている）
        if abs(self._speed_now) < _STILL_SPEED and self.phase == RACE:
            self._lost_still_t += self._dt
            if self._lost_still_t >= LOST_RELOCATE_S:
                self._back_to_locate()
                st.phase = self.phase
                st.reason = "自己位置を見失ったまま止まっている。地図の全域から探し直す"
        else:
            self._lost_still_t = 0.0
        return None

    def _back_to_locate(self) -> None:
        """走行中に見失ったまま止まったとき、`LOCATE`からやり直す。
        地図・経路・周回数は残す（`_locate()`が復元できれば`RACE`へ戻る）。

        まず今の推定姿勢で 1 回だけ照合し（`_locate_at_pose`）、外れたら全域を探す。全域の探索が分枝限定法
        （`globalmatch`）なら数周期で終わるので、種の周りに絞らない（置き直された車は種から遠い）。"""
        self._lost_still_t = 0.0
        self._coast_t = 0.0
        self._kidnap_suspect = False
        self._reloc_race = True
        if gm_mod.available():
            self._locate_pose = tuple(self.slam.pose)
            self._locate_seed = None
        else:
            self._locate_seed = (self.slam.pose.x, self.slam.pose.y)
        self._locate_seed_r = None
        self._loc_hint = None
        self._localizer = None
        self._loc_cands = None
        self.phase = LOCATE

    def _low_batt(self, st: AutoState, vs: VehicleState, p: dict[str, float]) -> bool:
        """駆動電池の電圧低下（STM32 の警告 `fault_drive_undervoltage`）が `batt_low_s` 続いたら、線を追いながら止まる。

        止めたら、自動運転を解除して入れ直すまで戻らない（止まると電圧が戻って警告が消えるので、戻すと走っては止まるを
        繰り返す）。2026-10-26 `surge_20261026_104056`: 警告（7.75V）から 6.7 秒全開で走り続け、7.6V で MD が 3 台とも落ちて
        舵が固まったまま壁に当たった。満充電の走行（最低 9.75V）では一度も立っていない。戻り値は止めたか。
        """
        low = bool(vs.flags & FLG_FAULT_DRIVE_UNDERVOLTAGE) and vs.armed
        self._batt_t = self._batt_t + self._dt if low else 0.0
        if self._batt_t >= p["batt_low_s"]:
            self._batt_stop = True
        if not self._batt_stop:
            return False
        st.target_speed = 0.0
        st.reason = (f"★駆動電池の電圧低下（{vs.batt_voltage[0]:.2f}V）が続いたので止まった。"
                     "充電してから自動運転を入れ直す")
        return True

    def _md_fault(self, st: AutoState, vs: VehicleState, p: dict[str, float]) -> str | None:
        """後輪のモータドライバが無応答・舵が追従しない（`VehicleState.steer_hold`）ときの抑え。
        戻り値は reason に足す注記、止めたら `None`。

        実機で駆動バッテリーが垂れ、加速のたびに右後輪の MD が約5秒落ちた。その間の
        加速は 1.7→0.6 m/s²、制動は −2.5→−1.4 m/s²。**約5秒で戻るので止めずに速度を抑える**
        （DISARM は人が解くまで戻らない。両輪とも落ちると制動も効かないので、0 を指令して
        舵だけ経路を追い、戻るのを待つ）。

        ★ `md_status` が 0（一度も状態が来ていない・テストの既定値）は故障と見なさない。
        """
        if vs.steer_hold:
            # 舵が指令に追従しない。io_node が ARM のまま制動して待っている（`raspi/core/steer_guard.py`）。
            # こちらも止まる指令にしておき（戻ったときにいきなり走行速度を出さない）、この間は学習しない
            st.target_speed = 0.0
            st.brake = True
            st.reason = "★舵が指令に追従しない。止まって舵が戻るのを待つ"
            return None
        down = [bool(s) and not (s & MDS_COMM_OK) for s in vs.md_status[:2]]
        if not any(down) or not vs.armed:
            self._md_t = 0.0
            return ""
        if all(down):
            st.target_speed = 0.0
            st.brake = True
            st.reason = "★後輪の MD が両方とも無応答（駆動も制動も効かない）。戻るのを待つ"
            return None
        self._md_t += self._dt
        side = "左" if down[0] else "右"
        if self._md_t > p["md_fault_s"]:
            st.target_speed = 0.0
            st.brake = True
            st.reason = (f"★{side}後輪の MD が {self._md_t:.0f}s 無応答。止まって戻るのを待つ"
                         "（駆動バッテリーを確かめる）")
            return None
        st.target_speed = min(st.target_speed, p["md_fault_speed"])
        return f"・★{side}後輪 MD 無応答（減速）"

    def _coast_note(self, coasting: bool, p: dict[str, float]) -> str:
        occl = (f"・★点群の半分以上が地図に無い物で遮られている（壁に乗った点 {self.slam.wall_hits}）"
                if self.slam.filter_doubt else "")
        if not coasting:
            return occl
        return f"・★推測航法で続行 {self._coast_t:.1f}/{p['coast_s']:.1f}s" + occl

    def _retime(self, p: dict[str, float]) -> None:
        """速度の設定が変わっていたら、経路の速度プロファイルだけを作り直す。

        ★ 保存した地図の速度は地図を作ったときの設定のまま（`rl_mod.retime`）。
        `request_load()` の後はここで必ず1回作り直される。
        """
        key = self._skey(p)
        if key == self._speed_key or self.path is None:
            return
        self.path = self._timed(self.path, p, self._grip_hold(self.path))
        self._speed_key = key
        self._map_dirty = True

    # ── 横グリップの学習（`nav/grip.py`。`slam2d_route` と共通） ──

    def _skey(self, p: dict[str, float]) -> tuple:
        """速度プロファイルを作り直す鍵。学習中は、学習した値の版（`_grip_tok`）も入れる。"""
        lock = self._lock_a(p)
        return speed_key(p) + ((self._grip_tok,) if self._grip_on else ()) + ((lock,) if lock is not None else ())

    def _spd(self, p: dict[str, float], path: rl_mod.RaceLine) -> dict:
        """`path` に速度を付ける設定（`speed_kwargs`）。学習中は点ごとの横の限界と、学習した
        加速・減速の上限を通す。"""
        lv = self._grip_levels(path)
        if lv is None:
            return speed_kwargs(p, self.vehicle)
        m = self._grip.map
        # 前後の上限は、横の使い具合ごとの包絡（実測から学習した g-g 図、`grip.LongLearner`）
        return speed_kwargs(p, self.vehicle, dict(a_lat=lv[0], a_grip=lv[1], a_accel=m.accel,
                                                  a_brake=m.decel, env=(tuple(m.acc), tuple(m.dec))))

    def _timed(self, path: rl_mod.RaceLine, p: dict[str, float],
               v_cap: np.ndarray | None = None) -> rl_mod.RaceLine:
        """周回の経路に今の設定と学習値で速度を付ける。舵が上限になる所は `lock_speed_cap` で抑える。"""
        rl = self._lock_capped(path, p, v_cap)
        # `_grip_begin` が「足元は前の速度のまま」の上限に使う
        self._grip_plain = (path.xy, rl.v)
        return rl

    def _lock_a(self, p: dict[str, float]) -> float | None:
        """速度の計画に使う、舵の上限で出せる横加速度（`us_learn` が 0 なら `None`）。鍵に使うので 0.1 刻みに丸める。"""
        a = self._us.a_lock if p.get("us_learn", 0) > 0 else None
        return None if a is None else round(a, 1)

    def _lock_capped(self, path: rl_mod.RaceLine, p: dict[str, float],
                     v_cap: np.ndarray | None) -> rl_mod.RaceLine:
        """`retime` に、舵が上限になる所の上限（`lock_speed_cap`）を足したもの。"""
        kw = self._spd(p, path)
        rl = rl_mod.retime(path, v_cap=v_cap, **kw)
        cap = lock_speed_cap(path, rl.v, p, self.vehicle, self._lock_a(p), self._us_k(p))
        if cap is None:
            return rl
        return rl_mod.retime(path, v_cap=cap if v_cap is None else np.minimum(v_cap, cap), **kw)

    def _grip_quiet(self, t_ns: int, why: str) -> None:
        """時刻 `t_ns` から `_GRIP_SWITCH_QUIET_S` のあいだ学習を止める（`_grip_end` のゲート）。"""
        self._grip_quiet_ns = int(t_ns) + int(_GRIP_SWITCH_QUIET_S * 1e9)
        self._grip_quiet_why = why

    def _grip_learned(self) -> tuple[float, float, float] | None:
        """学習した全体の値 `(横, 加速, 減速)` [m/s²]（学習していない・まだ値が無いなら `None`）。"""
        m = self._grip.map
        if not self._grip_on or m.level <= 0.0 or m.accel <= 0.0 or m.decel <= 0.0:
            return None
        return m.level, m.accel, m.decel

    def _grip_scalar(self) -> dict | None:
        """`speed_kwargs` の `grip` に渡す全体の値（回避の線の比較用）。"""
        lv = self._grip_learned()
        if lv is None:
            return None
        return dict(a_lat=lv[0], a_grip=lv[0], a_accel=lv[1], a_brake=lv[2])

    def _grip_line_kw(self) -> dict | None:
        """ラインを引く計算に渡す学習値。`grip_reline` が 0 なら `None`（同定値で引く）。"""
        if (self._last_p or {}).get("grip_reline", 0) <= 0:
            return None
        return self._grip_scalar()

    def _lim(self, p: dict[str, float]) -> Limits:
        """今の走りの上限（学習中は学習した値）。"""
        return limits(p, self.vehicle, self._grip_learned())

    def _kappa_lim(self, p: dict[str, float]) -> float:
        """今の線が守るべき曲率の上限（`kappa_limit`。ラインを引くときと同じ横の上限・K で測る）。"""
        kw = self._grip_line_kw()
        return kappa_limit(p, self.vehicle, None if kw is None else kw.get("a_lat"), self._us_k(p))

    def _grip_worse(self, old: rl_mod.RaceLine | None, new: rl_mod.RaceLine) -> bool:
        """学習値で引き直した線 `new` が、今の線 `old` より「曲がり切れない区間」が長いか。

        ★ 横の限界を高くして引くと、最小時間へ寄せた結果、車の曲がれる限界を超える所が残ることが
        ある（真値 0.70 で 4.9m。そこへ乗り換えて壁に当たった、sim.bench）。そういう線は採らない。
        """
        if old is None:
            return False
        lim = self._kappa_lim(self._last_p or {})
        return (rl_mod.tight_sections(new.xy, new.closed, lim)[0]
                > rl_mod.tight_sections(old.xy, old.closed, lim)[0] + 0.05)

    def _grip_line_stale(self) -> bool:
        """今のラインが、学習した値と違う限界で引いたものか（＝引き直す）。

        学習が落ち着いてから（横が収束し、減速も決まってから。「下げるだけ」のときは保存した
        値を読んだ時点で）、ラインを引いたときの値と 3% 以上違えば引き直す。値が動いている間は
        引き直さない（引き直しは数秒かかり、できた線へは乗れる場所で移る）。
        """
        lv = self._grip_learned()
        if lv is None:
            return self._grip_line is not None  # 学習を切った。同定値の線へ戻す
        if (self._last_p or {}).get("grip_reline", 0) <= 0:
            return False
        g = self._grip
        if not (g.down_only or (g.converged and g.long.dec_done)):
            return False
        built = self._grip_line
        return built is None or any(abs(a - b) > 0.03 * b for a, b in zip(lv, built))

    def _grip_levels(self, path: rl_mod.RaceLine) -> tuple[np.ndarray, np.ndarray] | None:
        """経路の各点の `(求める横加速度, 限界の見積もり)` [m/s²]（学習していなければ `None` = 同定値）。"""
        if not self._grip_on:
            return None
        g = self._grip
        key = g.ver
        for ref, k, arr in self._grip_cache:
            if ref is path.xy and k == key:
                return arr
        arr = g.levels(path.xy)
        self._grip_cache = [(path.xy, key, arr)] + self._grip_cache[:2]
        return arr

    def _grip_tight(self, path: rl_mod.RaceLine, p: dict[str, float]) -> np.ndarray:
        """経路の各点が「曲がり切れない区間」（の前後 0.4m）にあるか（`_tight_note` と同じ基準）。

        そこは舵が上限に張り付き、速度に関係なく膨らむ。グリップの前兆と取り違えないよう、
        学習から外す。
        """
        lim = self._kappa_lim(p)
        key = (round(lim, 3),)
        if self._grip_tight_ref is not path.xy or self._grip_tight_key != key:
            over = rl_mod.speed_kappa(path.xy, path.closed) > lim * 1.01
            out = over.copy()
            for k in range(1, 5):
                if path.closed:
                    out |= np.roll(over, k) | np.roll(over, -k)
                else:
                    out[k:] |= over[:-k]
                    out[:-k] |= over[k:]
            self._grip_tight_ref, self._grip_tight_key, self._grip_tight_arr = path.xy, key, out
        return self._grip_tight_arr

    def _grip_hold(self, path: rl_mod.RaceLine) -> np.ndarray | None:
        """学習で上げた直後、車の先の一定距離は前の速度のままにする上限（点ごと。無ければ `None`）。"""
        h = self._grip_hold_cap
        return h[1] if h is not None and h[0] is path.xy else None

    def _grip_make(self) -> grip_mod.GripLearner:
        v = self.vehicle
        return grip_mod.GripLearner(yaw_wn=v.yaw_natural_freq_rad_s, yaw_zeta=v.yaw_damping)

    def _grip_begin(self, vs: VehicleState, p: dict[str, float]) -> None:
        """周期の初めに学習の設定を渡し、値が変わっていれば速度の作り直しを予約する。

        ★ 上げた速度は車より十分先の点にだけ反映する。上げただけの変更なら、車の先
        `_GRIP_AHEAD_M`（または `_GRIP_AHEAD_S` 秒ぶん）は今の速度を上限に残し、そこを抜けたら外す。
        下げる変更は全体へすぐ反映する。
        """
        on = p.get("grip_learn", 0) > 0
        if on != self._grip_on:
            self._grip_on = on
            self._grip_hold_cap = None
            self._grip_ver = (-1, -1)
        # この先の判断で止まる・抑える場合に備えて、いったん「学習しない」にしておく（`_grip_end`）
        self._grip_gate = "走行を抑えている"
        self._grip_gate_t = int(vs.t_capture)
        self._grip_capped = False
        if not on:
            return
        g = self._grip
        down_only = p["grip_down_only"] > 0
        v = self.vehicle
        g.configure(init_level=p["grip_init"] * v.a_lat_max,
                    max_level=p["grip_max"],
                    down_only=down_only)
        # 安全装置 2（線から外れた）のしきい値も壁からの余裕に合わせる（`_cross_cap` と同じ割合。内外の小さい方）。
        # 固定の 0.12m は余裕 0.08m より大きく、壁に届いてから働いていた
        g.cfg.cross_thr = _SAT_CROSS_FRAC * min(wall_margins(p))
        # 前後の上限の包絡は、校正の値（直線）に既定の形を掛けた所から始め、計画が包絡で決まっている所で実際に出た値に
        # 合わせる（`grip.LongLearner`）。校正の値は出発点にだけ使う。天井は目標車速のランプの上限
        # `[safety] cmd_accel_limit_m_s2`（それより上は指令が届かない）
        g.long.configure(acc_init=v.a_accel_max, dec_init=v.a_decel_max,
                         acc_max=v.speed_ramp_max_m_s2, dec_max=v.speed_ramp_max_m_s2,
                         down_only=down_only, loop_tau_s=v.speed_loop_tau_s)
        path, i = self.path, self._hint
        n = len(path) if path is not None else 0
        hold = self._grip_hold_cap
        ver = (g.ver + g.long.ver, g.ver_down + g.long.ver_down)
        if ver != self._grip_ver:
            raised = self._grip_ver[0] >= 0 and ver[1] == self._grip_ver[1]
            self._grip_ver = ver
            self._grip_tok += 1
            self._grip_hold_cap = None
            if raised and path is not None and path.closed and 0 <= i < n and len(path.v) == n:
                m = int(max(_GRIP_AHEAD_M, abs(vs.speed) * _GRIP_AHEAD_S) / (path.length / n)) + 1
                cap = np.full(n, np.inf)
                idx = (i + np.arange(min(m, n))) % n
                plain = self._grip_plain
                src = plain[1] if plain is not None and plain[0] is path.xy and len(plain[1]) == n \
                    else path.v
                cap[idx] = src[idx]
                self._grip_hold_cap = (path.xy, cap, i, m)
            else:
                g.long.note_change()            # 足元のプロファイルが変わる
        elif hold is not None and (path is None or hold[0] is not path.xy
                                   or (i - hold[2]) % max(n, 1) >= hold[3]):
            self._grip_hold_cap = None          # 窓を抜けた。上限を外して作り直す
            self._grip_tok += 1
            g.long.note_change()

    def _grip_end(self, st: AutoState, vs: VehicleState, p: dict[str, float],
                  path: rl_mod.RaceLine, pp, hit, coasting: bool, md_note: str) -> str:
        """この周期が「通常の周回」なら学習を許し、前兆で落とした速度を指令に掛ける。reason の注記を返す。

        学習を止める: 経路に乗るまで・推測航法（自己位置の一致度が低い）・障害物の回避・MD 無応答・
        舵が上限・曲がり切れない区間・見通しで速度を抑えている区間。止まる／制動する周期は
        `_grip_begin` が入れた「走行を抑えている」のまま。
        """
        if not self._grip_on:
            return ""
        g = self._grip
        i = pp.index
        followed = self._tick_path
        gate = ""
        # 「舵が上限」と、その後の横偏差が戻るまで（`_GRIP_SAT_*`）
        sat = abs(st.target_steer) >= GRIP_STEER_GATE * self.vehicle.max_steer
        self._grip_sat_ns, self._grip_sat_cross = steer_sat_hold(
            self._grip_sat_ns, self._grip_sat_cross, sat, abs(pp.cross_track), vs.t_capture)
        if not self._joined:
            gate = "経路に乗るまで"
        elif coasting:
            gate = "推測航法"
        elif self._avoid is not None or hit is not None:
            gate = "障害物"
        elif md_note:
            gate = "MD無応答"
        elif sat:
            gate = "舵が上限"
        elif self._grip_sat_ns:
            gate = "舵が上限の直後"
        elif vs.t_capture < self._grip_quiet_ns:
            gate = self._grip_quiet_why or "線を乗り換えた直後"
        elif 0 <= i < len(path) and self._grip_tight(path, p)[i]:
            gate = "曲がり切れない区間"
        elif (followed is not None and followed is not path and len(followed) == len(path)
              and 0 <= i < len(path) and followed.v[i] < path.v[i] - 0.02):
            gate = "見通しの上限"
        self._grip_gate = gate
        g.observe_cross(0.0 if gate else pp.cross_track)
        if path.closed and len(path.v) == len(path):
            # 計画のラップ（減速を試す形を重ねる前の速度で）と、横の上限だけを学習の「比べる相手」へ
            # 戻したときのラップ。加速・減速が変わって縮んだぶんを、横を上げた効果と分ける
            plain = self._grip_plain
            v = plain[1] if plain is not None and plain[0] is path.xy and len(plain[1]) == len(path) \
                else path.v
            ref = g.ref_level
            if self._grip_plan[0] is not v or self._grip_plan[1] != ref:
                lap_ref = 0.0
                if ref > 0.0:
                    # 横の上限だけを採用済みの段に戻す（前後の包絡は今のまま）
                    kw = dict(self._spd(p, path))
                    kw["a_lat"] = kw["a_grip"] = np.full(len(path), max(ref, g.floor))
                    lap_ref = rl_mod._travel_time(path.xy, rl_mod.retime(path, **kw).v, True)
                self._grip_plan = (v, ref, rl_mod._travel_time(path.xy, v, True), lap_ref)
            g.observe_plan(self._grip_plan[2], self._grip_plan[3])
        t = vs.t_capture / 1e9
        cap = self._grip_cap()
        if cap is not None and cap[0] < st.target_speed:
            st.target_speed, st.accel_limit = cap
            self._grip_capped = True
        if t - self._grip_save_t > _GRIP_SAVE_S:
            self._grip_save_t = t
            self._grip_save()
        m = g.map
        lg = g.long
        # 記録から判定を追えるように（`AutoState.grip`）。実機では真値が無いので、これが唯一の手がかり
        st.grip = {
            "lat": round(m.level, 3), "acc": round(m.accel, 3), "dec": round(m.decel, 3),
            "v_plan": round(self._grip_vp or 0.0, 3), "a_plan": round(self._grip_ax, 3),
            "events": len(g.events),
            "win": lg.windows, "lag_dec": round(float(lg.last), 3),
            **lg.diag(),
            # この地図で学習を終えた値（`GripMap.best_*`）から始めたか・その値（0 = まだ無い）
            "from_best": 1.0 if g.from_best else 0.0,
            "best_lat": round(m.best_lat, 3),
            **g.diag(),
        }
        last = f"・直近 {g.events[-1]['kind']}" if g.events else ""
        prior = "・地図の確定値から開始" if g.from_best else ""
        # 前後は包絡（横の使い具合 0/0.5/1）。u = 0 の点は直線で全開にする所が無いコースでは測れず、出発点のまま残る
        env = lambda vals: "/".join(f"{x:.2f}" for x in vals)  # noqa: E731
        return (f"・学習 横 {m.level:.2f}・加速 {env(m.acc)}・減速 {env(m.dec)}m/s²"
                f"（{g.state(gate)}・前兆 {len(g.events)}回{last}{prior}）")

    def _grip_cap(self) -> tuple[float, float] | None:
        """前兆で落としている `(目標速度 [m/s], 落とす速さ [m/s²])`。落としていなければ `None`。

        落とす速さを限界の一部に抑えるのは、強く減速するとそのぶん横に使える力が減るため。
        """
        g = self._grip
        if not self._grip_on or g.cap is None:
            return None
        return g.cap, max(0.5, g.cfg.cap_decel * g.map.level)

    def _grip_observe(self, vs: VehicleState) -> None:
        """車両状態 1 つぶんを学習へ渡す（100Hz）。姿勢は車速とジャイロで今へ進めたもの。"""
        t = int(vs.t_capture)
        gate = self._grip_gate
        if not gate and t - self._grip_gate_t > 300_000_000:
            gate = "計画が止まっている"
        g = self._grip
        x, y, _ = self.slam.pose_now(vs)
        v = self.vehicle
        kappa = math.tan(v.steer_map.effective(vs.steer_actual)) / v.wheelbase
        # 追いつく途中（`speedctl.catch_up`）は、計画の加速度ではなく今の車速から届く速度を指令して
        # いる。加速・減速の測定には使わない（横は見る）
        g.observe(t / 1e9, x, y, vs.speed, vs.yaw_rate, kappa, a_x=self._grip_ax, gate=gate,
                  tc_active=vs.tc_active, v_plan=self._grip_vp,
                  long_gate="追いつく途中" if self._grip_catch else "", u_plan=self._grip_u,
                  a_y=float(vs.accel[1]) if vs.imu_ok and len(vs.accel) > 1 else None)

    def _grip_load(self, name: str) -> None:
        """地図 `name` の横に保存した学習値を読む（無ければ初期値から）。地図をまたぐ記録は持たない。"""
        self._grip_save()
        g = self._grip
        g.reset()
        self._grip_name = name
        self._grip_cache = []
        self._grip_hold_cap = None
        self._grip_ver = (-1, -1)
        self._grip_tok += 1
        self._grip_saved = (0, 0.0)
        self._us.reset()
        self._us_saved = (0.0, 0.0)
        text = mapstore.load_grip(name)
        if not text:
            return                              # 新しい地図は同定値 × `grip_init` から学習する
        try:
            m = grip_mod.GripMap.from_json(text)
            g.load(m)
            # アンダーステア勾配は保存した値から（推定が使えるようになるまではこのまま）
            self._us.reset(prior=m.understeer, lock_prior=m.lock_ay)
            self._us_saved = (m.understeer, m.lock_ay)
        except (ValueError, TypeError, KeyError):
            pass                                # 壊れた・古い形式。初期値から学習し直す

    def _grip_save(self) -> None:
        """学習した値を地図の横へ書く（学習器が保存に値すると言い（`worth_saving`）、前回から
        変わっているときだけ）。"""
        g = getattr(self, "_grip", None)
        name = getattr(self, "_grip_name", "")
        if g is None or not name:
            return
        g.mark_best()
        us = self._us
        if us.ready:
            g.map.understeer, g.map.understeer_s = us.k, us.strong_s
        lock_ay = us.a_lock or 0.0
        g.map.lock_ay = lock_ay
        us_now = (us.k if us.ready else self._us_saved[0], lock_ay)
        us_new = abs(us_now[0] - self._us_saved[0]) > 1e-4 or abs(us_now[1] - self._us_saved[1]) > 0.01
        if not g.worth_saving():
            if us_new:
                # 横グリップは保存する段階でない（読み込んだ値を `back_off` 倍した途中など）。ファイルの K・`a_lock` だけを書き換える
                self._us_saved = us_now
                try:
                    text = mapstore.load_grip(name)
                    m = grip_mod.GripMap.from_json(text) if text else grip_mod.GripMap()
                    m.understeer, m.understeer_s = g.map.understeer, g.map.understeer_s
                    m.lock_ay = lock_ay
                    mapstore.save_grip(name, m.to_json())
                except (OSError, ValueError):
                    pass
            return
        m = g.map
        self._us_saved = us_now
        key = (g.ver + g.long.ver, m.best_lat, tuple(m.best_acc), tuple(m.best_dec), round(m.understeer, 5),
               round(m.lock_ay, 2))
        if key == self._grip_saved:
            return
        self._grip_saved = key
        try:
            mapstore.save_grip(name, g.map.to_json())
        except OSError:
            pass

    # ── 経路に乗る・外れたら乗り直す（`slam2d_route` と共通） ──

    def _join_cap(self, st: AutoState, pp, path, pose, p: dict[str, float]) -> None:
        """経路に乗る（横8cm・向き15°以内）までは `join_speed` に抑える。

        ★ 走り出し（LOCATE 直後）の車は経路から横に10〜30cm・向きに25°ずれている。
        抑えないと最高速のまま大回りして壁に当たった（toyota/toyota2 の sim.bench、
        このplannerも同じ bench で衝突・61cm 外れて0周だった）。
        """
        if self._joined:
            return
        if abs(pp.cross_track) < 0.08 and _heading_err(path, pp.index, pose[2]) < math.radians(15):
            self._joined = True
            return
        if self._join_ok:
            return                  # 合流の一時経路の上を、その速度の計画で走っている（`_join_back`）
        st.target_speed = min(st.target_speed, p["join_speed"])

    def _off_route(self, st: AutoState, pp, vs: VehicleState, p: dict[str, float],
                   path: rl_mod.RaceLine) -> bool:
        """経路から外れすぎたら止める（True を返す）。**止まったまま終わらせない**:
        閉じた経路なら、止まって `_REJOIN_WAIT_S` 経ったら Hybrid A* で経路の先へ戻る
        （後退・切り返しも使う。抜けたら `_blend_back` で滑らかに乗る）。Hybrid A* を
        `DETOUR_TRIES` 回試しても戻れないか開いた経路なら、1秒止まったら最寄り点を探し直し、
        `join_speed` で乗り直す（3回まで）。乗り直し中は上限を 1.5 倍に広げる（乗りに行く途中で止まらないように）。

        ★ 追従（Pure Pursuit/MPC）だけで乗り直すと、横へ大きく外れた・向きが大きくずれた所から
        壁の側へ切って当たり、`join_speed` で壁を押し続けた（sim.bench --hijack、49cm 外れて 40s 動けない）
        """
        limit = p["max_cross"] * (1.0 if self._joined else 1.5)
        if abs(pp.cross_track) > limit:
            if abs(vs.speed) < 0.05:
                self._off_t += self._dt
            if (path.closed and vs.armed and self._off_t >= _REJOIN_WAIT_S
                    and self._detour_tries < DETOUR_TRIES):
                self._off_t = 0.0
                self._start_detour(st, path, pp.index, None, 0.0, p,
                                   f"経路から {abs(pp.cross_track) * 100:.0f}cm 離れた",
                                   extra=abs(pp.cross_track))
                return True
            if self._off_t >= 1.0 and self._rejoins < 3:
                self._off_t = 0.0
                self._rejoins += 1
                self._joined = False
                self._join_tried = self._join_ok = False
                self._hint = -1
            st.reason = (f"経路から {abs(pp.cross_track) * 100:.0f}cm 離れた"
                         f"（上限 {limit * 100:.0f}cm）。"
                         + ("止まってから乗り直す" if self._rejoins < 3
                            else "乗り直しを3回試したので止まる"))
            return True
        self._off_t = 0.0
        if self._joined and self._rejoins and abs(pp.cross_track) < 0.05:
            self._rejoins = 0                 # 経路に戻れたら数え直す
        return False

    def close(self) -> None:
        """この planner が投げた計算を捨てる（プロセスは使い回すので止めない）。"""
        # `_job`・`_stop_job` は `slam2d_route`
        for name in ("_line_job", "_build_job", "_elastic_job", "_job", "_stop_job"):
            self._drop_job(name)
        self._grip_save()

    # ── GUI へ渡す重い状態 ──

    def snapshot(self) -> AutoMap | None:
        g = self.slam.grid
        fresh = g.seq - self._map_seq
        if (self._map is not None and not self._map_dirty
                and fresh < _MAP_EVERY and g.frozen == self._map_frozen):
            return self._map

        m = AutoMap(map_seq=g.seq, resolution=g.resolution,
                    origin_x=g.origin[0], origin_y=g.origin[1],
                    width=g.width, height=g.height,
                    cells=pack_trinary(g.trinary()),
                    map_name=self._active_map_name)
        if self.centerline is not None:
            m.centerline = self.centerline.xy.reshape(-1).tolist()
        elif self._loaded_centerline_xy is not None:
            # 保存済み地図から読み込んだ場合、`self.centerline`はEXPLORE→BUILDの
            # 自前生成専用なので空のまま（`request_load()`参照）
            m.centerline = np.asarray(self._loaded_centerline_xy).reshape(-1).tolist()
        if self.path is not None:
            m.raceline = self.path.xy.reshape(-1).tolist()
            m.raceline_v = self.path.v.tolist()
        # ★ 詰め直したら経路の版を進める。`planning_node`・`telemetry_node` は
        #   `(map_seq, route_seq)` が変わったときだけ流すので、凍結した地図（`map_seq` が
        #   動かない）の上で経路だけ変わると配られなかった——BUILD でできた中心線とライン、
        #   読み込み後に引き直したライン、設定を変えて作り直した速度が GUI に届かず、
        #   DONE での手動保存も「保存できる地図が無い」になった
        self._map_ver += 1
        m.route_seq = self._map_ver
        self._map = m
        self._map_seq = g.seq
        self._map_frozen = g.frozen
        self._map_dirty = False
        return m
