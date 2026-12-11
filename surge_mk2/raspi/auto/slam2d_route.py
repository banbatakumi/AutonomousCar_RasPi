"""経路選択走行（`slam2d`版）— 分岐のあるコースを、経由点のグループで経路を選んで走る。

`slam2d_raceline.Slam2dRaceLine` の派生。**地図作成（EXPLORE）・自己位置の復元
（LOCATE）・地図の保存はそのまま使い、経路の作り方（BUILD）と走り方（RACE）だけを
差し替える。** 分岐の無いコースで両者を並べて比べられるよう、別 planner にしてある。

## 何が違うか

| | `slam2d_raceline` | `slam2d_route`（これ） |
|---|---|---|
| 経路の元 | 地図作成の最後の1周の軌跡 | 地図全体の道路グラフ（`nav/roadgraph.py`） |
| 分岐 | 走った枝しか無い | 経由点で選ぶ（`nav/route.py`） |
| 道幅の測り方 | 地図全体でレイ | 選んだ経路の回廊だけでレイ（分岐の口で測りすぎない） |
| 走行中の切替 | なし | グループA〜D（GUI・信号認識、`nav/route_switch.py`） |
| 終わり方 | 走り続ける | ミッション（n周／t秒 → 停止点で停止 or 駐車） |

経由点を1つも置いていない間は**自動経路**（キー `"auto"`）で走る。スタート（地図作成の
出発点とその向き）から出て戻る**周回ルートを道路グラフ上で全部挙げ**（`route.enumerate_loops`）、
それぞれレーシングラインを引いて**見積もりのラップタイムが最短のもの**を選ぶ（地図作成で
走った1周には頼らない）。ルールで通れない道は経路の設定の `avoid_rects`（避ける範囲。道路グラフを
作る前に地図へ壁として塗る、`route_config.paint_avoid`）か `avoid`（避ける点）で除く。
**自動経路の経由点は経路の設定（グループA〜D）には書き込まない**——経由点は人間が全部決める
。**グループ（A〜D）も同じ周回の中から、経由点の枝を全部通るものの最速を選ぶ**（経由点を順に結ぶだけだと、
枝に1点置いたグループが島を回る小さな輪になった。`_compute_routes`）。**自動経路は経由点のグループがあっても作り続け、A〜D と同じく
走行中に選べる**（「自動」ボタン、`request_route("auto")`）。

## 重い計算は別プロセスのワーカーで

道路グラフ（Pi で約0.2s）と経路ごとのレーシングライン（仕上げなしで1本 0.1〜0.5s、仕上げ込みで数秒）は
`plan()`（10Hz）の中で回すと指令が途切れる（`cmd_deadman_ms` 150ms で DISARM）。
ワーカー（`slam2d_raceline.submit_job`。仕上げ用と急ぎ用の2本。プロセスを作れない環境ではスレッド）に投げ、`plan()` は毎周期出来上がりを覗くだけにする。
ワーカーは地図の**写し**（3値から作り直した `OccGrid`）だけを触る。

## 停止と駐車

ミッションが終わると、今の位置から停止点までの**開いた経路**をグラフで引き
（`route.plan_to`）、終点で0 m/s になる速度で走る。終点の手前 `creep_dist` は
`creep_speed` で這い、残り距離が「今の速度で止まれる距離」を切ったら制動する。
`mode="park"` の停止点では、道の上の最寄り点で止まってから `ParkToPoint`
（Reeds-Shepp＋Hybrid A*、LiDAR の局所地図）へ引き継ぐ。**静止してから渡す**のは、
`park_to_point` が低速・局所地図前提の設計だから。
"""

from __future__ import annotations

import copy
import hashlib
import math
import pickle
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from ..msgs.types import AutoMap, AutoState, Scan, VehicleState
from ..nav import avoid as av_mod
from ..nav import centerline as cl_mod
from ..nav import raceline as rl_mod
from ..nav.purepursuit import nearest_index
from ..nav.roadgraph import RoadGraph, build_graph
from ..nav.route import (RouteError, RoutePath, Waypoint, build_raceline, enumerate_loops,
                         lap_time, loop_covers, plan_loop, plan_to, snap, tightest_radius,
                         waypoints_from_traj)
from ..nav.route_switch import Mission, RouteSwitcher
from . import mapstore
from ._slam2d_nav import occgrid_from_trinary
from .base import ParamSpec
from .park_to_point import ParkToPoint
from .route_config import AUTO_KEY, ROUTE_KEYS, RouteConfig, Stop, paint_avoid
from .slam2d_raceline import (DETOUR, DONE, GROUP_LINE, LINE_KEYS, LOCATED, PATH_STEP,
                              UNKNOWN_SHORT_NOTE,
                              Slam2dRaceLine,
                              forward_traj, limits, line_kwargs, speed_kwargs, submit_job)
from .slam2d_raceline import _JOIN_LENGTHS, _JOIN_MAX_HEADING, _JOIN_MIN_CLEAR

__all__ = ["Slam2dRoute"]

#: GUI の組（`ParamSpec.group`）
GROUP_ROUTE = "本番走行: 経路の切替・停止"
#: 停止点に着いて止まっている / 駐車（`ParkToPoint`）に引き継いだ
STOPPED, PARK = "STOPPED", "PARK"
#: 停止経路のキー（`RouteSwitcher.active_key`）
_STOP_KEY = "stop"
#: 停止経路の今の位置・停止点を道路グラフへ吸着させる半径 [m]（`route.plan_to` の既定と同じ）。
#: 駐車の停止点は道から離れている（駐車枠の中）ので、吸着の半径を広く取る
_STOP_SNAP_M = 0.6
_PARK_SNAP_M = 2.5
#: 停止点への経路を作れなかったとき、次に試すまでの時間 [s]
_STOP_RETRY_S = 1.0
#: 停止経路を計算している間に車が進むと見込む時間 [s]（`_compute_stop` の「近すぎる」の判定）
_STOP_LEAD_S = 0.4
#: 停止経路は今の線をこの時間 [s] ぶん（今の速度で）先へ進んだ点から引き、そこまでは今の線をそのまま付ける
#: （`_stop_start`）。長さの上限 [m]。実機の記録では計算に 1〜5 秒かかった（ワーカーの起動・混み具合）
_STOP_PREFIX_S = 2.0
_STOP_PREFIX_MAX_M = 8.0
#: 引き始める点は、上の点からさらに最大これだけ [m] 先まで、今の線が道の中心線から `_STOP_CALM_OFF_M` 以内・
#: 向きの差 `_STOP_CALM_YAW` 以内の所へ送る（`_stop_start`）。無ければ中心線に最も近い所
_STOP_CALM_MAX_M = 8.0
_STOP_CALM_OFF_M = 0.12
_STOP_CALM_YAW = math.radians(10.0)
#: 停止経路の始点から道の中心線へ合流する点を、吸着点よりこれだけ [m] 先に取る（`route.plan_to` の `lead_in`）
_STOP_LEAD_IN_M = 1.0
#: 先へ送った点から引いた経路（頭を含む）が、今の位置から引いた経路よりこれだけ [m] 以上長ければ分岐を過ぎたとみなし、
#: 今の位置から引く（`_compute_stop`）。別に引いた経路どうしの長さの差（吸着・斜めのつなぎで 1m 前後）を飲む幅
_STOP_PASS_SLACK_M = 3.0
#: 今の位置から引いた停止経路が、計算の間に進む区間で今の線の速度よりこれだけ [m/s] 以上遅い所を持てば（すぐ先で
#: 曲がる）使わない（`_slower_than`）
_STOP_NEAR_V_TOL = 0.2
#: 停止点へ向かう間の目標車速の下限 [m/s]（`creep_speed` がこれより遅ければそちら）。停止経路の速度は
#: 終点へ向けて下がるので、下限が無いと停止点の手前で目標が 0 近くになり止まり切らずに這えない。
#: **合流（`_join_cap`）・自己位置が怪しいとき（`coast_speed`）の上限より前に掛ける**（後で掛けると上限を
#: 押し上げ、減速すべき場面でもこの速さで進む。レビュー M2）
_STOP_APPROACH_MIN_M_S = 0.15
#: 止まったとみなす車速 [m/s]（停止点での停止・駐車へ移る判定）
_STOPPED_M_S = 0.03
#: 駐車（`ParkToPoint`）が失敗したとき、今の自己位置から目標を出し直す回数。超えたら止まったまま
_PARK_RETRIES = 3


@dataclass
class _BuildOut:
    graph: RoadGraph
    routes: dict[str, rl_mod.RaceLine] = field(default_factory=dict)
    centerlines: dict[str, cl_mod.Centerline] = field(default_factory=dict)
    paths: dict[str, RoutePath] = field(default_factory=dict)
    errors: dict[str, str] = field(default_factory=dict)
    #: 経路はできたが気をつけること（曲がり切れない恐れのある急な所など）
    warnings: dict[str, str] = field(default_factory=dict)
    #: 自動経路をどう選んだか（候補の数とラップタイム、GUI の表示用）
    auto_note: str = ""


#: 経路の作り直しが要る設定（走行中に変わったら作り直す、`plan()`）。`graph_margin` は
#: 道路グラフから作り直す（`Slam2dRoute._submit`）
_LINE_KEYS = LINE_KEYS + ("turn_max_deg", "graph_margin")

#: 経路の切替で「新しい経路の上に居る」とみなす横ずれ [m]（`RouteSwitcher.step` の `tol`）。
#: 「どれだけ待つか」ではなく「別々に最適化した経路どうしの重なりの誤差（数cm）を飲む幅」で、
#: 乗り換えは押した後の最初の乗れる周期に起きる。上げると別の枝の上から乗り換えて経路へ斜めに
#: 突っ込む（安全弁）、下げると重なり区間でも乗れなくなる
SWITCH_TOL = 0.15


def _code_digest() -> str:
    """経路を作るコードの指紋。コードが変わったら、保存した経路の写し（`save_line_cache`）を使わない。"""
    h = hashlib.sha256()
    here = Path(__file__).resolve().parent
    for f in (here / "slam2d_route.py", here / "slam2d_raceline.py", here.parent / "nav" / "raceline.py",
              here.parent / "nav" / "route.py", here.parent / "nav" / "roadgraph.py",
              here.parent / "nav" / "centerline.py", here.parent / "nav" / "_native.c"):
        try:
            h.update(f.read_bytes())
        except OSError:
            h.update(f.name.encode())
    return h.hexdigest()


_CODE_DIGEST = _code_digest()


def _line_kwargs(p: dict[str, float], vehicle, refine: bool = True, grip: dict | None = None,
                 parallel: bool = False, k_us: float = 0.0) -> dict:
    return dict(line_kwargs(p, vehicle, refine, grip, parallel, k_us), step=PATH_STEP)


def _compute_routes(trinary: np.ndarray, resolution: float, origin: tuple[float, float],
                    seed, traj, groups: dict[str, list[Waypoint]], p: dict[str, float],
                    vehicle, graph: RoadGraph | None, *, auto_start: Waypoint | None = None,
                    avoid: list[tuple[float, float]] | None = None,
                    refine: bool = True, grip: dict | None = None,
                    parallel: bool = False, k_us: float = 0.0,
                    auto_fallback: list[Waypoint] | None = None) -> _BuildOut:
    """ワーカースレッドで走る。**引数の写しだけを触る**（planner の状態を読まない）。

    `auto_start` があれば、グループとは別に自動経路（キー `auto`）を全周回の中の最速から選ぶ。
    `auto_fallback`: 全周回の比較で自動経路を作れなかったときだけ使う経由点（保存した
    レーシングラインに沿う点。地図作成の軌跡が無い古い地図、`Slam2dRoute._set_auto_source`）
    `parallel`: 仕上げの出発点を2プロセスで回す（止まっている間だけ、`Slam2dRaceLine._may_parallel`）
    `k_us`: アンダーステア勾配の学習値（曲率の上限 `kappa_limit` に入れる）
    """
    grid = occgrid_from_trinary(trinary, resolution=resolution, origin=origin, seq=0)
    if graph is None:
        graph = build_graph(trinary, resolution=resolution, origin=origin,
                            keep=vehicle.half_width + p["graph_margin"], seed=seed, traj=traj)
    out = _BuildOut(graph=graph)
    # `grip`: 走行中に学習した限界（`nav/grip.py`）
    kw = _line_kwargs(p, vehicle, refine, grip, parallel, k_us)
    picker = None
    if auto_start is not None:
        picker = _LoopPicker(grid, graph, kw, vehicle)
        _fastest_loop(out, picker, auto_start, avoid, p)
        if AUTO_KEY in out.errors and auto_fallback:
            groups = {**groups, AUTO_KEY: list(auto_fallback)}
            out.auto_note = f"自動経路: 周回の比較に失敗（{out.errors.pop(AUTO_KEY)}）。保存した線に沿って引いた"
    for key, wps in groups.items():
        note = ""
        try:
            if picker is not None and picker.start is not None and key != AUTO_KEY:
                # ★ グループは「スタートから出て戻る周回のうち、経由点の枝を全部通るもの」の最速。
                #   経由点を順に結ぶだけ（`plan_loop`）だと、分岐の枝に1点置いただけのグループが
                #   **2本の枝でできた島を回る小さな輪**になり、スタートへ戻らずに回り続けた
                #   （`surge_20261128_065625`: 1周 5.8m、本周回は 25m。曲がれる角度 150°で島の端の
                #   折り返しが通った）
                cands = [r for r in picker.ranked if loop_covers(graph, r[3], wps)]
                got = picker.pick(cands) if cands else None
                if isinstance(got, _Pick):
                    _put(out, key, got.rl, got.cl, got.rp, vehicle)
                    if got.tight:
                        out.warnings[key] = "。".join(
                            filter(None, [out.warnings.get(key, ""),
                                          "経由点を通る周回のすべてに車の最小旋回半径より急な所がある"]))
                    continue
                # 1周で同じ道を2回通る必要がある・周回を数え切れなかった等。スタートを先頭に
                # 足して順に結ぶ（スタートへ戻らない輪にはしない）
                why = got if isinstance(got, str) else "スタートから1周で経由点を全部通る周回が無い"
                note = f"{why}ので、スタートと経由点を順に結んだ"
                wps = [picker.start] + list(wps)
            rp = plan_loop(graph, wps, turn_max_deg=p["turn_max_deg"], avoid=avoid)
            rl, cl = build_raceline(grid, graph, rp, **kw)
        except (RouteError, ValueError, np.linalg.LinAlgError) as e:
            out.errors[key] = str(e)
            continue
        except Exception as e:              # noqa: BLE001
            # 1つのグループの想定外の失敗で、他のグループまで作れなくしない
            out.errors[key] = f"内部エラー: {e!r}"
            continue
        _put(out, key, rl, cl, rp, vehicle)
        if note:
            out.warnings[key] = "。".join(filter(None, [note, out.warnings.get(key, "")]))
    return out


def _put(out: _BuildOut, key: str, rl, cl, rp, vehicle) -> None:
    out.routes[key], out.centerlines[key], out.paths[key] = rl, cl, rp
    r, i = tightest_radius(rl, PATH_STEP)
    r_min = 1.0 / vehicle.kappa_max
    notes = []
    if r < 1.1 * r_min:
        x, y = rl.xy[i]
        notes.append(f"({x:.1f}, {y:.1f}) の半径{r * 100:.0f}cmは車の最小旋回半径"
                     f"{r_min * 100:.0f}cmに近い（最低速度で通る。外れるなら経由点を見直す）")
    if rl.unknown_short:
        notes.append(UNKNOWN_SHORT_NOTE.rstrip("。"))
    if notes:
        out.warnings[key] = "。".join(notes)


#: 自動経路のスタートを道路グラフへ吸着させる半径 [m]。道路グラフは細線化の中心線なので、
#: 通路の角にあるスタートは線から0.6mを超えて離れることがある（magp_a2 で 0.90m）。
#: まず通常の半径で試し、道が無い時だけ広い半径で再試行する（広いほうが別の道へ誤吸着しやすい）
_START_SNAP_M = 0.6
_START_SNAP_WIDE_M = 1.5

#: 速い順に本来の設定で引き直して曲がれるか確かめる本数（自動経路・グループそれぞれ）
_FULL_CHECKS = 4
#: 比べる周回ルートの上限（Pi で1本 数百ms。これ以上はワーカーでも待たせすぎる）
_MAX_AUTO_LOOPS = 32


@dataclass
class _Pick:
    rl: rl_mod.RaceLine
    cl: cl_mod.Centerline
    rp: RoutePath
    t_best: float
    tight: bool                             #: 確かめた周回すべてに最小旋回半径より急な所がある
    others: list[float]                     #: 次点以下のラップ（`tight` が同じもの）
    n_bad: int                              #: 曲がり切れないので除いた周回の数


class _LoopPicker:
    """スタートから出て戻る周回ルートを挙げて並べ、候補の中から最速を選ぶ（自動経路とグループで共有）。

    安い設定の線（順位付け）・本来の設定の線（曲がれるかの確認）・仕上げた線は周回ごとに1回だけ
    引く。自動経路とグループが同じ周回を選べば同じ計算を使い回す（線は写しを渡す）。
    """

    def __init__(self, grid, graph: RoadGraph, kw: dict, vehicle) -> None:
        self.grid, self.graph, self.kw, self.vehicle = grid, graph, kw, vehicle
        #: 吸着したスタート（向き付き）。周回を挙げられなければ None
        self.start: Waypoint | None = None
        #: `(安い線のラップ, 安い線, 中心線, 周回)` を速い順
        self.ranked: list[tuple] = []
        self.n_loops = 0
        self.last_err = ""
        self._full: dict[int, tuple | None] = {}
        self._final: dict[int, tuple] = {}

    def enumerate(self, start: Waypoint, avoid, p: dict[str, float]) -> str:
        """周回を挙げて安い設定で並べる。失敗の理由（成功なら空文字）。"""
        loops = None
        for radius in (_START_SNAP_M, _START_SNAP_WIDE_M):
            try:
                loops = enumerate_loops(self.graph, start, turn_max_deg=p["turn_max_deg"],
                                        avoid=avoid, max_loops=_MAX_AUTO_LOOPS, snap_radius=radius)
                sp = snap(self.graph, start.x, start.y, radius)
                break
            except RouteError as e:
                # 道が近くに無い時だけ広げる（他の失敗は広げても直らない）
                if radius == _START_SNAP_WIDE_M or "以内に道が無い" not in str(e):
                    return str(e)
        if not loops:
            return "スタートから戻ってくる周回ルートが無い（避ける点・曲がり角の上限を見直す）"
        self.start = Waypoint(sp.xy[0], sp.xy[1], start.yaw)
        self.n_loops = len(loops)
        # 候補どうしは安い設定（最小曲率・車体外形の検査なし）で並べ、速い順に本来の設定で
        # 引き直して確かめる。**全候補を本来の設定で引くと Pi で数十秒かかる**（候補は最大
        # 32本、最小時間への寄せと外形の検査で1本あたり10倍前後重い）ので `_FULL_CHECKS` 本まで
        quick = {**self.kw, "time_iters": 0, "footprint": None}
        for rp in loops:
            try:
                rl, cl = build_raceline(self.grid, self.graph, rp, **quick)
            except Exception as e:          # noqa: BLE001  1本の失敗で全部を止めない
                self.last_err = repr(e)
                continue
            self.ranked.append((lap_time(rl), rl, cl, rp))
        if not self.ranked:
            return f"周回ルートはあるがレーシングラインを引けなかった（{self.last_err}）"
        self.ranked.sort(key=lambda t: t[0])
        return ""

    def _checked(self, rp: RoutePath) -> tuple | None:
        k = id(rp)
        if k not in self._full:
            try:
                rl, cl = build_raceline(self.grid, self.graph, rp,
                                        **{**self.kw, "refine_evals": 0})
            except Exception as e:          # noqa: BLE001
                # 安い線は車体外形を検査していないので走らせない。この候補は除く
                self.last_err = repr(e)
                self._full[k] = None
            else:
                r_tight, _ = tightest_radius(rl, PATH_STEP)
                self._full[k] = (r_tight < 1.0 / self.vehicle.kappa_max, lap_time(rl), rl, cl)
        return self._full[k]

    def pick(self, cands: list[tuple]) -> _Pick | str:
        """`cands`（`ranked` の部分列、速い順）から最速を選ぶ。選べなければ理由。

        ★ 車の最小旋回半径より急な所がある周回は、曲がれる周回がある限り選ばない。
        見積もりのラップは最低速度で通る前提なので速く見えるが、実際には曲がり切れずに
        経路から外れて止まる（地図作成の誤差で近道の S 字が歪んだ toyota2 の地図で、
        半径34cm＜40cm の近道を「最速」に選んで外れた。sim.bench）。
        **判定は本来の設定で引いた線で行う**——安い設定（最小曲率のみ）の線は角が急で、
        曲がれる周回（本来の線で半径61cm）まで 34cm と出て全部が「曲がれない」になった
        ★ ここでは見積もりラップの仕上げ（`refine_time`）はしない。候補を確かめるたびに仕上げると
          1本 1〜4 秒（Mac）× `_FULL_CHECKS` 本かかる（自動経路に約10秒）。仕上げは選んだ
          1本にだけ掛ける。順位は仕上げの前の線で決まるが、仕上げで縮むのはどの周回も数%〜1割で、
          周回どうしの差（通る道が違う）より小さい
        """
        full = []
        for *_, rp in cands[:_FULL_CHECKS]:
            c = self._checked(rp)
            if c is not None:
                full.append((*c, rp))
        if not full:
            return ("速い周回ルートのどれにも本来の設定でレーシングラインを"
                    f"引けなかった（{self.last_err}）")
        full.sort(key=lambda t: (t[0], t[1]))
        tight, t_best, rl, cl, rp = full[0]
        k = id(rp)
        if k in self._final:
            rl, cl, t_best = (copy.deepcopy(x) for x in self._final[k])
        else:
            if self.kw.get("refine_evals", 0) > 0:
                try:
                    rl, cl = build_raceline(self.grid, self.graph, rp, **self.kw)
                    t_best = lap_time(rl)
                except Exception:           # noqa: BLE001  仕上げる前の線で走る
                    pass
            self._final[k] = (rl, cl, t_best)
            rl, cl = copy.deepcopy(rl), copy.deepcopy(cl)
        others = sorted(t for bad, t, *_ in full[1:] if bad == tight)
        return _Pick(rl=rl, cl=cl, rp=rp, t_best=t_best, tight=tight, others=others,
                     n_bad=sum(1 for bad, *_ in full if bad))


def _fastest_loop(out: _BuildOut, picker: _LoopPicker, start: Waypoint, avoid,
                  p: dict[str, float]) -> None:
    """スタートから出て戻る周回ルートを全部挙げ、見積もりのラップタイムが最短のものを
    自動経路にする（モジュール docstring）。"""
    err = picker.enumerate(start, avoid, p)
    got = picker.pick(picker.ranked) if not err else err
    if isinstance(got, str):
        out.errors[AUTO_KEY] = got
        return
    _put(out, AUTO_KEY, got.rl, got.cl, got.rp, picker.vehicle)
    out.auto_note = (f"自動経路: 周回ルート{len(picker.ranked)}通りを比べて最速（見積もり{got.t_best:.1f}s"
                     + (f"、次点{got.others[0]:.1f}s" if got.others else "")
                     + ("。★確かめた周回すべてに車の最小旋回半径より急な所がある" if got.tight
                        else f"。曲がり切れない周回{got.n_bad}通りは除いた" if got.n_bad else "")
                     + "）")


def _compute_stop(trinary: np.ndarray, resolution: float, origin: tuple[float, float],
                  graph: RoadGraph, pose: tuple[float, float, float], stop: Stop,
                  v_now: float, p: dict[str, float], vehicle,
                  avoid: list[tuple[float, float]] | None = None,
                  start_edges: frozenset[int] | None = None,
                  prefix: rl_mod.RaceLine | None = None,
                  near: tuple[tuple[float, float, float], float] | None = None) -> tuple[rl_mod.RaceLine, str]:
    """停止点への開いた経路と、気をつけること（無ければ空文字）。ワーカースレッドで走る。

    `prefix` は `pose`（引き始める点）の手前の今の線（`_stop_start`）。あれば経路の頭に付ける。`v_now` は
    引き始める点での速度。`near` は今の位置と速度。先へ送った点から引くと停止点への分岐を過ぎてしまう
    （道路グラフの上の長さが、今の位置から引くより `_STOP_PASS_SLACK_M` 以上長い）ときは、今の位置から引く。
    """
    grid = occgrid_from_trinary(trinary, resolution=resolution, origin=origin, seq=0)
    park = stop.mode == "park"
    goal = Waypoint(stop.x, stop.y, None if park else stop.yaw)

    def need_for(v: float) -> float:
        # 停止点が近すぎる（今の速度から止まり切れない）なら1周回ってから止まる。
        # ★固定 1.2m だと、周回を数えた直後（2m/s）に 1.2m 先の停止点へ向かって減速し切れず、
        # 止まる位置が 18cm ずれた（toyota2 の sim.bench）。計算している間（数百ms）に進むぶん（`_STOP_LEAD_S`）も足す
        return (v * v / (2.0 * max(limits(p, vehicle).a_brake, 0.1)) + p["creep_dist"] + 0.5
                + _STOP_LEAD_S * v)

    def route(start, v, goal_edges=None):
        return plan_to(graph, start, goal, turn_max_deg=p["turn_max_deg"],
                       snap_radius=_PARK_SNAP_M if park else _STOP_SNAP_M,
                       min_len=need_for(v), end_at_goal=not park,
                       extend=p["park_lead"] if park else 0.0, avoid=avoid,
                       start_edges=start_edges, goal_edges=goal_edges, lead_in=_STOP_LEAD_IN_M)

    far = (pose, v_now, prefix)
    use_near = False
    if prefix is not None and near is not None:
        # ★ 先へ送った点が停止点への分岐の先だと 1 周回ってから止まる（sim.bench real_20261211 で 8 本中 3 本、
        #   駐車が約 15 秒遅れた）。そのときは今の位置から引く（乗り換えは `_join_back` の合流に任せる）。
        #   ただし今の速度から曲がり切れない（分岐がすぐ先）なら先へ送った方のまま（下の `line()` の後で見る）
        try:
            far_len = route(pose, max(0.0, v_now)).length + prefix.length
            near_len = route(near[0], max(0.0, near[1])).length
            use_near = far_len > near_len + _STOP_PASS_SLACK_M
        except RouteError:
            pass
    if use_near:
        pose, v_now, prefix = near[0], near[1], None
    v = max(0.0, v_now)
    kw = _line_kwargs(p, vehicle)
    kw["v_min"] = p["creep_speed"]
    r_min = 1.0 / vehicle.kappa_max

    def line(goal_edges=None):
        rp = route(pose, v, goal_edges)
        rl, _ = build_raceline(grid, graph, rp, v_start=v_now, v_end=p["creep_speed"], **kw)
        return rl, tightest_radius(rl, PATH_STEP)[0]

    rl, r = line()
    if use_near and _slower_than(rl, far[2], _STOP_NEAR_V_TOL):
        # ★ 計算している間、車は今の線の上を今の線の速度で進む（頭の長さぶん）。その区間で停止経路が今の線より遅い
        #   速度を求める（すぐ先の分岐へ曲がる）と、乗り換えたときには曲がり切れない（sim.bench real_20261211:
        #   始点の 1m 先で右の枝へ曲がる停止経路へ 2m/s で乗り換え、壁に当たった）。先へ送った点から引く
        pose, v_now, prefix = far
        v = max(0.0, v_now)
        rl, r = line()
    warn = ""
    if park and r < r_min and start_edges:
        # ★ 駐車の枠のそばの道（行き止まりの枝など）へ曲がり切れない。そのまま走ると角を曲がり切れずに
        #   壁に当たった（`surge_20261124_075042`: 周回から北の枝へ半径 21cm の直角、車の最小旋回半径 45cm）。
        #   今走っている周回の上で枠に最も近い点の先で止まり、そこから先は後退・切り返しのできる
        #   `ParkToPoint` に任せる
        try:
            rl2, r2 = line(goal_edges=start_edges)
        except RouteError:
            rl2 = None
        if rl2 is not None and r2 > r:
            rl, r = rl2, r2
            warn = ("駐車の枠のそばの道へは曲がり切れないので、今の周回の上で止まって"
                    "駐車（切り返し）に任せる")
    # 停止点が道の中心から横に離れていると、最後が真横への折れになる（吸着点→停止点は
    # 中心線に垂直）。曲がり切れない半径なら知らせる（止まる位置がそのぶんずれる）
    if r < r_min:
        warn += "。" if warn else ""
        warn += (f"停止点への経路に半径{r * 100:.0f}cmの所がある（車の最小旋回半径"
                 f"{r_min * 100:.0f}cm）。停止点を道の中心へ寄せると止まる位置が合う")
    if rl.unknown_short:
        warn += ("。" if warn else "") + UNKNOWN_SHORT_NOTE.rstrip("。")
    rl = _smooth_start(rl, pose[2], grid, vehicle, p, kw, v)
    if prefix is not None and len(prefix) >= 1:
        rl = _prepend(prefix, rl)
    return rl, warn


def _smooth_start(rl: rl_mod.RaceLine, yaw0: float, grid, vehicle, p: dict[str, float], kw: dict,
                  v_start: float) -> rl_mod.RaceLine:
    """開いた経路 `rl` の始点の向きを `yaw0`（引き始める点での今の線の向き）に合わせる。

    `route.plan_to` は引き始める点から道の中心線へ吸着した点へつなぎ、`optimize` は始点の**位置**だけを固定する。
    今の線は中心線から 30cm ほど離れていることがあり、停止経路は始点の直後で横へ折れた（sim.bench real_20261211:
    折れ目で横偏差が 0.5m まで振れて壁に当たった）。今の位置から引いていた頃は折れ目を車が過ぎてから乗っていたが、
    今の線を頭に付けると（`_stop_start`）折れ目が乗り換えの所に来る。走り出しの合流（`Slam2dRaceLine._join_back`）
    と同じ `avoid.join_in` で、始点で向きが合い `L` 先で停止経路へつながる形に置き換える。`L` は曲率の上限・壁との
    余裕を満たす中で最も短いもの。作れなければそのまま返す。
    """
    n = len(rl)
    if n < 4:
        return rl
    tang = math.atan2(float(rl.xy[1, 1] - rl.xy[0, 1]), float(rl.xy[1, 0] - rl.xy[0, 0]))
    eps = (yaw0 - tang + math.pi) % (2.0 * math.pi) - math.pi
    if abs(eps) < math.radians(3.0) or abs(eps) > _JOIN_MAX_HEADING:
        return rl
    fp = vehicle.footprint or ((vehicle.front_overhang, vehicle.half_width),
                               (vehicle.front_overhang, -vehicle.half_width),
                               (-vehicle.rear_overhang, -vehicle.half_width),
                               (-vehicle.rear_overhang, vehicle.half_width))
    body = rl_mod._BodyCheck(grid, tuple(fp), closed=False)
    kap = float(kw["kappa_max"])
    for length in _JOIN_LENGTHS:
        if length > 0.5 * rl.length:
            break
        plan = av_mod.join_in(rl, 0, 0.0, math.tan(eps), length, body)
        if plan.clearance < _JOIN_MIN_CLEAR:
            continue
        if float(np.abs(plan.path.kappa[plan.window]).max()) > kap:
            continue
        spd = speed_kwargs(p, vehicle)
        spd["v_min"] = p["creep_speed"]
        return rl_mod.retime(plan.path, v_cap=rl.v, v_start=v_start, v_end=float(rl.v[-1]), **spd)
    return rl


def _calm_start(path: rl_mod.RaceLine, order: np.ndarray, s_fwd: np.ndarray, m: int, cl: cl_mod.Centerline,
                s_max: float) -> int:
    """`order[m]` から `s_max` [m] までのうち、今の線 `path` が道の中心線 `cl` から `_STOP_CALM_OFF_M` 以内・向きの差
    `_STOP_CALM_YAW` 以内の最初の位置（`order` の添字）。無ければ中心線に最も近い位置。"""
    hi = max(m + 1, int(np.searchsorted(s_fwd, s_max)))
    cand = np.arange(m, min(hi, len(order) - 1))
    if len(cand) == 0:
        return m
    i0, i1 = order[cand], order[cand + 1]
    pts = path.xy[i0]
    d2 = ((pts[:, None, :] - cl.xy[None, :, :]) ** 2).sum(axis=2)
    near = d2.argmin(axis=1)
    off = np.sqrt(d2[np.arange(len(cand)), near])
    t_path = np.arctan2(path.xy[i1, 1] - pts[:, 1], path.xy[i1, 0] - pts[:, 0])
    t_cl = np.arctan2(-cl.normal[near, 0], cl.normal[near, 1])     # 法線は左向き → 接線は (n_y, -n_x)
    dyaw = np.abs((t_path - t_cl + np.pi) % (2.0 * np.pi) - np.pi)
    ok = np.flatnonzero((off <= _STOP_CALM_OFF_M) & (dyaw <= _STOP_CALM_YAW))
    return int(cand[ok[0]] if len(ok) else cand[int(np.argmin(off + 0.5 * dyaw))])


def _slower_than(rl: rl_mod.RaceLine, ref: rl_mod.RaceLine, tol: float) -> bool:
    """開いた経路 `rl` の頭の `ref.length` [m] の間に、同じ弧長の `ref`（今の線）の速度より `tol` 以上遅い所があるか。"""
    if len(rl) < 2 or len(ref) < 2:
        return False
    s_rl = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(rl.xy, axis=0).T))])
    s_ref = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(ref.xy, axis=0).T))])
    win = s_rl <= s_ref[-1]
    return bool(np.any(rl.v[win] < np.interp(s_rl[win], s_ref, ref.v) - tol))


def _prepend(head: rl_mod.RaceLine, rl: rl_mod.RaceLine) -> rl_mod.RaceLine:
    """開いた経路 `rl` の頭に、開いた経路 `head`（終わりが `rl` の始点の手前）を付ける。"""
    xy = np.vstack([head.xy, rl.xy])
    seg = np.hypot(*np.diff(xy, axis=0).T)
    # （`RaceLine.__len__` が点の数を返すので `_replace` は使えない）
    return rl_mod.RaceLine(xy=xy, v=np.concatenate([head.v, rl.v]), kappa=np.concatenate([head.kappa, rl.kappa]),
                           length=float(seg.sum()), closed=False, short=rl.short, unknown_short=rl.unknown_short)


class Slam2dRoute(Slam2dRaceLine):
    id = "slam2d_route"
    name = "経路選択走行(slam2d)"
    description = ("slam2dの地図全体から道路グラフを作り、経由点のグループで分岐を選んで周回する。"
                   "走行中の切替・n周後の停止/駐車に対応")
    #: GUI が地図パネル・地図ライブラリ・経由点エディタを出す planner（`registry.catalog`）
    map_ui = True
    routes_ui = True
    listed = True                       # 土台の `Slam2dRaceLine` は GUI に出さない。こちらは出す
    #: 経路は道路グラフから自前で作り直す（`_submit`）
    _reline_on_load = False

    params = Slam2dRaceLine.params + (
        ParamSpec(group=GROUP_LINE, key="graph_margin", label="道路グラフの余裕", min=0.0, max=0.2,
                  default=0.02, step=0.01, unit="m",
                  note="車体半幅にこれを足した幅が取れない道はグラフから消える（通れない扱い）"),
        ParamSpec(group=GROUP_LINE, key="turn_max_deg", label="分岐で曲がれる角度", min=45.0, max=150.0,
                  default=100.0, step=5.0, unit="°",
                  note="★節点でこれより急に向きを変える経路は選ばない（Y字の枝から枝への"
                       "折り返しを禁じる）。節点から1m先までの向きで測る"),
        ParamSpec(group=GROUP_ROUTE, key="creep_speed", label="停止前の這う速度", min=0.1, max=0.6,
                  default=0.25, step=0.05, unit="m/s", note="停止点の手前ではこれで近づく"),
        ParamSpec(group=GROUP_ROUTE, key="creep_dist", label="這い始める距離", min=0.2, max=2.0,
                  default=0.6, step=0.05, unit="m", note="停止点のこれだけ手前から這う"),
        ParamSpec(group=GROUP_ROUTE, key="park_lead", label="駐車の手前で止まる位置", min=0.0, max=2.0,
                  default=1.0, step=0.1, unit="m",
                  note="駐車の停止点では、道の上で枠に最も近い点からこれだけ先で止まって"
                       "park_to_pointへ渡す（バック駐車は枠を通り過ぎてから後退で入れる）。"
                       "0だと枠の真横で止まり、横へずらす切り返しを繰り返した（sim.benchで実測）"),
        ParamSpec(group=GROUP_ROUTE, key="stop_tol", label="停止の余裕", min=0.0, max=0.3,
                  default=0.02, step=0.01, unit="m",
                  note="残り距離が「止まれる距離＋これ」を切ったら制動する"),
    )

    # ── 状態 ──

    def reset(self) -> None:
        super().reset()
        self._cfg = RouteConfig()
        self._graph: RoadGraph | None = None
        self._routes: dict[str, rl_mod.RaceLine] = {}
        self._route_paths: dict[str, RoutePath] = {}
        self._route_cls: dict[str, cl_mod.Centerline] = {}
        self._route_err: dict[str, str] = {}
        self._route_warn: dict[str, str] = {}
        self._abort_job()
        self._job_again = False
        self._refine_next = False
        #: やり直しの計算で道路グラフから作り直すか（`_submit`）
        self._regraph = False
        #: 避ける範囲・点の版（保存で変わったら進める）と、今の経路・計算中の経路がどの版で作ったか。
        #: **違う間は走り出さない**（`_race`）
        self._avoid_ver = 0
        self._built_avoid_ver = 0
        self._job_avoid_ver = 0
        #: 最後に作った経路 `(条件の指紋, 結果, 仕上げ済みか, 引いたときの学習値)`。**作り直し（`reset`）でも残す**——
        #: 自動運転を解くたびに地図を読み直す（`on_disengage`）ので、残さないと毎回経路を一から作り、
        #: Pi で走り出せるまで十数秒〜数十秒かかった
        self._mem_lines = getattr(self, "_mem_lines", None)
        self._drop_job("_stop_job")
        self._stop_error = ""
        #: 停止点への経路を作れなかった。**この時刻（`_race_t`）までは作り直しに行かない**
        #: （毎周期、重い計算を投げ続けない。`_maybe_finish`）
        self._stop_retry_t = 0.0
        #: RACE の走り出しの初期化を済ませたか（`_race`）
        self._race_started = False
        self._switch = RouteSwitcher()
        self._switch_note = ""
        self._map_name = ""
        self._route_ver = getattr(self, "_route_ver", 0) + 1   # 版は戻さない（配信の判定に使う）
        #: `snapshot()` で最後に詰めた `AutoMap` と、そのときの `_route_ver`
        self._snap_map: AutoMap | None = None
        self._snap_ver = -1
        #: 走行を開始してからの経過 [s]（ミッションの時間・停止経路の作り直しの間隔）。`_race_clock` が進める
        self._race_t = 0.0
        #: 走行を開始した周期の車両状態の時刻 [ns]（0 = 時刻が無い。そのときは `_dt` を積む）
        self._race_t0_ns = 0
        #: 学習した横の限界で速度を付け直した経路（`_grip_timed`）と、その元
        self._grip_src: rl_mod.RaceLine | None = None
        self._grip_src_key: tuple | None = None
        self._grip_out: rl_mod.RaceLine | None = None
        self._stopping = ""                  #: 向かっている停止点の名前
        self._stop: Stop | None = None
        #: 止まった（`STOPPED`）理由。停止点で止まったのか、途中で進めなくなったのかを出し続ける
        self._stopped_note = ""
        self._park: ParkToPoint | None = None
        #: 駐車を出し直した回数（`_park_step`）
        self._park_tries = 0
        #: 自動運転に入った（GUI の「走行を開始」）ときの車両状態の時刻 [ns]。ミッションの時計の起点。
        #: 0 = まだ・`set_engaged` を呼ばない呼び出し元（ベンチ・テスト）。そのときは RACE に入った周期から数える
        self._engage_ns = getattr(self, "_engage_ns", 0)
        self._engage_edge = getattr(self, "_engage_edge", False)
        self._note = ""                      #: 設定エラー等（GUI の reason に添える）
        self._p: dict[str, float] | None = None
        #: 今の経路を作った設定（`_LINE_KEYS`）。`None` = まだ作っていない
        self._built_key: tuple | None = None
        self._want_group = ""
        #: 自動経路の元（**経路の設定には書かない**、`_set_auto_source`）。スタートから全周回を
        #: 比べる。`_auto_wps` は比較が失敗したときの予備（軌跡が無い古い地図だけ）
        self._auto_start: Waypoint | None = None
        self._auto_wps: list[Waypoint] = []
        self._auto_note = ""
        #: 今の計算が仕上げ込みなら、その条件の指紋（できたら地図の横へ写しを書く、`_poll`）
        self._job_cache_key = ""
        #: 今の計算に渡した学習値（`None` = 同定値で引く）。写しと一緒に残す

    def plan(self, scan: Scan, vs: VehicleState | None,
             p: dict[str, float], dt: float) -> AutoState:
        self._p = p
        # ★ 速度・経路の設定が変わったら作り直す。できた版へは `_install` が乗れる場所で移る
        if (self._graph is not None and self._built_key is not None
                and self._line_key(p) != self._built_key):
            # `graph_margin` が変わったら道路グラフから作り直す（通れる道そのものが変わる）
            same_graph = float(p["graph_margin"]) == self._built_key[-1]
            self._submit(graph=self._graph if same_graph else None)
        # 出来上がった経路は**どの段でも**取り込む（DONE で経由点を編集して保存した
        # ときも、走り出す前に GUI へ新しい経路を出すため）
        self._poll()
        st = super().plan(scan, vs, p, dt)
        if st.phase == LOCATED:
            st.start_blocked = self._start_blocked()
            if st.start_blocked:
                st.reason = f"自己位置を特定済み。ただし{st.start_blocked}"
            elif not self._routes or self._built_avoid_ver != self._avoid_ver:
                # 押してもすぐには出ない。押せば経路ができ次第出発する（`_race`）
                st.reason += "（経路を作っている。できるまでは『走行を開始』を押しても出発を待つ）"
        self._fill_route_state(st)
        return st

    # ── 人間・信号からの要求 ──

    def set_engaged(self, engaged: bool) -> None:
        """`planning_node` が毎周期渡す。入った瞬間（GUI の「走行を開始」）をミッションの時計の起点にする。"""
        if engaged and not self._engaged:
            self._engage_edge = True
        elif not engaged:
            self._engage_edge = False
            self._engage_ns = 0
        super().set_engaged(engaged)

    def on_vehicle_state(self, vs: VehicleState) -> None:
        super().on_vehicle_state(vs)
        if self._engage_edge:
            self._engage_edge = False
            self._engage_ns = int(vs.t_capture)

    def _begin_race(self, st: AutoState) -> None:
        """RACE へ入る。走行の途中の再特定（見失い・車を動かされた）では、周回の数えかけを残す。

        ★ 親は周回の進み（`_lap_s`・`_lap_frac`）とゲートを消すので、半周以上進んだ所で見失うと
        その周が数えられず、周回数のミッションで 1 周余計に走った。"""
        keep = self._race_started
        saved = (self._lap_s, self._lap_gate, self._lap_frac) if keep else None
        super()._begin_race(st)
        if saved is not None:
            self._lap_s, self._lap_gate, self._lap_frac = saved

    def request_load(self, name: str) -> None:
        super().request_load(name)
        if self._load_error:
            return
        self._map_name = name
        self._switch.reset()
        self._avoid_ver += 1                 # 読んだ地図の設定で作った経路ができるまで走り出さない
        self._routes, self._route_cls, self._route_err, self._route_warn = {}, {}, {}, {}
        self._route_paths = {}
        self._graph = None
        self._abort_job()                    # 前の地図の計算は止めて捨てる
        self._job_again = False
        self._refine_next = False
        self._drop_job("_stop_job")
        self._stop_retry_t = 0.0
        self._stop_error = self._build_error = self._auto_note = ""
        self._race_started = False
        self._stopping, self._stop, self._park = "", None, None
        self._want_group = ""
        self._switch_note = ""
        self._note = ""
        try:
            self._cfg = RouteConfig.from_json(mapstore.load_routes(name))
        except ValueError as e:
            self._cfg = RouteConfig()
            self._note = f"経路の設定を読めない（{e}）。既定の経路で走る"
        # 自動経路の元（経路の設定には書かない、モジュール docstring）
        self._set_auto_source(self._cfg.explore_traj,
                              self.path.xy if self.path is not None and len(self.path) >= 20 else None)
        if not self._load_cached_lines(name):
            self._submit(graph=None)

    # ── 仕上げた経路の写し（地図ごと。`mapstore.save_line_cache`） ──

    def _cache_key(self, p: dict[str, float]) -> str:
        """経路を作る条件の指紋: 地図・経路の設定・線の設定・車の諸元・学習値で引き直すか・コード。
        どれかが違えば写しは使わない（作り直す）。

        ★ **学習した値そのものは入れない。** 値は走るたびに少しずつ変わるので、入れると写しが当たらず、
        起動のたびに仕上げ前の線で 2 周走った（会場の試走 `surge_20261031_055134`・`061401`: Pi の走行中は
        仕上げに約 35 秒かかり 12.5/12.3s → 10.1s）。ラインは同定値で引く（学習値で引き直す `grip_reline` は 2026-12-01 に消した。
        鍵の `False` はその名残で、保存済みの写しを無効にしないため残す）。
        """
        g = self.slam.grid
        h = hashlib.sha256()
        h.update(_CODE_DIGEST.encode())
        h.update(np.ascontiguousarray(g.trinary()).tobytes())
        h.update(repr((g.resolution, tuple(g.origin), self._cfg.to_json(), self._auto_start,
                       self._auto_wps, self._line_key(p), False,
                       sorted(_line_kwargs(p, self.vehicle, True, None).items(),
                              key=lambda kv: kv[0]))).encode())
        return h.hexdigest()

    def _start_blocked(self) -> str:
        """『走行を開始』を押しても出発できない理由（空 = 出発できる・経路を作っている最中）。

        ★ 会場の試走 `surge_20261031_052854` で、経路が作れないまま「『走行を開始』で出発する」と出ていて 5 回押された。
        """
        if self._job is not None:
            return ""
        if not self._routes:
            why = (self._build_error or self._note or "・".join(self._route_err.values())
                   or "経由点を置いてください")
            return f"経路が無い（{why}）"
        if self._built_avoid_ver != self._avoid_ver:
            return f"避ける範囲を反映した経路を作れない（{self._note or self._build_error}）"
        return ""

    def _load_cached_lines(self, name: str) -> bool:
        """同じ条件で作った経路があれば取り込む（仕上げの 8 秒を待たず、1 周目から仕上げた線で走る）。

        先にメモリの写し（自動運転を解いて同じ地図を読み直したとき）、無ければ地図の横のファイル。
        """
        p = self._p or {s.key: s.default for s in self.params}
        key = self._cache_key(p)
        mem = self._mem_lines
        if mem is not None and mem[0] == key:
            self._built_key = self._line_key(p)
            self._refine_next = False
            self._install(mem[1])
            self._built_avoid_ver = self._avoid_ver
            if not mem[2]:
                self._submit(graph=self._graph, refine=True)    # 仕上げの前に解いた。仕上げ直す
            return True
        try:
            data = mapstore.load_line_cache(name, key)
            out = pickle.loads(data)[0] if data else None      # (経路, 引いたときの学習値。今は常に None)
        except Exception:                  # noqa: BLE001  壊れた写し・前の形式の写しは捨てて作り直す
            out = None
        if not isinstance(out, _BuildOut) or not out.routes:
            return False
        self._built_key = self._line_key(p)
        self._refine_next = False
        self._install(out)
        self._built_avoid_ver = self._avoid_ver        # 写しの指紋は経路の設定ごと（`_cache_key`）
        self._note = "仕上げた経路を地図から読んだ"
        self._mem_lines = (key, out, True, None)
        return True

    def _save_cached_lines(self, out: _BuildOut, key: str, grip: tuple | None) -> None:
        if not self._map_name or not out.routes or out.errors:
            return
        try:
            mapstore.save_line_cache(self._map_name, key, pickle.dumps((out, grip)))
        except Exception:                  # noqa: BLE001  保存できなくても走りは止めない
            pass

    def request_routes(self, text: str) -> None:
        """GUI の経由点エディタが「保存」したときに呼ばれる。"""
        try:
            cfg = RouteConfig.from_json(text)
        except ValueError as e:
            self._note = str(e)
            return
        self._note = ""
        if cfg.explore_traj is None:
            cfg.explore_traj = self._cfg.explore_traj
        rebuild = not cfg.same_groups(self._cfg)
        # 避ける範囲は地図に塗ってから道路グラフを作るので、変わったらグラフから作り直す
        regraph = not cfg.same_rects(self._cfg)
        if regraph or cfg.to_dict(with_traj=False)["avoid"] != self._cfg.to_dict(with_traj=False)["avoid"]:
            self._avoid_ver += 1            # これを反映した経路ができるまで走り出さない（`_race`）
        self._cfg = cfg
        self._stop_retry_t = 0.0            # 停止点・ミッションを直したらすぐ試す
        self._stop_error = ""
        if self._map_name:
            self._save_routes(self._map_name)
        # ★ 最初の計算がまだ走っている間（`_graph` が無い）の編集も取りこぼさない。
        #   `_submit` は計算中なら「終わったらやり直す」印を立てるだけ
        if rebuild and (self._graph is not None or self._job is not None):
            # ★ 前の設定の計算は止めて捨て、仕上げなしの線を先に出す（Pi で仕上げ込みは約10秒。
            #   それを待つ間に走り出すと、1周目を避ける範囲の中を通る古い線で走った）。仕上げは
            #   取り込んだ後に `_refine_next` で投げ直す。★急ぎ用ワーカーには投げない（走行中の
            #   障害物回避・停止経路が数秒待たされる）
            running = self._job is not None
            self._abort_job()
            self._job_again = self._regraph = False
            self._submit(graph=None if regraph or running else self._graph, refine=False)
        if self._build_error and self.phase == DONE:
            self._build_error = ""          # 経路が無いまま DONE に居る。作り直しの結果を待つ
        self._map_dirty = True
        self._route_ver += 1

    def _save_routes(self, name: str) -> None:
        """経路の設定を地図の横へ書く。書けなくても（ディスクが一杯など）走りは止めず、理由を出す。"""
        try:
            mapstore.save_routes(name, self._cfg.to_json())
        except OSError as e:
            self._note = f"経路の設定を保存できない（{e}）"

    def request_route(self, group: str, source: str = "gui") -> None:
        """走行中に経路のグループを切り替える（GUI の A〜D ボタン、信号認識）。"""
        if self._stopping:
            self._switch_note = "停止点へ向かっているので切り替えない"
            return
        self._want_group = group
        line = self._routes.get(group)
        if line is None:
            self._switch_note = f"グループ{group}の経路が無い"
            return
        self._switch_note = ""
        self._switch.request(group, line, source)

    def request_signal(self, value: str, source: str = "signal") -> None:
        """信号認識（`route/select` トピック）の値。`signal_map` でグループに読み替える。

        値そのものがグループ名（A〜D）なら、対応表が無くてもそのグループへ切り替える。
        """
        group = self._cfg.signal_map.get(value) or (value if value in ROUTE_KEYS else "")
        if not group:
            self._switch_note = f"信号『{value}』に対応するグループが無い"
            return
        self.request_route(group, f"{source}:{value}")

    # ── ワーカー ──

    def _submit(self, *, graph: RoadGraph | None, refine: bool | None = None) -> None:
        """経路を（作り直して）ワーカーへ投げる。

        :param refine: 見積もりラップの仕上げをするか。`None` なら、**走れる経路がまだ無いときは
            しない**（0.5 秒前後で「まず走れる線」を出す）。その経路を取り込んだら、同じ道路グラフで
            仕上げ込みをもう一度投げる（`_poll`。magp2 の自動経路で Pi 約3〜5秒・Mac 約1秒、2026-11-02）。
            できた版へは乗れる場所で移る
        """
        if self._job is not None:
            self._job_again = True          # 走っている計算が終わってからやり直す
            self._regraph = self._regraph or graph is None
            return
        self._regraph = False
        p = self._p or {s.key: s.default for s in self.params}
        self._built_key = self._line_key(p)
        self._job_avoid_ver = self._avoid_ver
        g = self.slam.grid
        seed = None
        traj = self._cfg.explore_traj
        if traj is not None and len(traj):
            seed = (float(traj[0, 0]), float(traj[0, 1]))
        if refine is None:
            refine = bool(self._routes)
        self._refine_next = not refine
        self._job_refined = refine
        # 条件の指紋。メモリの写し（`_mem_lines`）に使い、仕上げ込みの計算はファイルの写しにも残す
        # （`_poll`。学習値で引き直した線も、引いたときの値と一緒に残す。`_cache_key`）
        self._job_mem_key = self._cache_key(p)
        self._job_cache_key = self._job_mem_key if refine and self._map_name else ""
        self._job = submit_job(
            _compute_routes, self._plan_trinary(), g.resolution, tuple(g.origin), seed,
            None if traj is None else traj.copy(), self._groups_to_build(), dict(p),
            self.vehicle, graph,
            auto_start=self._auto_start,
            avoid=list(self._cfg.avoid), refine=refine, grip=None,
            parallel=self._may_parallel(), k_us=self._us_k(p),
            auto_fallback=list(self._auto_wps) if self._auto_start is not None else None)

    def _abort_job(self) -> None:
        """経路の計算を止めて結果を捨てる。走っていればワーカーごと止める（共通の `_drop_job`）。"""
        self._drop_job("_job")

    def _plan_trinary(self) -> np.ndarray:
        """経路を作るための3値地図の写し（避ける範囲を壁として塗ったもの）。"""
        g = self.slam.grid
        return paint_avoid(g.trinary().copy(), g.resolution, tuple(g.origin),
                           self._cfg.avoid_rects)

    @staticmethod
    def _line_key(p: dict[str, float]) -> tuple:
        return tuple(float(p[k]) for k in _LINE_KEYS)

    def _set_auto_source(self, traj, line) -> None:
        """自動経路の元を決める。**どの場合もスタートから全周回を比べて最速を選ぶ**。

        スタートは地図作成の軌跡の出発点と向き。軌跡が無い古い地図（`.routes.json` の無い
        `mpc_toyota2` など）は、保存したレーシングライン `line` の始点と向きで代える。
        ★以前は軌跡が無いと `line` に沿った経由点で引いていて、地図作成で回った周回
        （toyota2 では島を回る 18.1s）に固定され、近道（13.5s）を選ばなかった。
        `line` に沿った経由点は、全周回の比較が失敗したときの予備にだけ使う
        """
        self._auto_start = _start_of(traj)
        if self._auto_start is None and line is not None and len(line) >= 20:
            self._auto_start = _start_of(line)
        self._auto_wps = (waypoints_from_traj(line)
                          if _start_of(traj) is None and line is not None and len(line) >= 20 else [])

    def _groups_to_build(self) -> dict[str, list[Waypoint]]:
        """作る経路。経由点のグループ＋自動経路（スタートから全周回を比べる場合は
        `_compute_routes` の `auto_start` 側で作るのでここには入れない）。"""
        out = dict(self._cfg.groups)
        if self._auto_start is None and self._auto_wps:
            out[AUTO_KEY] = list(self._auto_wps)
        return out

    def _route_paths_edges(self, key: str) -> set[int]:
        """経路 `key` が通る道路グラフのエッジ（診断・テスト用）。"""
        rp = self._route_paths.get(key)
        return set(rp.edge_ids) if rp is not None else set()

    def _start_key(self) -> str:
        """走り出す経路。設定の開始（A〜D か自動）→ 無ければ自動経路 → 最初にできた経路。"""
        if self._cfg.active in self._routes:
            return self._cfg.active
        if AUTO_KEY in self._routes:
            return AUTO_KEY
        return next(iter(self._routes), "")

    def _poll(self) -> bool:
        """計算が終わっていれば取り込む。**まだ走っていれば False。**"""
        if self._job is not None:
            if not self._job.done():
                return False
            job, self._job = self._job, None
            try:
                out: _BuildOut = job.result()
            except Exception as e:          # noqa: BLE001
                msg = f"道路グラフを作れなかった: {e}"
                # 走れる経路が既にあるなら（走行中の作り直しの失敗）それで走り続ける
                if self._routes:
                    self._note = msg
                else:
                    self._build_error = msg
            else:
                self._install(out)
                self._built_avoid_ver = self._job_avoid_ver
                if not self._job_again and out.routes and not out.errors:
                    self._mem_lines = (self._job_mem_key, out, self._job_refined, None)
                key, self._job_cache_key = self._job_cache_key, ""
                if key and not self._job_again:
                    self._save_cached_lines(out, key, None)
            if self._job_again:
                self._job_again = False
                self._submit(graph=None if self._regraph else self._graph)
            elif self._refine_next and self._routes and self._graph is not None:
                self._submit(graph=self._graph, refine=True)     # まず走れる線ができた。次は仕上げ
        if self._stop_job is not None and self._stop_job.done():
            job, self._stop_job = self._stop_job, None
            try:
                line, warn = job.result()
            except Exception as e:          # noqa: BLE001
                # 周回を続け、少し進んでからもう一度試す（車の位置で通るかどうかが変わる。
                # 毎周期は投げない）
                self._stop_error = f"停止点への経路を作れなかった（周回を続けて試し直す）: {e}"
                self._stop_retry_t = self._race_t + _STOP_RETRY_S
                self._stopping = ""
            else:
                # ★ 停止経路は**始点の側から**追う。1周回ってから止まる経路は終わりの区間が
                #   始めの区間と同じ場所を通るので、最寄り点を全体から探すと終わり側に
                #   貼り付き、1周せずにそのまま止まりに行った。ただし計算している間に車は始点から
                #   進んでいる（Pi では数百ms〜、ワーカーが混んでいればもっと）。添字 0 を起点に
                #   すると、追従の探索窓の外に車が居て、注視点が車の後ろになる。始点から前へ辿って
                #   最初に車へ近づき切った点を起点にし、それが遠ければ（経路を過ぎた）引き直す
                k = _first_nearest(line, self.slam.pose)
                if k < 0:
                    self._stop_error = "停止点への経路ができる前に通り過ぎた（引き直す）"
                    self._stop_retry_t = self._race_t
                    self._stopping = ""
                else:
                    self._stop_error = warn
                    self._set_active(_STOP_KEY, line)
                    self._hint = k
                    # ★ 乗り換えた周期の位置と向きから停止経路へ合流する（`_join_back`。走り出し・乗り直しと同じ道）。
                    #   停止経路は計算を始めたときの位置から引き、できるのは計算の後（実機の記録で 1〜5 秒・4〜10m 先）。
                    #   今の線とは別に最適化した線で、直線でも 30cm ほど離れていることがある。以前はそのまま追い、
                    #   ヘアピンの途中では内を回る今の線から外を回る停止経路へ横 21→45cm で移ろうとして壁に当たった
                    #   （sim.bench real_20261211、ミッション時間 20〜50s の 16 本中 2〜3 本）
                    self._joined = False
                    self._join_tried = self._join_ok = False
        return True

    def _set_active(self, key: str, line: rl_mod.RaceLine) -> None:
        """保留なしで経路を差し替える（走り出し・停止経路）。GUI へも配り直す。"""
        self._switch.set_active(key, line)
        self._hint = -1
        self._prev_idx = -1
        self._map_dirty = True
        self._route_ver += 1

    def _install(self, out: _BuildOut) -> None:
        self._graph = out.graph
        self._routes, self._route_cls, self._route_err = out.routes, out.centerlines, out.errors
        self._route_paths = out.paths
        self._route_warn = out.warnings
        self._auto_note = out.auto_note
        self._route_ver += 1
        self._map_dirty = True
        if self._routes:
            self._build_error = ""          # 経路ができた（DONE で経由点を直した後など）
        if self._stopping:
            return                          # 停止点へ向かっている間は乗り換えない
        key = self._switch.active_key
        if key in self._routes and self._switch.active is not None:
            # 経由点の編集で今の経路が作り直された。乗れる場所で新しい版へ移る
            self._switch.request(key, self._routes[key], "編集")
        elif (self._switch.active is not None and key != _STOP_KEY
              and self._start_key()):
            # 今の経路が無くなった（自動経路で走っている間に経由点を置いた等）。
            # 開始グループへ乗れる場所で移る
            k = self._start_key()
            self._switch.request(k, self._routes[k], "編集")
        if self._want_group in self._routes and self._want_group != key:
            self._switch.request(self._want_group, self._routes[self._want_group],
                                 self._switch.source)

    # ── BUILD（地図作成の直後） ──

    def _build(self, st: AutoState, p: dict[str, float]) -> AutoState:
        if self._build_error:
            st.reason = self._build_error
            return st
        if self._job is None and self._graph is None:
            lap = self._last_lap()
            if len(lap) < 20:
                self._build_error = f"経路を作れなかった: 軌跡が短すぎる（{len(lap)}点）"
                st.reason = self._build_error
                return st
            self._cfg.explore_traj = RouteConfig.decimate(
                forward_traj(self.slam.trajectory_array()))
            # 自動経路の元（経由点が無い間だけ使う。経路の設定には書かない）
            self._set_auto_source(self._cfg.explore_traj, lap)
            self._submit(graph=None)
        if not self._poll():
            st.reason = "経路を作っている（道路グラフ → 経路 → レーシングライン）"
            return st
        key = self._start_key()
        if not key and not self._build_error:
            errs = "・".join(f"{k}: {v}" for k, v in self._route_err.items())
            self._build_error = f"経路を作れなかった（{errs or '経由点が無い'}）"
        # ★ **経路が1本も作れなくても、地図は保存して DONE へ進む。** BUILD のままだと
        #   地図は未保存で、経由点を置き直しても進まない（数分かけた地図作成が無駄になる）。経路は DONE で経由点・避ける点を直せば作り直される
        self.path = self._routes.get(key)
        self.centerline = self._route_cls.get(key)
        self.phase = st.phase = DONE
        self._hint = -1
        self._map_dirty = True
        self._saved_map_name = self._auto_save_map()
        if self._saved_map_name:
            self._map_name = self._saved_map_name
            self._save_routes(self._saved_map_name)
        saved = (f"地図を『{self._saved_map_name}』として保存した。" if self._saved_map_name
                 else f"{self._save_error}。")
        if not key:
            st.reason = f"★{self._build_error}。{saved}経由点・避ける点を見直してください"
            return st
        g = self._graph
        st.reason = (f"経路ができた（道路グラフ: 分岐 {sum(1 for n in g.nodes if len(n.edges) >= 3)}・"
                     f"区間 {len(g.edges)}、"
                     + ((self._auto_note or "経由点が無いので自動経路を作った") if key == AUTO_KEY
                        else f"グループ {'/'.join(self._routes)}") + "）。"
                     + saved + ("経由点を編集するか、走行で開始してください"
                                if self._saved_map_name else ""))
        return st

    def _done(self, st: AutoState) -> AutoState:
        if not self._routes:
            name = f"『{self._saved_map_name}』" if self._saved_map_name else ""
            st.reason = ("経路を作っている" if self._job is not None else
                         f"★走れる経路が無い（{self._build_error or '経由点を置いてください'}）。"
                         f"地図{name}は保存済み。経由点・避ける点を見直してください")
            return st
        return super()._done(st)

    # ── RACE / STOPPED / PARK ──

    def _race(self, st: AutoState, scan: Scan, vs: VehicleState,
              p: dict[str, float], lost: bool) -> AutoState:
        self._race_clock(vs)
        if self.phase == DETOUR:
            # 迂回の途中でも時間が来たら停止経路を作り始める（迂回が終われば停止経路へ乗る）
            if self._race_started and self.path is not None and self.path.closed:
                self._maybe_finish(self.slam.pose, vs, p)
            return self._detour_step(st, scan, vs, p)
        if self.phase == PARK:
            return self._park_step(st, scan, vs, p)
        if self.phase == STOPPED:
            st.brake = True
            st.ready = True
            st.target_speed = 0.0
            st.reason = self._stopped_note or f"停止点『{self._stopping}』で停止した"
            return st

        if not self._race_started:
            if self._built_avoid_ver != self._avoid_ver:
                # 避ける範囲・点を直した後、それを反映した経路ができるまで出発しない
                st.reason = ("避ける範囲を反映した経路を作っている" if self._job is not None else
                             f"避ける範囲を反映した経路を作れない（{self._note or self._build_error}）")
                return st
            if not self._routes:
                st.reason = ("経路を準備中" if self._job is not None else
                             f"経路が無い（{self._build_error or self._note or '経由点を置いてください'}）")
                return st
            # ★ 走り出しの初期化は「まだ始めていない」で判定する。LOCATE の間に切替ボタンや
            #   信号が来ると今の経路が先に決まるので、「今の経路が無い」で判定すると初期化が
            #   飛び、前回の走行の経過時間（時間ミッションが即満了）と周回の数えかけが残った
            if self._switch.active is None:
                key = self._start_key()
                self._set_active(key, self._routes[key])
            else:
                self._set_active(self._switch.active_key, self._switch.active)
            self._race_started = True
            self._lap_s = 0.0
            # 周回のゲートは走り出した位置（スタートライン）。経路の先頭（経由点のグループは最初の経由点、
            # 自動経路は地図作成の出発点）だと、走り出しの位置によって最初の 1 周が 0.5〜1.5 周になる
            self._lap_gate = (float(self.slam.pose[0]), float(self.slam.pose[1]))
            self._lap_gate_ref = None
            self._lap_frac = -1.0
            self._joined = False
            self._join_tried = self._join_ok = False
            self._race_t = 0.0
            # ★ 時計は「走行を開始」を押した時刻から（決勝の 3 分の起点）。RACE に入った周期からだと、
            #   LOCATE・経路待ちの時間だけ駐車への移行が遅れる
            t_now = int(vs.t_capture)
            self._race_t0_ns = self._engage_ns if 0 < self._engage_ns <= t_now else t_now
            self.laps = 0
            self._race_clock(vs)               # engage から経った分をこの周期に入れる

        return self._race_drive(st, scan, vs, p, lost)

    # ── `Slam2dRaceLine._race_drive` のフック ──

    def _race_prepare(self, vs: VehicleState, p: dict[str, float]) -> None:
        """ラインの引き直しは経路の作り直し（`_cache_key`）が受け持つ。"""

    def _race_lost(self, vs: VehicleState, p: dict[str, float]) -> None:
        # 見失って止まっている間も時間の判定は続ける（戻ったときに停止経路ができている）
        if self.path is not None and self.path.closed:
            self._maybe_finish(self.slam.pose, vs, p)

    def _race_path(self, vs: VehicleState, p: dict[str, float], coasting: bool, pose) -> rl_mod.RaceLine:
        if not coasting and self._avoid is None:
            # 推測航法で続行している間は乗り換えない（乗り換え位置の判定が自己位置頼み）。
            # 障害物を避けている間も乗り換えない（避ける経路の元が変わって外れる）
            sw = self._switch.step(tuple(pose), vs.speed, tol=SWITCH_TOL, a_brake=self._lim(p).a_brake)
            if sw.switched:
                self.grip.quiet(int(vs.t_capture), "線を乗り換えた直後")
                self.grip.learner.new_line()
                self._hint = sw.hint
                self._prev_idx = -1
                self._map_dirty = True
                self._route_ver += 1
            self._switch_note = sw.reason or (self._switch_note if self._switch.pending else "")
        path = self._switch.active
        assert path is not None
        # 横グリップを学習している間は、学習した限界で速度を付け直した版を追う（`_grip_timed`）
        path = self._grip_timed(path, p)
        self.path = path
        return path

    def _race_hint(self, path: rl_mod.RaceLine, pose) -> None:
        if not path.closed and self._hint < 0:
            # 停止経路は 1 周回ってから止まると終わりの区間が始めの区間と重なるので、迂回・合流の後
            # （`_hint = -1`）に全体の最寄り点を探すと終わり側を拾って早く止まる。始点の側から探す
            k = _first_nearest(path, pose)
            if k >= 0:
                self._hint = k

    def _race_lap(self, st: AutoState, path: rl_mod.RaceLine, pp, pose, vs: VehicleState,
                  p: dict[str, float]) -> None:
        super()._race_lap(st, path, pp, pose, vs, p)
        if path.closed:
            self._maybe_finish(pose, vs, p)

    def _race_floor(self, st: AutoState, path: rl_mod.RaceLine, p: dict[str, float]) -> None:
        if not path.closed:
            # 停止点へ向かう経路: 速度の下限は上限（合流・coast）より**前**に掛ける
            st.target_speed = max(st.target_speed, min(p["creep_speed"], _STOP_APPROACH_MIN_M_S))

    def _race_open_end(self, st: AutoState, path: rl_mod.RaceLine, pose, vs: VehicleState,
                       p: dict[str, float]) -> AutoState:
        return self._approach_stop(st, path, pose, vs, p)

    def _race_label(self) -> str:
        return f"{self._switch.active_key} {self.laps}周"

    def _race_clock(self, vs: VehicleState) -> None:
        """走行を開始してからの経過（`_race_t`）を**車両状態の時刻の差**で進める。

        ★ 以前は経路を追った周期だけ `_dt` を足していたので、Hybrid A* の迂回（DETOUR）・自己位置を信用できずに
        止まった周期・LOCATE へ戻った間は時計が止まっていた。迂回や立ち往生で止まった時間だけ「180 秒で駐車へ」が
        遅れ、決勝の駐車の 1 分（`docs/archive/competition_plan.md` §4 4.）を逃す。
        時刻の差なら、間の周期を飛ばしても戻った周期で追いつく。時刻の無い車両状態（テスト）だけ `_dt` を積む。
        """
        if not self._race_started:
            return
        t = int(vs.t_capture)
        if self._race_t0_ns > 0 and t > self._race_t0_ns:
            self._race_t = (t - self._race_t0_ns) / 1e9
        elif self._race_t0_ns <= 0:
            self._race_t += self._dt

    def _grip_timed(self, path: rl_mod.RaceLine, p: dict[str, float]) -> rl_mod.RaceLine:
        """周回の経路に、学習した横の限界で速度を付け直したもの（学習していなければ `path` のまま）。

        経路の速度はワーカーが同定値で付けている（`_compute_routes`）。形は変えない。停止点へ
        向かう開いた経路は、始点・終点の速度の条件があるので付け直さない。
        """
        # 舵の上限で出せる横加速度を学んだら、横グリップを学習していなくても付け直す（`lock_speed_cap`）
        if not (self.grip.on or self.grip.lock_a() is not None) or not path.closed:
            return path
        key = self._skey(p)
        if self._grip_src is not path or self._grip_src_key != key:
            self._grip_src, self._grip_src_key = path, key
            self._grip_out = self._timed(path, p, self.grip.hold(path))
        return self._grip_out

    def _maybe_finish(self, pose, vs: VehicleState, p: dict[str, float]) -> None:
        """ミッションが終わったら停止点への経路を（ワーカーで）作り始める。"""
        if (self._stopping or self._graph is None or self._stop_job is not None
                or self._race_t < self._stop_retry_t):
            return
        m = Mission.from_dict(self._cfg.mission)
        if not m.due(self.laps, self._race_t):
            return
        stop = self._cfg.stops.get(m.then)
        if stop is None:
            return
        self._stopping, self._stop = m.then, stop
        self._stop_error = ""
        self._switch.pending, self._switch.pending_key = None, ""
        g = self.slam.grid
        start, v_start, head, near = self._stop_start(pose, vs)
        self._stop_job = submit_job(
            _compute_stop, self._plan_trinary(), g.resolution, tuple(g.origin), self._graph,
            start, stop, v_start, dict(p), self.vehicle,
            list(self._cfg.avoid),
            frozenset(self._route_paths_edges(self._switch.active_key)) or None,
            head, near, urgent=True)

    def _stop_start(self, pose, vs: VehicleState) -> tuple:
        """停止経路を引き始める姿勢・その点での速度・そこまでの今の線（停止経路の頭に付ける。無ければ `None`）と、
        今の位置から引くときの `(姿勢, 速度)`（分岐を過ぎるときの代わり。`_compute_stop`。無ければ `None`）。

        引き始めるのは、今の線を `_STOP_PREFIX_S` 秒ぶん（今の速度で、`_STOP_PREFIX_MAX_M` まで）先へ進んだ点から、
        さらに今の線が道の中心線に近く向きも揃う所まで送った点（`_calm_start`）。★停止経路は引き始める点から道の
        中心線へつなぐ（`route.plan_to`）。コーナーの途中ではレーシングラインが中心線から 50cm ほど内を通り、向きも
        80° 以上違うので、そこから引くと始点の直後で急に折れ、曲がり切れずに壁に当たった（sim.bench real_20261211）。
        ★ 今の位置から引くと、計算が終わるころ（実機の記録で 1〜5 秒・4〜10m 先）車はもう停止経路の途中に居て、
        別に最適化した線（直線でも 30cm ほど離れる）へ途中から乗ることになった。ヘアピンの途中や、停止経路が
        すぐ先の枝へ曲がる所では曲がり切れずに壁に当たった（sim.bench real_20261211）。今の線を頭に付ければ、
        計算がその時間で終わる限り乗り換えた周期の車は今の線の上に居て、線は途切れない。
        ★ 今の向きのまま直線で外挿した点から引かない（ヘアピンで向かい側の道に乗り、「逆走になる」で失敗した）。
        今の線の上の点なら道の上に居る。
        """
        x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        v = max(0.0, float(vs.speed))
        path = self._switch.active
        if path is None or not path.closed or len(path) < 3:
            return (x, y, yaw), v, None, None
        n = len(path)
        j = nearest_index(path, x, y, self._hint, window=n // 4 if self._hint >= 0 else 0)
        k = (j + 1) % n
        here = ((x, y, math.atan2(float(path.xy[k, 1] - path.xy[j, 1]), float(path.xy[k, 0] - path.xy[j, 0]))), v)
        order, s_fwd = av_mod.forward_order(path, j)
        lead = min(v * _STOP_PREFIX_S, _STOP_PREFIX_MAX_M, 0.5 * path.length)
        m = int(np.searchsorted(s_fwd, lead))
        cl = self._route_cls.get(self._switch.active_key)
        if v > 0.0 and cl is not None and len(cl.xy) >= 3:
            m = _calm_start(path, order, s_fwd, m, cl, min(s_fwd[m] + _STOP_CALM_MAX_M, 0.75 * path.length))
        a, b = int(order[m]), int(order[(m + 1) % len(order)])
        yaw_b = math.atan2(float(path.xy[b, 1] - path.xy[a, 1]), float(path.xy[b, 0] - path.xy[a, 0]))
        if m < 1:
            return here[0], v, None, None
        idx = order[:m]
        head = rl_mod.RaceLine(xy=path.xy[idx].copy(), v=path.v[idx].copy(), kappa=path.kappa[idx].copy(),
                               length=float(s_fwd[m - 1]), closed=False)
        return (float(path.xy[a, 0]), float(path.xy[a, 1]), yaw_b), float(path.v[a]), head, here

    def _approach_stop(self, st: AutoState, path: rl_mod.RaceLine, pose, vs: VehicleState,
                       p: dict[str, float]) -> AutoState:
        rem = _remaining(path, pose, self._hint)
        if self._stuck_t > p["stuck_s"]:
            # ★ 進めと言っているのに止まっている（壁に当たった）。停止経路では Hybrid A* の迂回をしないので、
            #   ここで手を打たないと計画速度のまま壁を押し続ける（`surge_20261124_075042` で 7A・12 秒）。
            #   駐車の停止点なら、後退・切り返しのできる `ParkToPoint` に今の位置から任せる。ただの停止点は止まる
            self._stuck_t = 0.0
            st.brake = True
            st.target_speed = 0.0
            if self._stop is not None and self._stop.mode == "park":
                self._start_park()
                st.reason = f"停止点『{self._stopping}』へ向かう途中で進めなくなった。ここから駐車に移る"
                return st
            self.phase = st.phase = STOPPED
            st.reason = f"停止点『{self._stopping}』へ向かう途中で進めなくなったので止まった（残り {rem:.2f}m）"
            self._stopped_note = st.reason
            return st
        v = max(0.0, vs.speed)
        # 今の速度で止まれる距離（遅延のあいだに進むぶん＋減速）
        brake_d = v * self._lim(p).react_s + v * v / (2.0 * max(self._lim(p).a_brake, 0.1))
        if rem <= brake_d + p["stop_tol"]:
            st.brake = True
            st.target_speed = 0.0
            if self._stop is not None and self._stop.mode == "park":
                if abs(vs.speed) < _STOPPED_M_S:
                    self._start_park()
                    st.reason = f"停止点『{self._stopping}』の手前で止まった。駐車に移る"
                    return st
                st.reason = f"駐車の手前で止まろうとしている（残り {rem:.2f}m）"
                return st
            if abs(vs.speed) < _STOPPED_M_S:
                self.phase = st.phase = STOPPED
                self._stopped_note = f"停止点『{self._stopping}』で停止した（残り {rem * 100:.0f}cm）"
            st.reason = f"停止点『{self._stopping}』で停止（残り {rem * 100:.0f}cm）"
            return st
        if rem <= p["creep_dist"]:
            st.target_speed = min(st.target_speed, p["creep_speed"])
        st.reason = f"停止点『{self._stopping}』へ向かっている（残り {rem:.2f}m）"
        return st

    def _hazard_now(self) -> bool:
        """駐車が終わったらハザード。"""
        return self.phase == PARK and self._park is not None and self._park.done

    def _start_park(self) -> None:
        """道の上で止まった。停止点の姿勢を車体基準に直して `ParkToPoint` へ渡す。"""
        assert self._stop is not None and self._stop.yaw is not None
        x, y, yaw = self.slam.pose
        dx, dy = self._stop.x - x, self._stop.y - y
        c, s = math.cos(-yaw), math.sin(-yaw)
        lx, ly = c * dx - s * dy, s * dx + c * dy
        lyaw = (self._stop.yaw - yaw + math.pi) % (2.0 * math.pi) - math.pi
        self._park = ParkToPoint()
        self._park.request_park_target(lx, ly, lyaw)
        self.phase = PARK

    def _park_step(self, st: AutoState, scan: Scan, vs: VehicleState,
                   p: dict[str, float]) -> AutoState:
        assert self._park is not None
        pp = {s.key: p.get(s.key, s.default) for s in ParkToPoint.params}
        if self._park.failed and self._park_tries < _PARK_RETRIES and abs(vs.speed) < _STOPPED_M_S:
            # ★ 失敗のままだと目標を出し直すまで永久に止まる（`ParkToPoint._fail`）。決勝では人が触れないので、
            #   今の自己位置（保存地図で追跡し続けている）から目標を出し直す
            self._park_tries += 1
            self._start_park()
        pst = self._park.plan(scan, vs, pp, self._dt)
        if self._park.failed:
            pst.reason += (f"（出し直し {self._park_tries}/{_PARK_RETRIES}）" if self._park_tries < _PARK_RETRIES
                           else "（出し直しの上限。ここで止まる）")
        pst.mode, pst.planner, pst.phase = self.id, self.name, PARK
        pst.pose_x, pst.pose_y, pst.pose_yaw = st.pose_x, st.pose_y, st.pose_yaw
        pst.match_score = st.match_score
        pst.laps = self.laps
        pst.reason = f"駐車『{self._stopping}』: {pst.reason}"
        return pst

    # ── GUI へ ──

    def _fill_route_state(self, st: AutoState) -> None:
        st.route_active = self._switch.active_key
        st.route_pending = self._switch.pending_key
        st.route_source = self._switch.source
        st.route_groups = sorted(self._routes)
        notes = [x for x in (self._switch_note, self._note, self._stop_error) if x]
        if AUTO_KEY in self._routes and self._auto_note:
            notes.append(self._auto_note)
        notes += [f"{k}: {v}" for k, v in self._route_err.items()]
        notes += [f"{k}: {v}" for k, v in self._route_warn.items()]
        st.route_note = "・".join(notes)
        st.mission = Mission.from_dict(self._cfg.mission).describe(self.laps, self._race_t)
        if self._stopping:
            st.mission = f"停止点『{self._stopping}』へ"

    def snapshot(self) -> AutoMap | None:
        m = super().snapshot()
        if m is None:
            return None
        # 親は変わっていなければ同じ `AutoMap` を返す。経路の版も同じなら詰め直さない
        # （`planning_node` は 10Hz で呼ぶ。グラフと全経路の tolist は毎回やると無駄）
        if m is self._snap_map and self._snap_ver == self._route_ver:
            return m
        # 親が詰め直したとき（`_map_ver`）と、こちらの経路の版が進んだときの両方で変わる値
        m.route_seq = self._map_ver + self._route_ver
        m.route_active = self._switch.active_key
        if self._switch.active is None and (key := self._start_key()):
            # ★ 走り出す前（LOCATED・DONE）は、親が詰めたライン（`self.path` = 地図ファイルに保存した
            #   ライン）ではなく走り出す経路を太線で出す。避ける範囲を保存して作り直しても、太線が
            #   古いままで「走行を開始するまで再計算されない」ように見えた
            line = self._routes[key]
            m.route_active = key
            m.raceline = line.xy.reshape(-1).tolist()
            m.raceline_v = line.v.tolist()
        m.routes_json = self._cfg.to_json(with_traj=False)
        if self._graph is not None:
            xs: list[float] = []
            breaks: list[int] = []
            for e in self._graph.edges:
                pts = e.xy[:: max(1, len(e.xy) // 200)]
                if len(pts) and not np.array_equal(pts[-1], e.xy[-1]):
                    pts = np.vstack([pts, e.xy[-1:]])
                breaks.append(len(xs) // 2)
                xs.extend(np.round(pts, 3).reshape(-1).tolist())
            m.graph_xy, m.graph_breaks = xs, breaks
        m.routes = {k: np.round(v.xy, 3).reshape(-1).tolist() for k, v in self._routes.items()}
        if self._switch.active_key == _STOP_KEY and self._switch.active is not None:
            m.routes[_STOP_KEY] = np.round(self._switch.active.xy, 3).reshape(-1).tolist()
        self._snap_map, self._snap_ver = m, self._route_ver
        return m


def _start_of(traj) -> Waypoint | None:
    """地図作成の軌跡の出発点と向き（自動経路のスタート＝スタート/フィニッシュ）。

    向きは出発点から 0.5m 進んだ点への方向（出発直後の数cmは静止中のゆらぎで向きが暴れる）。
    """
    if traj is None or len(traj) < 2:
        return None
    xy = np.asarray(traj, dtype=np.float64)[:, :2]
    d = np.hypot(xy[:, 0] - xy[0, 0], xy[:, 1] - xy[0, 1])
    far = np.nonzero(d >= 0.5)[0]
    if not len(far):
        return None
    j = int(far[0])
    return Waypoint(float(xy[0, 0]), float(xy[0, 1]),
                    math.atan2(xy[j, 1] - xy[0, 1], xy[j, 0] - xy[0, 0]))


#: 停止経路の起点として採る、車からの距離の上限 [m]（`_first_nearest`）
_STOP_JOIN_M = 0.5


def _first_nearest(path: rl_mod.RaceLine, pose, max_d: float = _STOP_JOIN_M) -> int:
    """開いた経路を始点から辿って、車へ近づき切った最初の点の添字（無い・`max_d` より遠いなら -1）。

    全体の最寄り点ではなく**始点の側の最初の谷**を採る（1周回ってから止まる経路は、同じ場所を
    終わりの区間も通るため）。
    """
    d = np.hypot(path.xy[:, 0] - pose[0], path.xy[:, 1] - pose[1])
    n = len(d)
    k = 0
    while k + 1 < n and d[k + 1] <= d[k]:
        k += 1
    if d[k] > max_d:
        # 始点が少し横にずれていて最初の谷が浅い場合に備え、前半の最寄りも見る
        half = max(1, n // 2)
        k = int(np.argmin(d[:half]))
        if d[k] > max_d:
            return -1
    return k


def _remaining(path: rl_mod.RaceLine, pose, hint: int = -1) -> float:
    """開いた経路の終点まで、今の位置から経路に沿った残り距離 [m]。

    `Pursuit.remaining` は予測位置・点の刻み単位なので、停止判定には粗い。
    最寄り点からの残りを点の刻みで数え、最寄り点との前後のずれで補正する。

    :param hint: 追っている添字（`follow` の結果）。与えるとその周りだけで最寄り点を探す。
        ★1周回ってから止まる経路は始めと終わりが同じ場所を通るので、全体から探すと
        走り出した直後に「残りわずか」と出て、その場で制動した
    """
    n = len(path)
    j = nearest_index(path, pose[0], pose[1], hint, window=n // 4 if hint >= 0 else 0)
    step = path.length / max(1, n - 1)
    jj = min(j, n - 2)
    t = path.xy[jj + 1] - path.xy[jj]
    t = t / max(float(np.hypot(*t)), 1e-9)
    along = float((pose[0] - path.xy[j, 0]) * t[0] + (pose[1] - path.xy[j, 1]) * t[1])
    return (n - 1 - j) * step - along

