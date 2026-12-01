"""経路を横へずらした一時経路の共通部品（Frenet 座標の横ずれ）。

点の数と添字は元の経路と同じ（`AvoidPlan`）なので、追従（`hint`）・周回の数え方・経路の乗り換えがそのまま使える。
障害物を避ける・追い抜く経路は `overtake.py`。ここは Hybrid A* で抜けた後・経路を外れた後に経路へ戻る経路
（`blend_in`・`join_in`）と、車体と障害物の余裕の測り方、一時経路の速度の上限（`cap_speed`）。
"""

from __future__ import annotations

import math
from typing import NamedTuple

import numpy as np

from .centerline import normals, normals_open, tangents_open
from .local_map import footprint_circles
from .obstacles import Obstacle
from .raceline import RaceLine, curvature

__all__ = ["AvoidPlan", "cap_speed", "forward_order", "clearance_along", "clearance_to_points", "blend_in",
           "join_in"]

class AvoidPlan(NamedTuple):
    path: RaceLine                         #: 元の経路と同じ点数・添字。速度は呼び出し側で付ける
    window: np.ndarray                     #: ずらした点の添字（進む順）
    offset: float                          #: 横ずらしの量 [m]（左が正）
    obstacle: Obstacle | None              #: 避けている障害物（経路へ戻るだけなら None）
    clearance: float                       #: 窓の中の車体外形の最小余裕 [m]


def forward_order(path: RaceLine, index: int) -> tuple[np.ndarray, np.ndarray]:
    """`index` から進む順の添字と、そこまでの弧長 [m]。閉じた経路は1周ぶん。"""
    n = len(path)
    if path.closed:
        order = (index + np.arange(n)) % n
    else:
        order = np.arange(max(0, index), n)
    xy = path.xy[order]
    seg = np.hypot(*np.diff(xy, axis=0).T) if len(xy) >= 2 else np.zeros(0)
    return order, np.concatenate([[0.0], np.cumsum(seg)])


def _smooth(t: np.ndarray) -> np.ndarray:
    t = np.clip(t, 0.0, 1.0)
    return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)


def _body_obstacle_clearance(xy: np.ndarray, circles: np.ndarray, rc: float,
                             obstacles: list[Obstacle]) -> float:
    """車体（円被覆）を `xy` の各点に接線向きで置いたときの、障害物との最小余裕 [m]。"""
    if not obstacles or len(xy) == 0:
        return math.inf
    t = tangents_open(xy)
    c, s = t[:, 0:1], t[:, 1:2]
    px = xy[:, 0:1] + circles[None, :, 0] * c - circles[None, :, 1] * s
    py = xy[:, 1:2] + circles[None, :, 0] * s + circles[None, :, 1] * c
    best = math.inf
    for o in obstacles:
        d = np.hypot(px - o.x, py - o.y) - rc - o.r
        best = min(best, float(d.min()))
    return best


def clearance_along(xy: np.ndarray, footprint, obstacles: list[Obstacle]) -> float:
    """経路の点列 `xy` に車体を置いたときの、障害物との最小余裕 [m]（負 = 当たる）。"""
    circles, rc = footprint_circles(footprint)
    return _body_obstacle_clearance(xy, circles, rc, obstacles)


def clearance_to_points(xy: np.ndarray, footprint, pts: np.ndarray) -> float:
    """経路の点列 `xy` に車体を置いたときの、点群 `pts` (N, 2) との最小余裕 [m]（負 = 当たる）。

    障害物の重心と半径（`Obstacle.x/y/r`）は見えている面だけから出すので、近づいて見る角度が
    変わると 10cm 近く動く。避けている途中の「まだ当たるか」は、今見えている点で直接測る。
    """
    if len(xy) == 0 or len(pts) == 0:
        return math.inf
    circles, rc = footprint_circles(footprint)
    t = tangents_open(xy)
    c, s = t[:, 0:1], t[:, 1:2]
    px = xy[:, 0:1] + circles[None, :, 0] * c - circles[None, :, 1] * s
    py = xy[:, 1:2] + circles[None, :, 0] * s + circles[None, :, 1] * c
    d = np.hypot(px[:, :, None] - pts[None, None, :, 0], py[:, :, None] - pts[None, None, :, 1])
    return float(d.min()) - rc


def blend_in(path: RaceLine, index: int, d0: float, length: float, body=None) -> AvoidPlan:
    """経路から横に `d0` [m] ずれた車が、`length` [m] かけて滑らかに経路へ戻る一時経路。

    Hybrid A* で抜けた直後は経路から数cm〜10cmずれている。Pure Pursuit でそのまま乗りに
    行くと舵を大きく切り、壁寄りを通る区間で車体の角が壁に当たった（sim.bench の toyota）。
    """
    order, s_fwd = forward_order(path, index)
    win = s_fwd <= length
    idx = order[win]
    nrm = normals(path.xy) if path.closed else normals_open(path.xy)
    xy = path.xy.copy()
    xy[idx] += nrm[idx] * (d0 * _smooth((length - s_fwd[win]) / length))[:, None]
    clr = float(body.clearance(xy[idx]).min()) if body is not None and len(idx) >= 2 else math.inf
    rl = RaceLine(xy=xy, v=path.v.copy(), kappa=curvature(xy, path.closed),
                  length=path.length, closed=path.closed)
    return AvoidPlan(rl, idx, d0, None, clr)


def join_in(path: RaceLine, index: int, d0: float, slope0: float, length: float, body=None) -> AvoidPlan:
    """経路から横に `d0` [m]、向きが傾き `slope0`（= tan(車の向き − 経路の接線)）だけずれた車が、
    `length` [m] で経路へ合流する一時経路（横ずれ d(s) は 5 次のエルミート曲線）。

    d(0) = d0・d'(0) = slope0・d''(0) = 0、d(L) = d'(L) = d''(L) = 0。始点で車の位置と向きに一致し、
    終点で経路の位置・向き・曲率につながる。`blend_in`（向きは経路と同じとみなす）の一般化で、
    走り出し・経路から外れた所から**周回と同じ速度の計画で**乗りに行くために使う（`Slam2dRaceLine._join_back`）。
    """
    order, s_fwd = forward_order(path, index)
    win = s_fwd <= length
    idx = order[win]
    t = s_fwd[win] / length
    t2, t3 = t * t, t * t * t
    h0 = 1.0 - 10.0 * t3 + 15.0 * t3 * t - 6.0 * t3 * t2
    h1 = t - 6.0 * t3 + 8.0 * t3 * t - 3.0 * t3 * t2
    d = d0 * h0 + slope0 * length * h1
    nrm = normals(path.xy) if path.closed else normals_open(path.xy)
    xy = path.xy.copy()
    xy[idx] += nrm[idx] * d[:, None]
    # 始点より後ろも、車の向きの直線（d = d0 − slope0·s）で `_JOIN_BACK_M` だけ延ばす。ずらさないと始点の直前で
    # 折れ目ができ、始点の曲率が数 1/m に跳ねる（追従の曲率のフィードフォワード・曲率の判定がそれを拾う）
    back = _back_order(path, index, _JOIN_BACK_M)
    if back[0].size:
        xy[back[0]] += nrm[back[0]] * (d0 - slope0 * back[1])[:, None]
    clr = float(body.clearance(xy[idx]).min()) if body is not None and len(idx) >= 2 else math.inf
    rl = RaceLine(xy=xy, v=path.v.copy(), kappa=curvature(xy, path.closed),
                  length=path.length, closed=path.closed)
    return AvoidPlan(rl, idx, d0, None, clr)


#: `join_in` が始点より後ろを車の向きの直線で延ばす長さ [m]
_JOIN_BACK_M = 0.6


def _back_order(path: RaceLine, index: int, length: float) -> tuple[np.ndarray, np.ndarray]:
    """`index` の直前から後ろへ `length` [m] までの添字と、そこまでの（後ろ向きの）弧長 [m]。"""
    n = len(path)
    out, dist = [], []
    s, i = 0.0, index
    for _ in range(n // 2):
        j = (i - 1) % n if path.closed else i - 1
        if j < 0:
            break
        s += float(np.hypot(*(path.xy[i] - path.xy[j])))
        if s > length:
            break
        out.append(j)
        dist.append(s)
        i = j
    return np.array(out, dtype=np.int64), np.array(dist)


def cap_speed(path: RaceLine, window: np.ndarray, v_cap: float, a_brake: float,
              a_accel: float | None = None) -> RaceLine:
    """窓の中の速度を `v_cap` に抑え、窓の手前は `a_brake` で減速し切れるように下げる。

    `a_accel` を与えると、窓の後ろも `a_accel` で加速し切れる速度に抑える（与えないと窓の
    出口の1点で元の速度へ跳び、摩擦円で見込んだ加速度を超える指令になる）。
    """
    v = path.v.copy()
    v[window] = np.minimum(v[window], v_cap)
    n = len(path)
    first = int(window[0])
    vi = float(v[first])
    i = first
    for _ in range(n - len(window)):
        j = (i - 1) % n if path.closed else i - 1
        if j < 0:
            break
        ds = float(np.hypot(*(path.xy[i] - path.xy[j])))
        lim = math.sqrt(vi * vi + 2.0 * a_brake * ds)
        if v[j] <= lim:
            break
        v[j] = lim
        vi, i = lim, j
    if a_accel is not None:
        i = int(window[-1])
        vi = float(v[i])
        for _ in range(n - len(window)):
            j = (i + 1) % n if path.closed else i + 1
            if j >= n:
                break
            ds = float(np.hypot(*(path.xy[j] - path.xy[i])))
            lim = math.sqrt(vi * vi + 2.0 * a_accel * ds)
            if v[j] <= lim:
                break
            v[j] = lim
            vi, i = lim, j
    return RaceLine(**{**path._asdict(), "v": v})
