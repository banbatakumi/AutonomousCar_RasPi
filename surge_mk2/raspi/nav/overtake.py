"""障害物・他車を避けて追い抜く一時経路（Frenet 格子の部分経路。動く相手だけ時刻つきで照らす）。

毎周期（点群 10Hz）、今の姿勢から、レーシングラインに対する横ずれ `d(s)` の候補をまとめて作り、
**その瞬間の地図の道幅（`room`）と障害物の位置**と照らして、通れるもののうち窓を抜ける時間が
いちばん短いものを選ぶ（Werling ら 2010 の Frenet 格子）。

    d(s) = 5次多項式  今の状態 (d0, d0', d0'') → (dT, 0, 0)        0 ≤ s < L1   （入る）
         = dT                                                     L1 ≤ s < S2  （並ぶ）
         = dT · (1 − smoothstep((s − S2) / L3))                   S2 ≤ s       （戻る）

障害物は Frenet 上の矩形（経路に沿った範囲 × 横の範囲）。LiDAR に見えるのは手前の面だけなので、前の物は奥へ
`opp_length` の見えない厚みを足す。**速度は、相手が経路に沿って進む速さ u だけを使う**（相手の線や速さの学習は持たない —
2026-12-01 の作り替え、`docs/archive/review_2026-12-01_slam2d.md` §5）:

- 候補の形を作るときは、前を進む相手の箱を自車が追いつくまでに相手が進むぶん `[s_lo, s_hi]/(1−r)` へ伸ばす（r = u ÷
  相手の居る所の経路の速度）。当たりの確かめ（`eval_cand`）では、相手は速さ比 r のまま線に沿って進むとし（`_motion`）、
  自車が各点に着く時刻の位置で照らす（2026-12-11）。戻る候補は窓の中で戻るものだけなので、**窓の中で抜き切れない追い抜きは
  始めない**。r ≥ `_R_MAX` で前に居る相手は窓の外まで塞ぐ（付いていく）
- 一度横へ出たら抜き切る: 出ている側の候補は動く相手との余裕を緩めて確かめ、続ける候補が通れる限り続ける（`eval_cand` の
  `keep_side`・`plan`。バンビの方針「時々接触してもよいので、自分より遅い相手は確実に抜く」）
- 動く車は自分の線を走り横へ寄ってくるので、箱を横に `w_grow_max` 太らせる（予測はしない）
- 塞がれたら "blocked" と前の相手（`lead`）を返す。付いていく速さは呼び出し側の付いていく制御が決める

格子に通れる候補が無いときだけ、`d(s)` を3次スプラインの節点の値で直接最適化する候補（QP、`_qp_cands`）を足す。
道幅・曲率・障害物の制約をスプラインそのものに経路の点ごとに掛け、Goldfarb–Idnani の双対の有効制約法（厳密解・
解なしを厳密に判定。C 版があればそれ）で解く。確かめは格子の候補と同じ `eval_cand`（2026-12-11）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import NamedTuple

import numpy as np

from .avoid import AvoidPlan
from .centerline import normals
from .native import addr as _addr, f64 as _f64, lib as _NATIVE_LIB
from .obstacles import MOVING_MIN_SPEED, Obstacle
from .raceline import ENV_U, RaceLine, curvature

__all__ = ["OvertakeConfig", "Track", "Cand", "OvertakeResult", "frenet_state", "frenet_tracks", "plan",
           "eval_cand", "build"]

#: 格子の点の間隔 [m]（経路の点 0.1m の 2〜3 つおき）。速いときは粗くする（車体の長さ 0.37m より
#: 細かければ、静止物を飛び越す判定にはならない）
_STEP = 0.2
_STEP_FAST = 0.3
#: 見る先の長さ [m] = clip(速さ × `_H_T`, `_H_MIN`, `_H_MAX`)
_H_MIN = 6.0
_H_T = 2.5
_H_MAX = 12.0
#: 経路から横にこれより離れた障害物は見ない [m]
_LAT_MAX = 1.5
#: 戻り始めを振る間隔 [m]
_S2_STEP = 0.4
#: 前の計画の上に居るとみなす横のずれ [m]（居れば前の計画の状態から出発する）
_ON_PLAN_M = 0.08
#: 前の周期と反対の側へ出る候補に足す時間 [s]（左右のばたつきを抑える）
_SWITCH_COST = 0.15
#: 窓の終わりで線へ戻り切っていない横ずれ・候補の最大の横ずれに掛ける時間 [s/m]
_END_COST = 0.4
_LAT_COST = 0.05
#: 前の計画をそのまま続ける候補から引く時間 [s]
_KEEP_BONUS = 0.05
#: 経路の上に居るとみなす横のずれ [m]
_ON_LINE_M = 0.05
#: 今の速さから減速し切れるかの許し [m/s]（`_speeds` の `feasible`。C 版 `ot_speeds` へ渡す）
_V_TOL = 0.3
#: 元の線がすでに曲率の限界を超えている所（ヘアピン）で、**線へ戻る候補**に許す上乗せ（限界に対する割合）。
#: 横へ出る候補には許さない（★許すと、ヘアピンの出口で横へ出て舵が足りず壁へ寄った。sim.bench --mover、相手 0.4 倍）
_KAPPA_SLACK = 0.1
#: ヘアピンで障害物を枝ごとに射影する範囲 [m]（`frenet_tracks`）
_BRANCH_M = 0.8
#: 乗っている計画を続ける候補の確かめで許す道幅 [m] と曲率の割合（`eval_cand` の `keep_last`）。★時間が最短の候補は
#: 道幅が尽きる直前で戻るので道幅の境目に居り、毎周期の格子のずれ（0.2〜0.3m）による標本化の差で、一度確かめて乗った
#: 計画が落ちて「横へ出ては戻る」を繰り返した。道幅には壁との余裕（`avoid_clear`）が別に入っている
_KEEP_ROOM_TOL = 0.02
_KEEP_KAPPA_TOL = 0.03
#: 相手と経路の速さの比がこれ以上なら、窓の中では抜き切れないとする（窓の外まで塞ぐ）
_R_MAX = 0.9
#: 一時経路（`build`）で、車の後ろを今の向きのまま延ばす長さ [m]。経路の点 3 つぶん: 追従の接線（MPC は前後の点）・
#: 3 点の曲率（確かめは窓の 1 つ後ろの点も見る）・速度の曲率（`raceline.speed_kappa` の弦 0.4m）が車の位置で
#: 後ろの点を読むので、そこまでは車の本当の向きにそろえる
BACK_TANGENT_M = 0.3
#: 横ずれ `d(s)` を直接最適化する候補（QP、`_qp_cands`）。★格子（入る→並ぶ→戻る）は形が決まっているので、
#: コーナーの途中の障害物を内側で抜けた後、線が内側の壁へ寄っていく所で「戻り」が道幅か曲率のどちらかで必ず落ち、
#: 通れる道があるのに "blocked" → Hybrid A* の迂回（低速）になった（自宅コースの地図で障害物を線の上 13 か所に置くと
#: 全部。2026-12-11）。QP は壁に沿って戻る形も作れる（Apollo の piecewise jerk path と同じ考え方）。
#: 形は節点の値で決まる3次スプライン（`_spline`）で、道幅・曲率・障害物の制約はスプラインそのものに経路の点ごとに
#: 掛ける（スプラインは節点の値の線形式。節点でだけ守ると、節点の間で確かめに落ちた）
#: 節点の間隔 [m]
_QP_STEP = 0.25
#: QP で守る曲率（車の限界に対する割合）。確かめ（`eval_cand`）は 95%（点の間の中点も見る）
_QP_KAPPA = 0.92
#: 目的関数の重み: ∫d²（線から離れない＝線はラップタイム最適）・∫(d'')²（曲率の変化）・∫(d''')²（舵の速さ）
_QP_W = (1.0, 0.3, 0.05)
#: 曲率の線形化（κr/(1−κr·d) を d の周りで）をやり直す回数
_QP_SQP = 2
#: 障害物との当たりを QP の候補で確かめる点の間隔 [m]（スプラインなので細かく取れる。格子の点 0.2〜0.3m のままだと、
#: 前後の点との間で取りうる横ずれの範囲（`_collide`）が入る途中の傾きのぶん大きく出て、QP が守った間隔でも落ちる）
_QP_COLLIDE_STEP = 0.025
#: QP の道幅を内へ狭める量 [m]。★QP の解は道幅の境目に張り付くので、道幅（法線方向のレイ・車体の張り出しの近似）と
#: 車体外形での確かめ（`Slam2dRaceLine._overtake_ok`）の差で「壁4cm」と落ちた（合格線 5cm）
_QP_ROOM_IN = 0.015
#: QP で障害物との横の間隔に足す量 [m]（確かめの `_collide` が点の前後で取る横ずれの範囲のぶん）
_QP_OBS_IN = 0.015
#: これより制約を外れた QP の解は捨てる [m 相当]。解法は厳密なので、外れるのは制約が両立しない（その側では
#: 通れない）とき（外れ = ∞）だけ
_QP_VIOL = 0.01
#: 左右の組み合わせを振る障害物の数（それより先の物は空いている側）
_QP_MAX_TRACKS = 2


@dataclass(frozen=True)
class OvertakeConfig:
    half_width: float                      #: 車体の半幅 [m]
    front: float                           #: base_link から車体前端 [m]
    rear: float                            #: base_link から車体後端 [m]
    kappa_max: float                       #: 経路に許す曲率の上限 [1/m]
    a_brake: float                         #: 減速度 [m/s²]
    a_accel: float                         #: 加速度 [m/s²]
    #: 前後の上限の包絡 `(加速, 減速)`（`raceline.ENV_U` の各点、横の使い具合 u ごと。走行中に学習した g-g 図、
    #: `grip.LongLearner`）。None なら摩擦円。速度プロファイル（`speed_profile`）と同じモデル（`_Long`）
    env: tuple | None = None
    margin_lat: float = 0.10               #: 障害物の横の余裕 [m]
    margin_long: float = 0.10              #: 障害物の前後の余裕 [m]
    #: 前の物の見えない奥行き [m]（後ろ面しか見えないので、奥へこれだけ足す。車の長さ）
    opp_length: float = 0.40
    #: 動く車の箱を横に太らせる量 [m]（相手は自分の線を走り、横へ寄ってくる）
    w_grow_max: float = 0.06


class Track(NamedTuple):
    """Frenet 上の障害物（車の今の位置を s=0 とした経路に沿った範囲と、経路からの横の範囲）。"""

    s_lo: float
    s_hi: float
    d_lo: float
    d_hi: float
    u: float                               #: 経路に沿って進む速さ [m/s]（動かない・逆へ進む物は 0）
    moving: bool
    src: Obstacle


class Cand(NamedTuple):
    """1 つの候補（`s` は出発点 `s0` からの距離）。`s0` は経路の始点からの弧長 [m]。"""

    s0: float
    d0: float
    d1: float
    d2: float
    dT: float
    L1: float
    S2: float                              #: 戻り始め
    L3: float
    #: QP の候補なら形そのもの（`_spline` の節点。`s0` からの距離）。このとき dT は最大の横ずれ（符号 = 側）、
    #: L1 = S2 はそこまでの距離、S2 + L3 は線へ戻り切る距離（表示・一時経路の長さ用）
    knots: tuple | None = None

    def at(self, x: float) -> tuple[float, float, float]:
        if self.knots is not None:
            d, d1, d2 = _spline_eval(self.knots, np.array([x]))
            return float(d[0]), float(d1[0]), float(d2[0])
        d, d1, d2 = _profile(np.array([x]), *(np.array([v]) for v in self[1:8]))
        return float(d[0, 0]), float(d1[0, 0]), float(d2[0, 0])


class OvertakeResult(NamedTuple):
    #: "clear" = 経路のまま通れる / "avoid" = `cand` に乗る / "blocked" = 通れる候補が無い
    status: str
    plan: AvoidPlan | None
    cand: Cand | None
    #: 使える候補を良い順に（`cand` が先頭）。呼び出し側が直交座標で確かめ、落ちたら次を使う。"blocked" では逃げ道 1 本
    ranked: list
    #: 経路のままだと当たる障害物のうち最初のもの（"blocked" のとき、付いていく相手）。実際の位置
    lead: Track | None
    n_cands: int
    why: str
    #: 選んだのが前の計画をそのまま続ける候補か（形は前と同じ。作り直さなくてよい）
    kept: bool = False


def _quintic(d0, d1, d2, dT, L):
    """(d0, d1, d2) → (dT, 0, 0) を長さ L で結ぶ5次多項式の 3〜5 次の係数（配列）。"""
    h0 = dT - (d0 + d1 * L + 0.5 * d2 * L * L)
    h1 = -(d1 + d2 * L)
    h2 = -d2
    c3 = (10.0 * h0 - 4.0 * h1 * L + 0.5 * h2 * L * L) / L ** 3
    c4 = (-15.0 * h0 + 7.0 * h1 * L - h2 * L * L) / L ** 4
    c5 = (6.0 * h0 - 3.0 * h1 * L + 0.5 * h2 * L * L) / L ** 5
    return c3, c4, c5


def _profile(x, d0, d1, d2, dT, L1, S2, L3):
    """候補 (C,) を点 x (K,) で評価した `(d, d', d'')`（どれも (C, K)）。"""
    x = np.asarray(x, dtype=float)[None, :]
    d0, d1, d2, dT, L1, S2, L3 = (np.asarray(a, dtype=float)[:, None] for a in (d0, d1, d2, dT, L1, S2, L3))
    c3, c4, c5 = _quintic(d0, d1, d2, dT, L1)
    h2 = 0.5 * d2
    # 入る区間（ホーナー法）。L1 より先は端の値 (dT, 0, 0) になるよう、x を止める
    xe = np.clip(x, 0.0, L1)
    d = d0 + xe * (d1 + xe * (h2 + xe * (c3 + xe * (c4 + xe * c5))))
    dd = d1 + xe * (d2 + xe * (3 * c3 + xe * (4 * c4 + xe * 5 * c5)))
    ddd = d2 + xe * (6 * c3 + xe * (12 * c4 + xe * 20 * c5))
    # 戻る区間: S2 から L3 で dT → 0。入る区間の先（端の値 dT, 0, 0）を上書きする
    u = (x - S2) / L3
    back = (u > 0.0) & (x >= L1)
    if back.any():
        u = np.clip(u, 0.0, 1.0)
        sm = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
        sm1 = 30.0 * u * u * (1.0 - u) ** 2 / L3
        sm2 = u * (60.0 + u * (-180.0 + 120.0 * u)) / (L3 * L3)
        d = np.where(back, dT * (1.0 - sm), d)
        dd = np.where(back, -dT * sm1, dd)
        ddd = np.where(back, -dT * sm2, ddd)
    return d, dd, ddd


def _spline(xs: np.ndarray, ys: np.ndarray, slope0: float) -> tuple:
    """節点 `(xs, ys)` を通る3次スプライン（始点の傾き `slope0`、終点の傾き 0）。`_spline_eval` に渡す形
    `(xs, ys, 節点の2階微分, slope0)` を返す。曲率（2階微分）が節点の間でも連続なので、一時経路の曲率の確かめ
    （3点の曲率）が節点で折れない。"""
    n = len(xs)
    h = np.diff(xs)
    sl = np.diff(ys) / h
    A = np.zeros((n, n))
    b = np.zeros(n)
    A[0, 0], A[0, 1], b[0] = 2.0 * h[0], h[0], 6.0 * (sl[0] - slope0)
    A[-1, -2], A[-1, -1], b[-1] = h[-1], 2.0 * h[-1], -6.0 * sl[-1]
    i = np.arange(1, n - 1)
    A[i, i - 1], A[i, i], A[i, i + 1] = h[:-1], 2.0 * (h[:-1] + h[1:]), h[1:]
    b[1:-1] = 6.0 * np.diff(sl)
    return (xs, ys, np.linalg.solve(A, b), float(slope0))


def _spline_eval(knots: tuple, x: np.ndarray):
    """`_spline` の形を点 `x` で評価した `(d, d', d'')`（どれも x と同じ形）。始点より前は始点の傾きのまま、
    終点より先は終点の値（線の上 = 0）のまま。"""
    xs, ys, M, s0 = knots
    x = np.asarray(x, dtype=float)
    i = np.clip(np.searchsorted(xs, x, side="right") - 1, 0, len(xs) - 2)
    h = xs[i + 1] - xs[i]
    a = (xs[i + 1] - x) / h
    b = 1.0 - a
    d = a * ys[i] + b * ys[i + 1] + ((a ** 3 - a) * M[i] + (b ** 3 - b) * M[i + 1]) * h * h / 6.0
    d1 = (ys[i + 1] - ys[i]) / h + (-(3.0 * a * a - 1.0) * M[i] + (3.0 * b * b - 1.0) * M[i + 1]) * h / 6.0
    d2 = a * M[i] + b * M[i + 1]
    pre, post = x < xs[0], x > xs[-1]
    d = np.where(pre, ys[0] + s0 * (x - xs[0]), np.where(post, ys[-1], d))
    d1 = np.where(pre, s0, np.where(post, 0.0, d1))
    d2 = np.where(pre | post, 0.0, d2)
    return d, d1, d2


def _shapes(cands: np.ndarray, knots: list | None, x: np.ndarray):
    """候補 (C, 8) を点 x で評価した `(d, d', d'')`（どれも (C, K)）。`knots[i]` があればその行は QP の形。"""
    d, dd, ddd = _profile(x, *cands[:, 1:8].T)
    if knots is not None:
        for i, kn in enumerate(knots):
            if kn is not None:
                d[i], dd[i], ddd[i] = _spline_eval(kn, x)
    return d, dd, ddd


#: Frenet の初期値として扱う向きのずれの上限 [rad]。超えたら追い抜きの経路を作らない（`plan`）
PSI_MAX = 1.2


def frenet_state(path: RaceLine, index: int, x: float, y: float, yaw: float):
    """車の (経路の始点からの弧長 s, 横ずれ d, d' = tan(向きのずれ))。"""
    n = len(path)
    j, j2 = index % n, (index + 1) % n
    t = path.xy[j2] - path.xy[j]
    seg = max(float(np.hypot(*t)), 1e-9)
    t = t / seg
    dx, dy = x - path.xy[j, 0], y - path.xy[j, 1]
    along = dx * t[0] + dy * t[1]
    d = -dx * t[1] + dy * t[0]
    psi = (yaw - math.atan2(t[1], t[0]) + math.pi) % (2 * math.pi) - math.pi
    # tan は ±90° で発散するので有限に抑える。抑えた値（`PSI_MAX` ちょうど）なら Frenet の多項式の初期値として
    # 意味が無いので、`plan` は追い抜きの経路を作らない
    return along, d, math.tan(max(-PSI_MAX, min(PSI_MAX, psi)))


def frenet_tracks(path: RaceLine, order: np.ndarray, s_rel: np.ndarray, nrm: np.ndarray,
                  obstacles: list[Obstacle]) -> list[Track]:
    """障害物を Frenet の矩形にする。`order`・`s_rel` は車の少し後ろから見る先までの経路の添字と
    車からの弧長（負 = 後ろ）。経路から遠い物・窓の外の物は落とす。

    ★ 経路が折り返している所（ヘアピン）では、1 つの障害物が窓の中の 2 つの枝のどちらにも近い。
    いちばん近い点へ射影すると反対側の枝に乗り、線の上の少し先に居る相手が「足元の右 0.9m」に
    見えて、抜いた直後に戻った線で当たった（sim.bench --mover）。重心から経路までの距離の谷ごとに、
    その枝の近く（±`_BRANCH_M`）だけで射影して別々の矩形にする（どちらの枝の上にも居るものとして避ける）。
    """
    out: list[Track] = []
    xy = path.xy[order]
    tn = np.column_stack([nrm[order, 1], -nrm[order, 0]])           # 接線
    K = len(order)
    step = max(float(np.median(np.diff(s_rel))) if K > 1 else 0.1, 1e-3)
    half = max(2, int(round(_BRANCH_M / step)))
    for o in obstacles:
        pts = o.pts if o.pts is not None and len(o.pts) else None
        if pts is None:
            a = np.linspace(0.0, 2 * math.pi, 9)[:-1]
            pts = np.column_stack([o.x + o.r * np.cos(a), o.y + o.r * np.sin(a)])
        cx, cy = float(pts[:, 0].mean()), float(pts[:, 1].mean())
        dc = np.hypot(xy[:, 0] - cx, xy[:, 1] - cy)
        # 距離の谷（両隣以下、端は除く）で、経路から `_LAT_MAX` 以内のもの
        mins = [k for k in range(1, K - 1)
                if dc[k] <= dc[k - 1] and dc[k] <= dc[k + 1] and dc[k] < _LAT_MAX + 0.3]
        taken: list[int] = []
        for m in sorted(mins, key=lambda k: dc[k]):
            if any(abs(m - q) <= half for q in taken):
                continue
            taken.append(m)
            lo, hi = max(0, m - half), min(K, m + half + 1)
            sub = np.arange(lo, hi)
            d2 = ((pts[:, None, :] - xy[None, sub, :]) ** 2).sum(axis=2)
            k = sub[np.argmin(d2, axis=1)]
            if np.all((k == 0) | (k == K - 1)):
                continue
            rel = pts - xy[k]
            s = s_rel[k] + (rel * tn[k]).sum(axis=1)
            d = (rel * nrm[order[k]]).sum(axis=1)
            if float(np.abs(d).min()) > _LAT_MAX:
                continue
            out.append(_track(o, s, d))
    return out


def _track(o: Obstacle, s: np.ndarray, d: np.ndarray) -> Track:
    """射影した点の Frenet 座標 `(s, d)` から矩形を作る（進む速さは `plan` が入れる）。見えない奥行き（車から遠い側。
    前の物は経路の先、後ろの物はさらに後ろ）は見えている幅ぶん。前の物は `plan` がさらに `opp_length` まで伸ばす。"""
    s_lo, s_hi = float(s.min()), float(s.max())
    d_lo, d_hi = float(d.min()), float(d.max())
    width = d_hi - d_lo
    depth = min(max(width, 0.05), 0.30)
    if 0.5 * (s_lo + s_hi) >= 0.0:
        s_hi = max(s_hi, s_lo + depth)
    else:
        s_lo = min(s_lo, s_hi - depth)
    # 点が少ないと横幅を小さく見積もる（遠くの物）。最低 10cm にする
    if width < 0.10:
        c = 0.5 * (d_lo + d_hi)
        d_lo, d_hi = c - 0.05, c + 0.05
    return Track(s_lo, s_hi, d_lo, d_hi, 0.0, False, o)


_ENV_X = np.asarray(ENV_U, dtype=float)


def _env_interp(u, fp):
    """`np.interp(u, ENV_U, fp)` と同じ折れ線（差は丸めの 1ulp まで）。C 版（`ot_speeds`）とビット一致させるため、
    積和を融合しない順で書く（np.interp は Mac・Pi のビルドで `slope·(u−x)+y` が融合され、1ulp ずれた）。"""
    fp = np.asarray(fp, dtype=float)
    j = np.clip(np.searchsorted(_ENV_X, u, side="right") - 1, 0, len(_ENV_X) - 2)
    r = (fp[j + 1] - fp[j]) / (_ENV_X[j + 1] - _ENV_X[j]) * (u - _ENV_X[j]) + fp[j]
    return np.where(u <= _ENV_X[0], fp[0], np.where(u >= _ENV_X[-1], fp[-1], r))


class _Long(NamedTuple):
    """前後に出せる加速度のモデル（速度プロファイル `raceline.speed_profile` と同じ）: 横の使い具合
    u = v²|κ| ÷ 横の限界 `grip` ごとに、包絡 `env` があればその u での値、無ければ摩擦円 `a·√(1−u²)`。

    ★以前は一定の `a_accel`・`a_brake` で計算していた。横を大きく使う所（ヘアピンの入口）でも上限いっぱい減速できる
    前提になり、付いていく計画が「ぎりぎりのブレーキ」になって実際には間に合わず追突した（計画 2.54m/s² に対し、
    減速を求めている間に実際に出たのは約 1.96m/s²）"""

    grip: np.ndarray                       #: (K,) 横の限界（摩擦円の半径）[m/s²]
    a_accel: float
    a_brake: float
    env: tuple | None

    def acc(self, v, kap, k=None):
        g = self.grip if k is None else self.grip[k]
        u = v * v * np.abs(kap) / np.maximum(g, 1e-6)
        if self.env is not None:
            return _env_interp(u, self.env[0])
        return self.a_accel * np.sqrt(np.maximum(1.0 - u * u, 0.0))

    def dec(self, v, kap, k=None):
        g = self.grip if k is None else self.grip[k]
        u = v * v * np.abs(kap) / np.maximum(g, 1e-6)
        if self.env is not None:
            return _env_interp(u, self.env[1])
        return self.a_brake * np.sqrt(np.maximum(1.0 - u * u, 0.0))


def _path_ds(ds: np.ndarray, kr: np.ndarray, d: np.ndarray, dd: np.ndarray) -> np.ndarray:
    """横ずれ `d(x)` の経路が格子の点の間に走る道のり (C, K-1)。経路の弧長 `ds` に `√((1−κr·d)² + d'²)` を掛けた
    もの。★以前は時刻を経路の弧長で出していて、カーブの外側を回る候補の時刻を短く（κ=0.45・外へ 0.4m で 18%）、
    内側を長く見積もっていた。外から抜く候補は追い付く時刻が早すぎ、内から抜く候補は遅すぎた"""
    f = np.sqrt((1.0 - kr[None, :] * d) ** 2 + dd * dd)
    return ds[None, :] * 0.5 * (f[:, :-1] + f[:, 1:])


def _speeds(kap_c, v_cap, a_lat, ds, v_now, cfg: OvertakeConfig, lon: _Long | None = None):
    """候補 (C, K) の速度: 曲率で決まる上限 → 後ろから減速 → 今の速度から加速。点 k から出る加減速はその点の
    横の使い具合で決まる（`_Long`。速度プロファイルと同じ）。今の速度から減速し切れない候補は `feasible=False`。"""
    if lon is None:
        lon = _Long(np.full(len(v_cap), 1e9), cfg.a_accel, cfg.a_brake, None)
    with np.errstate(divide="ignore"):
        v = np.minimum(v_cap[None, :], np.sqrt(a_lat[None, :] / np.maximum(np.abs(kap_c), 1e-6)))
    K = v.shape[1]
    # 道のり: 候補ごと (C, K-1)（`_path_ds`）でも経路の弧長 (K-1,) でもよい
    dsm = np.broadcast_to(ds, (v.shape[0], K - 1))
    if _NATIVE is not None and K >= 2:
        # 同じループの C 版（ビット一致）。★Python は点ごとに numpy を 10 回ほど呼び、Pi で 1 回 1.6ms・p99 4.5ms
        v, kap_c, dsm = _f64(v), _f64(kap_c), np.ascontiguousarray(dsm, dtype=np.float64)
        grip = np.ascontiguousarray(np.broadcast_to(lon.grip, (K,)), dtype=np.float64)
        env = (_ENV_X, _f64(lon.env[0]), _f64(lon.env[1])) if lon.env is not None \
            else (np.zeros(3), np.zeros(3), np.zeros(3))
        ok = np.zeros(v.shape[0], dtype=np.uint8)
        _NATIVE.ot_speeds(v.shape[0], K, _addr(v), _addr(kap_c), _addr(grip), _addr(dsm), int(lon.env is not None),
                          _addr(env[0]), _addr(env[1]), _addr(env[2]), float(lon.a_accel), float(lon.a_brake),
                          float(v_now), _V_TOL, _addr(ok))
        return np.maximum(v, 0.05), ok.astype(bool)
    for k in range(K - 2, -1, -1):
        a = lon.dec(v[:, k + 1], kap_c[:, k + 1], k + 1)
        v[:, k] = np.minimum(v[:, k], np.sqrt(v[:, k + 1] ** 2 + 2.0 * a * dsm[:, k]))
    ok = v[:, 0] >= v_now - _V_TOL
    v[:, 0] = np.minimum(v[:, 0], max(v_now, 0.0))
    for k in range(K - 1):
        a = lon.acc(v[:, k], kap_c[:, k], k)
        v[:, k + 1] = np.minimum(v[:, k + 1], np.sqrt(v[:, k] ** 2 + 2.0 * a * dsm[:, k]))
    return np.maximum(v, 0.05), ok


def _collide(x, d, dd, tracks: list[Track], cfg: OvertakeConfig, d_start: float, t=None, motion=None, keep=None):
    """候補ごとに当たる障害物があるか (C,)、当たる最初の障害物の番号 (C,)（無ければ -1）、前後で重なる間の横の間隔の
    最小 (C,)（余裕を引いた後。負 = 重なる。通れる候補が無いときに「いちばん離れていられる」候補を選ぶのに使う）。

    `motion[j]` があればその相手は線に沿って進む（`_motion`）。自車が各点に着く時刻 `t` (C, K) での位置で照らす。
    `keep[i]` の行（乗っている計画を続ける候補）は、動く相手との前後の余裕を 0・横の余裕を半分にする（`eval_cand`）。"""
    C = d.shape[0]
    hit = np.zeros(C, dtype=bool)
    first = np.full(C, -1)
    gap = np.full(C, np.inf)
    hw = cfg.half_width
    # 点と点の間（0.2〜0.3m）でも横ずれは変わる。前後の点との間で取りうる範囲を車体の横の範囲にする
    d_up = np.maximum(d, np.maximum(np.roll(d, 1, axis=1), np.roll(d, -1, axis=1)))
    d_dn = np.minimum(d, np.minimum(np.roll(d, 1, axis=1), np.roll(d, -1, axis=1)))
    d_up[:, 0], d_dn[:, 0] = np.maximum(d[:, 0], d[:, 1]), np.minimum(d[:, 0], d[:, 1])
    d_up[:, -1], d_dn[:, -1] = np.maximum(d[:, -1], d[:, -2]), np.minimum(d[:, -1], d[:, -2])
    car_lo, car_hi = x[None, :] - cfg.rear, x[None, :] + cfg.front
    for j, tr in enumerate(tracks):
        m_lat = cfg.margin_lat
        if tr.s_lo - cfg.margin_long < cfg.front and tr.s_hi + cfg.margin_long > -cfg.rear:
            # ★ もう並んでいる相手。横の余裕を今の間隔まで縮める（今より近づかなければよい）。
            #   縮めないと、余裕の内側に並んだ時点で全候補が初手から重なり「通れない」になる
            gap0 = max(tr.d_lo - (d_start + cfg.half_width), (d_start - cfg.half_width) - tr.d_hi)
            if gap0 >= 0.0:
                m_lat = min(m_lat, max(gap0 - 0.01, 0.0))
        s_lo, s_hi, ml = tr.s_lo, tr.s_hi, cfg.margin_long
        if motion is not None and motion[j] is not None:
            s_lo = _opp_rear(motion[j], t)
            s_hi = s_lo + (tr.s_hi - tr.s_lo)
            if keep is not None and keep.any():
                ml = np.where(keep, 0.0, ml)[:, None]
                m_lat = np.where(keep, 0.5 * m_lat, m_lat)[:, None]
        s_ov = (car_hi > s_lo - ml) & (car_lo < s_hi + ml)
        # 車体（長方形）の横の端は経路に沿って直線（傾き d'）。相手と前後で重なる区間 [s1, s2] の両端で測る。
        # ★以前は車体全体を前端·|d'| だけ横へ太らせていて、抜けた直後に線へ戻り始める（前端はもう相手の先に居る）
        #   だけで「当たる」と判定し、コーナーの途中の障害物を内側で抜ける形が全部落ちた（自宅コース、2026-12-11）
        e1 = (np.maximum(car_lo, s_lo - ml) - x[None, :]) * dd
        e2 = (np.minimum(car_hi, s_hi + ml) - x[None, :]) * dd
        lat = np.maximum(tr.d_lo - m_lat - (d_up + hw + np.maximum(e1, e2)),
                         (d_dn - hw + np.minimum(e1, e2)) - (tr.d_hi + m_lat))
        gap = np.minimum(gap, np.where(s_ov, lat, np.inf).min(axis=1))
        h = (s_ov & (lat < 0.0)).any(axis=1)
        first = np.where(h & (first < 0), j, first)
        hit |= h
    return hit, first, gap


def _motion(s_lo: float, r: float, s_g: np.ndarray, v_g: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """相手が経路の速度の r 倍で線に沿って進むとしたときの、後ろの端の (時刻, 位置) の表（`_opp_rear` で引く）。
    表の先は最後の速さのまま進む。"""
    vv = np.maximum(r * v_g, 0.05)
    tau = np.concatenate([[0.0], np.cumsum(np.diff(s_g) * 2.0 / (vv[:-1] + vv[1:]))])
    tau = tau - np.interp(s_lo, s_g, tau)
    return np.append(tau, tau[-1] + 100.0 / vv[-1]), np.append(s_g, s_g[-1] + 100.0)


def _opp_rear(mo: tuple[np.ndarray, np.ndarray], t):
    """`_motion` の表から、時刻 `t` での相手の後ろの端の位置。"""
    return np.interp(t, mo[0], mo[1])


def eval_cand(cands: np.ndarray, x, kr, v_cap, a_lat, ds, room_l, room_r, v_now, tracks, cfg: OvertakeConfig,
              d_start: float, lon: _Long | None = None, keep_last: bool = False, knots: list | None = None,
              room_fine: tuple | None = None, motion: list | None = None, keep_side: float = 0.0,
              v_run: np.ndarray | None = None):
    """候補 (C, 8) をまとめて評価する。`knots[i]` があればその行は QP の形（`Cand.knots`）で、道幅は `room_fine`
    （経路の点ごとの `(x, 左, 右)`。格子の道幅は点の前後の最小で狭い）で確かめる。戻り値 `(使えるか, 時間のコスト, 当たる最初の障害物, 落ちた理由, 横の間隔)`。

    `keep_last` なら最後の候補（乗っている計画を続けるもの）の道幅・曲率の確かめに `_KEEP_ROOM_TOL`・`_KEEP_KAPPA_TOL`
    だけ許す（一度確かめて乗った形を、格子のずれによる標本化の差で落とさない）。"""
    d, dd, ddd = _shapes(cands, knots, x)
    one = 1.0 - kr[None, :] * d
    kap_c = kr[None, :] / np.maximum(one, 0.2) + ddd
    # 道幅: 出発点が `room` の外に居るなら、最初の 1m は出発点の横ずれまで許す（戻っていく途中）
    fade = np.clip(1.0 - x / 1.0, 0.0, 1.0)
    lim_l = np.maximum(room_l, max(d_start, 0.0) * fade + 0.005)
    lim_r = np.maximum(room_r, max(-d_start, 0.0) * fade + 0.005)
    tol = np.zeros((len(cands), 1))
    if keep_last:
        tol[-1] = _KEEP_ROOM_TOL
    in_room = ((d <= lim_l[None, :] + tol) & (-d <= lim_r[None, :] + tol)).all(axis=1)
    if knots is not None and room_fine is not None:
        xf, rlf, rrf = room_fine
        fade_f = np.clip(1.0 - xf / 1.0, 0.0, 1.0)
        lf = np.maximum(rlf, max(d_start, 0.0) * fade_f + 0.005)
        rf = np.maximum(rrf, max(-d_start, 0.0) * fade_f + 0.005)
        for i, kn in enumerate(knots):
            if kn is not None:
                df = _spline_eval(kn, xf)[0]
                in_room[i] = bool(((df <= lf + tol[i]) & (-df <= rf + tol[i])).all())
    k_tol = 1.0 + tol / max(_KEEP_ROOM_TOL, 1e-9) * _KEEP_KAPPA_TOL
    # Frenet の曲率は近似なので（直交座標で測ると数 % 大きい）、限界の 95% までにする。元の線がすでに限界を超えている所
    # （道幅が足りず半径を開けられないヘアピン）は、線へ戻る候補だけ元の曲率に `_KAPPA_SLACK` まで上乗せしてよい
    # （+0.001 しか許さないと、そこでは少しでも横へずれた候補がすべて落ち、他車の後ろを 1 周近く付いて回った）
    slack = np.where(cands[:, 4] == 0.0, _KAPPA_SLACK, 0.0)[:, None]

    def _k_ok(kap, k_ref, rows):
        over = np.abs(k_ref)[None, :] > 0.95 * cfg.kappa_max
        lim = np.where(over, np.maximum(0.95 * cfg.kappa_max, np.abs(k_ref)[None, :] + slack[rows] * cfg.kappa_max),
                       0.95 * cfg.kappa_max)
        return (np.abs(kap) <= lim * k_tol[rows]).all(axis=1)

    k_ok = _k_ok(kap_c, kr, slice(None)) & (one > 0.2).all(axis=1)
    # 格子の点の間（中点）でも曲率を確かめる。★点だけで見ると、毎周期の格子のずれで同じ候補の曲率が限界の前後を
    #   行き来し、乗っている計画が落ちて別の候補へ入れ替わった
    g0 = np.nonzero(k_ok & in_room)[0]
    if g0.size:
        xm = 0.5 * (x[:-1] + x[1:])
        km = 0.5 * (kr[:-1] + kr[1:])
        dm_, _, dddm = _shapes(cands[g0], [knots[i] for i in g0] if knots is not None else None, xm)
        k_ok[g0] = _k_ok(km[None, :] / np.maximum(1.0 - km[None, :] * dm_, 0.2) + dddm, km, g0)
    # 速度・当たり判定は、道幅と曲率を満たす候補と、線へ戻る候補（前の相手 `lead` を出すのに使う）だけで計算する
    C = len(cands)
    geo = in_room & k_ok
    sub = np.nonzero(geo | (cands[:, 4] == 0.0))[0]
    ok = np.zeros(C, dtype=bool)
    cost = np.full(C, np.inf)
    first = np.full(C, -1)
    gap = np.full(C, -np.inf)
    v_ok = np.zeros(C, dtype=bool)
    hit = np.zeros(C, dtype=bool)
    if sub.size:
        dsc = _path_ds(ds, kr, d[sub], dd[sub])
        # 当たりの時刻・減速できるかは実際に走る速度（`v_run`。一時経路の速度は曲率と摩擦で付く）で、順位付けの時間は
        # 線の速度 `v_cap` で抑えた速度で出す（抑えないと、外側の緩い曲がりが線より速く見え、障害物が見えるたびに
        # 線を外れる）。★線の速度で抑えたまま時刻を出すと、外側を回って抜く候補は実際より遅く見え、長いカーブの外から
        # 抜ける相手を「抜き切れない」と落とした（toyota2 の他車 0.7 倍）
        v, vk = _speeds(kap_c[sub], v_cap if v_run is None else v_run, a_lat, dsc, v_now, cfg, lon)
        t = np.concatenate([np.zeros((sub.size, 1)), np.cumsum(2.0 * dsc / (v[:, :-1] + v[:, 1:]), axis=1)], axis=1)
        vc = v if v_run is None else np.minimum(v, v_cap[None, :])
        tc = np.concatenate([np.zeros((sub.size, 1)), np.cumsum(2.0 * dsc / (vc[:, :-1] + vc[:, 1:]), axis=1)],
                            axis=1)
        # 乗っている計画を続ける候補（`keep_last`）は、動く相手との余裕を緩めて確かめ、窓の中で戻り切らなくてもよい
        # （一度横へ出たら抜き切る。選ぶ候補は「ぎりぎり通れる」形なので、同じ基準で確かめ直すと予測が少し揺れる
        # だけで落ち、「避ける」と「付いていく」が周期ごとに入れ替わって横に並んだまま速さが揃い、抜けないうえに
        # カーブで当てられた。toyota2 の他車 0.65 倍）
        #   `keep_side`（もう横へ出ている側）へ出る候補も同じに扱う（横ずれを保つ区間を前へ延ばして抜き切れる。
        #   続ける候補だけを緩めると、計画より遅れたときに戻る所が相手の横に来て、線へ戻る逃げ道で当てられた）
        keep = (np.sign(cands[sub, 4]) == keep_side) if keep_side else np.zeros(sub.size, dtype=bool)
        if keep_last and sub.size and sub[-1] == len(cands) - 1:
            keep[-1] = True
        h, f1, g1 = _collide(x, d[sub], dd[sub], tracks, cfg, d_start, t, motion, keep)
        if knots is not None:
            # QP の形は細かい点で確かめる（`_QP_COLLIDE_STEP`）
            xf = np.arange(0.0, float(x[-1]) + 1e-9, _QP_COLLIDE_STEP)
            for j, i in enumerate(sub):
                if knots[i] is not None:
                    df, ddf, _ = _spline_eval(knots[i], xf)
                    hh, ff, gg = _collide(xf, df[None, :], ddf[None, :], tracks, cfg, d_start,
                                          np.interp(xf, x, t[j])[None, :], motion, keep[j:j + 1])
                    h[j], f1[j], g1[j] = hh[0], ff[0], gg[0]
        # 窓の終わりより先まで続く相手の横で、線へ戻り切らずに窓が終わる候補は「抜き切れない」（当たる扱い）。
        # ★車体の角の張り出しを車体全体に掛けていた頃は、戻り始めの角がたまたま当たって落ちていた
        #   動く相手は自車が窓の終わりに着く時刻での位置で見る
        far = np.full(sub.size, -1)
        for j, tr in enumerate(tracks):
            lo = tr.s_lo if motion is None or motion[j] is None else _opp_rear(motion[j], t[:, -1])
            f = (lo < x[-1]) & (x[-1] < lo + (tr.s_hi - tr.s_lo) + cfg.margin_long)
            if motion is not None and motion[j] is not None:
                f = f & ~keep
            far = np.where(f & (far < 0), j, far)
        open_end = (far >= 0) & (np.abs(d[sub, -1]) > _ON_LINE_M)
        f1 = np.where(open_end & ~h, far, f1)
        h = h | open_end
        g = geo[sub]
        v_ok[sub], hit[sub], first[sub], gap[sub] = vk, h, f1, np.where(g, g1, -np.inf)
        ok[sub] = vk & ~h & g
        # 順位付けの時間: 線より長い道のりは損として数えるが、短い道のり（カーブの内側）は得にしない。★本当の道のりで
        #   比べると、速度の上限（`v_max`・見通し）で抑えた所では内側へずれる候補が線より速くなり、障害物が見えるたびに
        #   線を外れて内側を走った
        w = np.maximum(1.0, ds[None, :] / np.maximum(dsc, 1e-9))
        ds_ = d[sub]
        cost[sub] = ((np.diff(tc, axis=1) * w).sum(axis=1) + _END_COST * np.abs(ds_[:, -1])
                     + _LAT_COST * np.abs(ds_).max(axis=1))
    fails = {"道幅": int((~in_room).sum()), "曲率": int((~k_ok).sum()), "減速": int((geo & ~v_ok).sum()),
             "重なる": int(hit.sum())}
    return ok, cost, first, fails, gap


def _lengths(delta: float, v: float, kappa_budget: float, kappa_max: float) -> list[float]:
    """横に `delta` ずれる長さの候補 [m]（短い順）。

    最短は**車の限界の曲率**で決まる長さ（カーブの外へ出る向きなら元の曲率が減るので、
    `kappa_budget`＝限界から元の曲率を引いた残り、より短く入れる）。その上に `kappa_budget` で
    決まる長さとその倍、速さに合わせた長さ。使えるかは `eval_cand` が曲率で確かめる。
    """
    dl = max(abs(delta), 1e-3)
    l_phys = max(0.3, math.sqrt(5.77 * dl / max(0.95 * kappa_max, 1e-3)))
    l_bud = max(0.3, math.sqrt(5.77 * dl / max(kappa_budget, 1e-3)))
    ls = {round(l_phys, 2), round(l_bud, 2), round(1.5 * l_bud, 2), round(2.5 * l_bud, 2),
          round(max(l_bud, 0.8 * max(v, 0.5)), 2)}
    return sorted(ls)


def _along_u(o: Obstacle, nrm_k: np.ndarray) -> float:
    """障害物が経路に沿って進む速さ [m/s]（`plan` が使う唯一の速度。動かない物・逆へ進む物は 0）。

    カーブでは追跡の速度の向きが遅れるので（`_track` の ★）、前へ進んでいれば大きさを使う。"""
    if math.isfinite(o.sv) and o.moved:
        vx, vy = o.ex, o.ey
    elif o.speed >= MOVING_MIN_SPEED:
        vx, vy = o.vx, o.vy
    else:
        return 0.0
    sp = math.hypot(vx, vy)
    along = vx * nrm_k[1] - vy * nrm_k[0]  # 接線 = (n_y, −n_x)
    return sp if along > 0.5 * sp else max(along, 0.0)


def _stretch(tr: Track, v_line: float, H: float, cfg: OvertakeConfig) -> Track:
    """前を進む相手の箱を、自車が追いつくまでに相手が進むぶん伸ばす（`plan`）。返す箱は止まっている物として
    幾何だけで照らす（`eval_cand` の時刻つきの予測を通さないよう速度は 0）。

    ★ 追いつけない相手（r ≥ 1）も消さず、窓の外まで塞ぐ（＝付いていく。速さは相手に合わせるので遅くはならない）。
    消すと "clear" になり、カーブで減速した相手に追突した（sim.bench --mover、相手 0.65 倍）。

    並んでいる相手（中心が後ろ）は伸ばさない。★伸ばすと並んだまま横に居続け、(4.2, 2.9) の右カーブで自分の線を斜めに横切る
    相手に当てられる回数が増えた（相手 0.55 倍の 3 本で接触 2 → 4、2026-12-01）"""
    still = tr._replace(u=0.0, moving=False)
    if not tr.moving:
        return still
    # 車は自分の線を走り、その線は経路と同じではない（横へ寄ってくる）。横の動きは予測せず、上限 `w_grow_max` だけ太らせる。
    # ★抜いた後ろの相手にも掛ける（掛けないと、戻る途中で寄ってきた相手に当てられた。sim.bench --mover、相手 0.55 倍）
    still = still._replace(d_lo=tr.d_lo - cfg.w_grow_max, d_hi=tr.d_hi + cfg.w_grow_max)
    if 0.5 * (tr.s_lo + tr.s_hi) < 0.0:
        return still
    r = tr.u / max(v_line, 0.1)
    if r >= _R_MAX:
        return still._replace(s_hi=H + 10.0)
    k = 1.0 / (1.0 - r)
    return still._replace(s_lo=tr.s_lo * k if tr.s_lo > 0.0 else tr.s_lo, s_hi=tr.s_hi * k)


#: QP の解法の C 版（`nav/_native.c` の `qp_gi`）。`None` なら Python 版（テストが差し替えて両方を比べる）
_NATIVE = _NATIVE_LIB


def _qp_solve(P: np.ndarray, A: np.ndarray, lo: np.ndarray, hi: np.ndarray,
              q: np.ndarray) -> tuple[np.ndarray, float]:
    """min ½xᵀPx + qᵀx  s.t. lo ≤ Ax ≤ hi（lo = hi の行は等式）を解く。戻り値 (x, 制約の外れの最大)。
    制約が両立しないときは外れ = ∞。C 版（`qp_gi`）があればそれ、無ければ同じ手順の `_qp_solve_py`。"""
    if _NATIVE is None:
        return _qp_solve_py(P, A, lo, hi, q)
    n, m = P.shape[0], A.shape[0]
    x = np.zeros(n)
    P, A, lo, hi, q = _f64(P), _f64(A), _f64(lo), _f64(hi), _f64(q)
    viol = _NATIVE.qp_gi(n, m, _addr(P), _addr(q), _addr(A), _addr(lo), _addr(hi), _addr(x))
    return x, float(viol)


def _qp_solve_py(P: np.ndarray, A: np.ndarray, lo: np.ndarray, hi: np.ndarray,
                 q: np.ndarray) -> tuple[np.ndarray, float]:
    """Goldfarb–Idnani の双対の有効制約法（Goldfarb & Idnani 1983、quadprog の算法）。C の `qp_gi` と同じ手順。

    制約なしの最適 x = −P⁻¹q から始め、いちばん破っている制約（等式が先）を足し、双対の可行（乗数 ≥ 0）を保つよう
    要らない制約を外す。有限回で厳密な最適解に着き、足せない（主の向き z = 0 かつ外せる制約が無い）ときは制約が
    両立しない。J = L⁻ᵀQ（P = LLᵀ）と上三角 R を Givens 回転で更新する。行は大きさを 1 にそろえてから扱う。
    ★前は ADMM（OSQP の分割・ρ の適応・仕上げ）だった。自宅コース・他車の記録の問題のほぼ全部で反復の上限まで
    回り、Pi で 1 回 10〜55ms（C にしても 2〜4ms）。解の有無を 402 問中 77 問で誤り（解けるのを捨てた 73・制約を
    数 mm 破った解を採った 4）、制約を破るぶん目的関数も違っていた。こちらは LP の判定と全問一致・KKT 残差 1e-11。"""
    tol = 1e-9
    n, m = P.shape[0], A.shape[0]
    nrm = np.maximum(np.linalg.norm(A, axis=1), 1e-9)          # 行の大きさをそろえる（曲率の行は 1/h² の桁）
    A, lo, hi = A / nrm[:, None], lo / nrm, hi / nrm
    eq = hi - lo < 1e-9
    try:
        L = np.linalg.cholesky(P)
    except np.linalg.LinAlgError:
        return np.zeros(n), math.inf
    J = np.linalg.inv(L).T.copy()
    x = -np.linalg.solve(P, q)
    R = np.zeros((n, n))
    act: list[int] = []                                         # 効いている制約（k < m は下限、m + k は上限）
    u: list[float] = []                                         # その乗数
    isact = np.zeros(2 * m, bool)
    for _ in range(10 * (m + n) + 100):
        Ax = A @ x
        sp = 0.0
        todo = np.nonzero(eq & ~isact[:m])[0]
        if todo.size:                                           # 等式を先に足す
            p = int(todo[0])
            sp = float(Ax[p] - lo[p])
        else:                                                   # いちばん破っている不等式（同じなら行の若い方・下限が先）
            sl = np.where(eq | isact[:m], np.inf, Ax - lo)
            sh = np.where(eq | isact[m:], np.inf, hi - Ax)
            both = np.stack([sl, sh], axis=1).ravel()
            j = int(np.argmin(both))
            if both[j] >= -tol:                                 # 全部守れた = 最適
                return x, float(np.max(np.abs(Ax - np.clip(Ax, lo, hi)) * nrm))
            p = j // 2 + (m if j % 2 else 0)
        row = p if p < m else p - m
        sgn, b = (1.0, lo[row]) if p < m else (-1.0, -hi[row])
        if eq[row] and sp > 0.0:                                # 等式は破れの向きに合わせる
            sgn, b = -1.0, -lo[row]
        npv = sgn * A[row]
        up = 0.0
        while True:
            s = float(npv @ x - b)
            na = len(act)
            d = J.T @ npv
            z = J[:, na:] @ d[na:]                              # 主の向き
            r = np.zeros(na)                                    # 双対の向き r = R⁻¹d₁
            for i in range(na - 1, -1, -1):
                r[i] = (d[i] - R[i, i + 1:na] @ r[i + 1:]) / R[i, i]
            t1, kd = math.inf, -1                               # 外す制約までの歩幅（等式は外さない）
            for j in range(na):
                if not eq[act[j] % m] and r[j] > tol and u[j] / r[j] < t1:
                    t1, kd = u[j] / r[j], j
            zn, zz = float(z @ npv), float(z @ z)
            t2 = math.inf if (zz <= 1e-24 or zn <= 1e-14) else max(-s / zn, 0.0)   # p を満たすまでの歩幅
            t = min(t1, t2)
            if not math.isfinite(t):                            # 両立しない
                return x, math.inf
            if math.isfinite(t2):
                x = x + t * z
            for j in range(na):
                u[j] -= t * r[j]
            up += t
            if t2 <= t1:                                        # p を足す: d の na+1 番目より下を消す
                for j in range(n - 1, na, -1):
                    if d[j] == 0.0:
                        continue
                    h = math.hypot(d[j - 1], d[j])
                    c, sn = d[j - 1] / h, d[j] / h
                    d[j - 1], d[j] = h, 0.0
                    a, bb = J[:, j - 1].copy(), J[:, j].copy()
                    J[:, j - 1], J[:, j] = c * a + sn * bb, -sn * a + c * bb
                R[:na + 1, na] = d[:na + 1]
                act.append(p)
                u.append(up)
                isact[p] = True
                break
            isact[act[kd]] = False                              # kd を外す: R を詰め、上三角へ戻す
            del act[kd], u[kd]
            R[:, kd:na - 1] = R[:, kd + 1:na]
            R[:, na - 1] = 0.0
            na -= 1
            for j in range(kd, na):
                a, bb = R[j, j], R[j + 1, j]
                if bb == 0.0:
                    continue
                h = math.hypot(a, bb)
                c, sn = a / h, bb / h
                ra, rb = R[j, j:na].copy(), R[j + 1, j:na].copy()
                R[j, j:na], R[j + 1, j:na] = c * ra + sn * rb, -sn * ra + c * rb
                R[j + 1, j] = 0.0
                a, bb = J[:, j].copy(), J[:, j + 1].copy()
                J[:, j], J[:, j + 1] = c * a + sn * bb, -sn * a + c * bb
    return x, math.inf


def _spline_basis(xs: np.ndarray, xe: np.ndarray):
    """`_spline` の形を、節点の値 `ys` と始点の傾き `s0` の線形式で表す行列。点 `xe`（節点の範囲の中）で
    d = V·ys + v·s0、d' = V1·ys + v1·s0、d'' = V2·ys + v2·s0。最後の組 `(Mm, ms)` は節点の2階微分。"""
    n = len(xs)
    h = np.diff(xs)
    A = np.zeros((n, n))
    A[0, 0], A[0, 1] = 2.0 * h[0], h[0]
    A[-1, -2], A[-1, -1] = h[-1], 2.0 * h[-1]
    i = np.arange(1, n - 1)
    A[i, i - 1], A[i, i], A[i, i + 1] = h[:-1], 2.0 * (h[:-1] + h[1:]), h[1:]
    B = np.zeros((n, n))
    bs = np.zeros(n)
    B[0, 0], B[0, 1], bs[0] = -6.0 / h[0], 6.0 / h[0], -6.0
    B[-1, -2], B[-1, -1] = 6.0 / h[-1], -6.0 / h[-1]
    B[i, i - 1], B[i, i], B[i, i + 1] = 6.0 / h[:-1], -6.0 / h[1:] - 6.0 / h[:-1], 6.0 / h[1:]
    Ainv = np.linalg.inv(A)
    Mm, ms = Ainv @ B, Ainv @ bs
    k = np.clip(np.searchsorted(xs, xe, side="right") - 1, 0, n - 2)
    hh = xs[k + 1] - xs[k]
    a = (xs[k + 1] - xe) / hh
    b = 1.0 - a
    r = np.arange(len(xe))
    E0 = np.zeros((len(xe), n))
    E1 = np.zeros((len(xe), n))
    E0[r, k], E0[r, k + 1] = a, b
    E1[r, k], E1[r, k + 1] = -1.0 / hh, 1.0 / hh
    ca, cb = (a ** 3 - a) * hh * hh / 6.0, (b ** 3 - b) * hh * hh / 6.0
    c1a, c1b = -(3.0 * a * a - 1.0) * hh / 6.0, (3.0 * b * b - 1.0) * hh / 6.0
    V = E0 + ca[:, None] * Mm[k] + cb[:, None] * Mm[k + 1]
    v = ca * ms[k] + cb * ms[k + 1]
    V1 = E1 + c1a[:, None] * Mm[k] + c1b[:, None] * Mm[k + 1]
    v1 = c1a * ms[k] + c1b * ms[k + 1]
    V2 = a[:, None] * Mm[k] + b[:, None] * Mm[k + 1]
    v2 = a * ms[k] + b * ms[k + 1]
    return (V, v), (V1, v1), (V2, v2), (Mm, ms)


def _qp_cands(xq: np.ndarray, xe: np.ndarray, kre: np.ndarray, hie: np.ndarray, loe: np.ndarray, start: tuple,
              tracks: list[Track], cfg: OvertakeConfig, s0: float) -> list[Cand]:
    """横ずれ `d(s)` を直接最適化した候補（左右の組み合わせごとに 1 本）。形は節点 `xq` の値で決まる3次スプライン
    （始点の傾き = 今の d'、終点で d = d' = d'' = 0）で、制約は経路の点 `xe` ごとにスプラインそのものに掛ける。

        min  w0·∫d² + w2·∫(d'')² + w3·∫(d''')²
        s.t. 道幅 `loe ≤ d ≤ hie`（前後の角 d + 前端·d'・d − 後端·d' も）、曲率 |κr/(1−κr·d) + d''| ≤ `_QP_KAPPA`·κmax（d の周りで線形化、`_QP_SQP` 回）、
             障害物の横（選んだ側へ。前後で重なる区間の両端で車体の横の端を測る — `_collide` と同じ）、始点 = 今の d

    確かめ（道幅・曲率・当たり・時間）は格子の候補と同じ `eval_cand` に任せる。"""
    K = len(xq)
    if K < 5 or len(xe) < 4:
        return []
    d0, d1, d2 = start
    # 障害物ごとに、車体（後端〜前端）が前後で重なる区間 [a, b] と、道幅の上で通れる側（行列を作る前に見る。
    # ★遅い相手の後ろに付いていく間は毎周期ここへ来るので、通れないと分かる場面では何も作らずに返す）
    ml = cfg.margin_long
    rel = []
    for tr in tracks:
        a, b = tr.s_lo - ml - cfg.front, tr.s_hi + ml + cfg.rear
        if b <= xe[0] or a >= xe[-1]:
            continue
        xo = np.unique(np.concatenate([xe[(xe >= a) & (xe <= b)], np.clip([a, b], xe[0], xe[-1])]))
        m_lat = cfg.margin_lat
        if tr.s_lo - ml < cfg.front and tr.s_hi + ml > -cfg.rear:     # もう並んでいる（`_collide` と同じ）
            gap0 = max(tr.d_lo - (d0 + cfg.half_width), (d0 - cfg.half_width) - tr.d_hi)
            if gap0 >= 0.0:
                m_lat = min(m_lat, max(gap0 - 0.01, 0.0))
        req = cfg.half_width + m_lat + _QP_OBS_IN
        jj = (xe >= xo[0]) & (xe <= xo[-1])
        sides_ok = [sd for sd in (+1, -1)
                    if not jj.any() or (float(hie[jj].min()) >= tr.d_hi + req if sd > 0
                                        else float(loe[jj].max()) <= tr.d_lo - req)]
        if b >= xq[-1] - 1e-6:
            # 窓の終わりより先まで続く物: 終点は線の上（d = 0）なので、通れるのは線のある側だけ。線の帯にかかって
            # いれば窓の中で抜き切れない。★ヘアピンの反対の枝に映った同じ障害物（横に 1m 以上離れた箱）まで
            # 「抜き切れない」と扱い、QP を解かずに返していた（自宅コース s=6.5）
            sides_ok = [sd for sd in sides_ok if (sd > 0 and tr.d_hi + req <= 0.0) or (sd < 0 and tr.d_lo - req >= 0.0)]
        if not sides_ok:
            return []                                           # どちら側も道幅が足りない
        rel.append((tr, xo, req, sides_ok))
    if not rel:
        return []
    (V, v), (V1, v1), (V2, v2), (Mm, ms) = _spline_basis(xq, xe)
    o0, o2 = v * d1, v2 * d1                                    # 始点の傾きのぶん（定数）
    w_e = np.gradient(xe)                                       # 積分の重み
    dx = np.diff(xe)
    D3 = np.diff(V2, axis=0) / dx[:, None]
    o3 = np.diff(o2) / dx
    w0, w2, w3 = _QP_W
    P = w0 * V.T @ (w_e[:, None] * V) + w2 * V2.T @ (w_e[:, None] * V2) + w3 * D3.T @ (dx[:, None] * D3)
    q = w0 * V.T @ (w_e * o0) + w2 * V2.T @ (w_e * o2) + w3 * D3.T @ (dx * o3)
    # 等式: 始点の値・終点の値・終点の2階微分
    Eq = np.zeros((3, K))
    Eq[0, 0], Eq[1, -1] = 1.0, 1.0
    Eq[2] = Mm[-1]
    eq_v = np.array([d0, 0.0, -ms[-1] * d1])
    # 障害物の行: 前後で重なる点ごとに、重なる区間の両端での車体の横の端（d の線形な式）
    obs_rows = []
    for tr, xo, req, sides_ok in rel:
        (Vo, vo), (Vo1, vo1), _, _ = _spline_basis(xq, xo)
        rows, offs = [], []
        for j, xp in enumerate(xo):
            for sj in (max(xp - cfg.rear, tr.s_lo - ml), min(xp + cfg.front, tr.s_hi + ml)):
                rows.append(Vo[j] + (sj - xp) * Vo1[j])
                offs.append((vo[j] + (sj - xp) * vo1[j]) * d1)
        obs_rows.append((tr, np.array(rows), np.array(offs), req, sides_ok))
    k_lim = np.where(np.abs(kre) > _QP_KAPPA * cfg.kappa_max, np.abs(kre), _QP_KAPPA * cfg.kappa_max)
    # 前後の角: 線に対する向きのずれ d' で、前の角は 前端·d'、後ろの角は −後端·d' だけ横へ出る。道幅 `room` は
    # 線と同じ向きに置いた車体外形で測ってあるので（`Slam2dRaceLine._avoid_room`）、向きのずれのぶんをここで同じ所の
    # 道幅で守る。★入れないと、QP の解は道幅の境目に張り付くので、車体外形の確かめ（`_overtake_ok`）で落ちた
    Vf, of = V + cfg.front * V1, o0 + cfg.front * v1 * d1
    Vr, orr = V - cfg.rear * V1, o0 - cfg.rear * v1 * d1
    big = 10.0                                                  # ±∞ の代わり（効かない側の境界）
    out: list[Cand] = []
    n_free = min(len(rel), _QP_MAX_TRACKS)
    for combo in range(1 << n_free):
        sides = [(+1 if (combo >> j) & 1 else -1) for j in range(n_free)]
        for tr, _xo, req, sides_ok in rel[n_free:]:             # 先の物は空いている側
            sides.append(sides_ok[0])
        if any(sd not in rel[j][3] for j, sd in enumerate(sides)):
            continue
        G, g_lo, g_hi = [], [], []
        for (tr, rows, offs, req, _ok), sd in zip(obs_rows, sides):
            G.append(rows)
            if sd > 0:
                g_lo.append(tr.d_hi + req - offs)
                g_hi.append(np.full(len(offs), big))
            else:
                g_lo.append(np.full(len(offs), -big))
                g_hi.append(tr.d_lo - req - offs)
        G, g_lo, g_hi = np.vstack(G), np.concatenate(g_lo), np.concatenate(g_hi)
        dbar = np.zeros(len(xe))
        ys = np.zeros(K)
        sol = None
        for _ in range(_QP_SQP):
            one = np.maximum(1.0 - kre * dbar, 0.2)
            a_k, b_k = kre / one, kre * kre / (one * one)
            # 曲率: a + b(d − d̄) + d'' を ±k_lim の中に（d = V·ys + o0、d'' = V2·ys + o2）
            C = V2 + b_k[:, None] * V
            c0 = a_k + b_k * (o0 - dbar) + o2
            A = np.vstack([V, Vf, Vr, C, G, Eq])
            lo = np.concatenate([loe - o0, loe - of, loe - orr, -k_lim - c0, g_lo, eq_v])
            hi = np.concatenate([hie - o0, hie - of, hie - orr, k_lim - c0, g_hi, eq_v])
            sol, viol = _qp_solve(P, A, lo, hi, q)
            if viol > _QP_VIOL:
                sol = None
                break
            ys = sol
            dbar = V @ ys + o0
        if sol is None:
            continue
        d = ys.copy()
        d[0], d[-1] = d0, 0.0
        kn = _spline(xq, d, d1)
        de = V @ d + o0
        j = int(np.argmax(np.abs(de)))
        nz = np.nonzero(np.abs(de) > 1e-3)[0]
        x_end = float(xe[min(nz[-1] + 1, len(xe) - 1)]) if nz.size else float(xq[1])
        x_pk = max(float(xe[j]), 0.05)
        out.append(Cand(s0, d0, d1, d2, float(de[j]), x_pk, x_pk, max(x_end - x_pk, 0.05), kn))
    return out


def plan(path: RaceLine, index: int, pose: tuple[float, float, float], v_now: float,
         v_base: np.ndarray, a_lat, room: tuple[np.ndarray, np.ndarray],
         obstacles: list[Obstacle], cfg: OvertakeConfig, *, prev: Cand | None = None,
         s_cum: np.ndarray | None = None, a_grip=None) -> OvertakeResult:
    """その瞬間の地図・障害物の位置と、相手が経路に沿って進む速さだけから、今の姿勢から先の一時経路を引く
    （閉じた経路だけ。モジュールの説明を参照）。通れる候補が無ければ "blocked"（`lead` = 線のままだと最初に当たる物。
    実際の位置と進む速さ）。"""
    n = len(path)
    if s_cum is None:
        seg = np.hypot(*np.diff(np.vstack([path.xy, path.xy[:1]]), axis=0).T)
        s_cum = np.concatenate([[0.0], np.cumsum(seg[:-1])])
    L = path.length
    v0 = max(v_now, 0.0)
    H = min(_H_MAX, max(_H_MIN, v0 * _H_T))
    nrm = normals(path.xy)
    along, d_act, d1_act = frenet_state(path, index, *pose)
    s_car = (float(s_cum[index]) + along) % L

    step_n = max(1, int(round((_STEP if v0 < 1.5 else _STEP_FAST) / max(L / n, 1e-3))))
    back = int(round(1.0 / max(L / n, 1e-3)))
    span = int(math.ceil(H / max(L / n, 1e-3))) + 2
    full = (index - back + np.arange(min(back + span + 1, n))) % n
    s_head = ((s_cum[full[0]] - s_car + 0.5 * L) % L) - 0.5 * L
    s_full = s_head + np.concatenate([[0.0], np.cumsum(np.diff(s_cum[full]) % L)])
    tracks = []                            # 実際の位置（付いていく相手・止まる相手として返す）
    for tr in frenet_tracks(path, full, s_full, nrm, obstacles):
        if 0.5 * (tr.s_lo + tr.s_hi) >= 0.0:
            tr = tr._replace(s_hi=max(tr.s_hi, tr.s_lo + cfg.opp_length))
        if tr.s_hi > -cfg.rear and tr.s_lo < H + 1.0:
            k = int(np.argmin(np.abs(s_full - 0.5 * (tr.s_lo + tr.s_hi))))
            u = _along_u(tr.src, nrm[full[k]])
            # 動く車かどうかは、一度動いた物（追跡の `moved`、付きっぱなし）か今速い物。★今の速さだけで分けると、ヘアピンで
            # 経路に沿った速さが 0.3m/s を割った車（実際は 1m/s 前後）が周期ごとに静止物へ落ち、時刻つきの判定・抜き切りが外れ、
            # その周期だけ動く車に QP を回していた（toyota2 の他車 0.65 倍・2 台、3m 以内の 0.2〜2.3% の周期）
            tracks.append(tr._replace(u=u, moving=bool(tr.src.moved) or u >= MOVING_MIN_SPEED))
    # 経路に沿って近い順に並べる。`_collide` の「当たる最初の障害物」は並びの先頭から数えるので、`lead`（付いていく・
    # 止まる相手）が線の上でいちばん近い物になる。★障害物は点の数の多い順に届く（`obstacles.detect`）ので、並べないと
    # 遠くの大きな物が `lead` になり、"blocked" のとき近い物の手前で減速しなかった（`Slam2dRaceLine._overtake_hit`）
    tracks.sort(key=lambda tr: tr.s_lo)

    start = (d_act, d1_act, 0.0)
    x_prev = None
    if prev is not None:
        x_prev = (s_car - prev.s0) % L
        if x_prev < 0.5 * L:
            dp, d1p, d2p = prev.at(x_prev)
            if abs(dp - d_act) < _ON_PLAN_M:
                start = (dp, d1p, d2p)
            else:
                x_prev = None
        else:
            x_prev = None
    if not tracks and abs(start[0]) < _ON_LINE_M:
        return OvertakeResult("clear", None, None, [], None, 0, "")
    if x_prev is None and abs(math.atan(d1_act)) >= PSI_MAX - 1e-9:
        if not tracks:
            return OvertakeResult("clear", None, None, [], None, 0, "")
        return OvertakeResult("blocked", None, None, [], None, 0,
                              f"向きのずれが {math.degrees(PSI_MAX):.0f}° を超え、避ける経路を作れない")

    sel = (index + np.arange(0, span, step_n)) % n
    x = ((s_cum[sel] - s_car) % L)
    keep_x = x <= H + 1e-6
    x, sel = x[keep_x], sel[keep_x]
    if len(x) < 4:
        return OvertakeResult("clear", None, None, [], None, 0, "")
    ds = np.maximum(np.diff(x), 1e-3)
    kr = path.kappa[sel] if len(path.kappa) == n else curvature(path.xy, True)[sel]
    v_cap = np.asarray(v_base, dtype=float)[sel]
    al = np.broadcast_to(np.asarray(a_lat, dtype=float), (n,))[sel] if np.ndim(a_lat) else \
        np.full(len(sel), float(a_lat))
    # 実際に走る速度の上限（`eval_cand` の `v_run`）: 線の速度が線の曲率で決まる所（`_avoid_timed` と同じく曲率と
    # 摩擦だけで付く）は抑えず、それより低く抑えている所（見通し・最高速度・止まる手前）は線の速度
    with np.errstate(divide="ignore"):
        v_kap = np.sqrt(al / np.maximum(np.abs(kr), 1e-6))
    v_run = np.where(v_cap < 0.97 * v_kap, v_cap, float(np.max(v_base)))
    fine = (sel[:, None] + np.arange(-step_n, step_n + 1)[None, :]) % n
    room_l, room_r = room[0][fine].min(axis=1), room[1][fine].min(axis=1)
    if a_grip is None:
        grip = al
    elif np.ndim(a_grip):
        grip = np.asarray(a_grip, dtype=float)[sel]
    else:
        grip = np.full(len(sel), float(a_grip))
    lon = _Long(np.maximum(grip, al), cfg.a_accel, cfg.a_brake, cfg.env)

    # 車間の変化率だけを使う: 前を進む相手は、自車が追いつくまでに進むぶん先へ伸ばした箱にする（時間の軸を持たずに、
    # 「抜き切れるか」を道幅と照らす）。相手は経路の速度の r 倍で走るとし（r = 相手の速さ ÷ 相手の居る所の経路の速度）、
    # 自車は経路の速度で走るとすると、自車が経路の s に来たとき相手が重なるのは s ∈ [s_lo, s_hi]/(1−r)。
    # ★自車の窓の平均の速さで比を取ると、真後ろを低速で付いていくときも「加速して抜ける」と見て横へ出ては
    #   諦めるのを繰り返し、ヘアピンの出口で横に出たまま行き場を失った（sim.bench --mover、相手 0.4 倍）
    v_line = np.asarray(v_base, dtype=float)
    hit_tracks = []
    # 当たりの確かめ（`eval_cand`）では、動く相手は伸ばした箱ではなく「今の速さ比 r のまま自分の線を進む」として、
    # 自車がそこへ着く時刻の位置で照らす（`_motion`）。伸ばした箱は候補の形を作る（格子・QP）のにだけ使う。
    # ★伸ばした箱は自車が経路の速度で走るとした近似で、並んだままカーブで減速する間に相手が追いつく形を表せず、
    #   通れるかの判定が周期ごとに入れ替わって並んだまま減速し、内側へ寄る相手に当てられた（toyota2 の他車 0.65 倍）
    #   r ≥ `_R_MAX` で前に居る相手は今まで通り窓の外まで塞ぐ（付いていく）
    eval_tracks, motion = [], []
    for tr in tracks:
        k = int(np.argmin(np.abs(s_full - max(tr.s_lo, 0.0))))
        vl = float(v_line[full[k]])
        st = _stretch(tr, vl, H, cfg)
        hit_tracks.append(st)
        r = tr.u / max(vl, 0.1)
        if tr.moving and not (0.5 * (tr.s_lo + tr.s_hi) >= 0.0 and r >= _R_MAX):
            eval_tracks.append(st._replace(s_lo=tr.s_lo, s_hi=tr.s_hi))
            motion.append(_motion(tr.s_lo, r, s_full, v_line[full]))
        else:
            eval_tracks.append(st)
            motion.append(None)

    d0, d1, d2 = start
    k_budget = max(0.3 * cfg.kappa_max, cfg.kappa_max - float(np.abs(kr).max()))
    k_budget = min(k_budget, max(0.5, float(al.min()) / max(v0, 0.5) ** 2))
    rows: list[tuple] = []
    for L1 in _lengths(d0, v0, k_budget, cfg.kappa_max):           # 経路へ戻る（＝経路のまま）
        rows.append((s_car, d0, d1, d2, 0.0, L1, L1, 1.0))
    s_first = max(0.0, min(tr.s_lo for tr in hit_tracks)) if hit_tracks else 0.0
    seen: list[float] = []
    for tr in hit_tracks:
        for side in (+1, -1):
            base = tr.d_hi if side > 0 else tr.d_lo
            for e in (0.0, 0.08):
                dT = base + side * (cfg.half_width + cfg.margin_lat + 0.01 + e)
                if any(abs(dT - q) < 0.01 for q in seen):
                    continue
                seen.append(dT)
                L3s = _lengths(dT, v0, k_budget, cfg.kappa_max)[2:4]
                for L1 in _lengths(dT - d0, v0, k_budget, cfg.kappa_max)[:5]:
                    a = max(L1, s_first)
                    # 窓の中で戻る候補だけ（戻らない候補は「抜き切れるか」を確かめていない。★入れていると、ヘアピンの
                    # 出口で真後ろから横へ出て、窓の外の壁へ寄った — sim.bench --mover、相手 0.4 倍）
                    S2s = [a + k * _S2_STEP for k in range(int(max(H - a, 0.0) / _S2_STEP) + 1)]
                    for S2 in S2s:
                        for L3 in L3s:
                            rows.append((s_car, d0, d1, d2, dT, L1, S2, L3))
    # 前の計画をそのまま続ける候補（同じ多項式になる）。左右のばたつきを抑える
    n_before = len(rows)
    knots: list = [None] * len(rows)
    if prev is not None and x_prev is not None:
        L1r = prev.L1 - x_prev
        if prev.knots is not None:
            # QP の形は節点ごと前へずらす（同じスプラインになる）
            if prev.S2 + prev.L3 - x_prev > 0.05:
                xs, ys, M, sl0 = prev.knots
                rows.append((s_car, d0, d1, d2, prev.dT, max(L1r, 0.05), max(L1r, 0.05),
                             max(prev.S2 + prev.L3 - x_prev - max(L1r, 0.05), 0.05)))
                knots.append((xs - x_prev, ys, M, sl0))
        elif L1r > 0.05:
            rows.append((s_car, d0, d1, d2, prev.dT, L1r, prev.S2 - x_prev, prev.L3))
        elif prev.S2 - x_prev > 0.0:
            rows.append((s_car, d0, d1, d2, prev.dT, 0.05, prev.S2 - x_prev, prev.L3))
        elif prev.S2 + prev.L3 - x_prev > 0.05:
            L1r = prev.S2 + prev.L3 - x_prev
            rows.append((s_car, d0, d1, d2, 0.0, L1r, L1r, 1.0))
        knots += [None] * (len(rows) - len(knots))
    kept_row = len(rows) > n_before
    # もう横へ出ている側（乗っている計画と同じ側に、線から `_ON_LINE_M` より出ている）
    keep_side = 0.0
    if prev is not None and x_prev is not None and abs(prev.dT) > 1e-3 and d0 * prev.dT > 0.0 \
            and abs(d0) > _ON_LINE_M:
        keep_side = math.copysign(1.0, prev.dT)
    kept_i = len(rows) - 1 if kept_row else -1
    cands = np.array(rows, dtype=float)
    kn_arg = knots if any(k is not None for k in knots) else None
    in_win = (s_full >= 0.0) & (s_full <= float(x[-1]))
    room_fine = (s_full[in_win], room[0][full][in_win], room[1][full][in_win])
    ok, cost, first, fails, gap = eval_cand(cands, x, kr, v_cap, al, ds, room_l, room_r, v0, eval_tracks, cfg, d0,
                                            lon=lon, keep_last=kept_row, knots=kn_arg, room_fine=room_fine,
                                            motion=motion, keep_side=keep_side, v_run=v_run)
    line = cands[:, 4] == 0.0
    # 格子に通れる候補が無いときだけ QP の候補を足す（`_qp_cands`）。普段の周期の計算は今までと同じ
    # （★毎周期回すと、障害物 2 つで 1 回 16ms になった。Pi ではその数倍）
    # QP の制約には止まっている物だけを入れる（動く車は候補の確かめ `eval_cand` の時刻つきの判定だけで見る）。
    # ★QP の形は箱と余裕のぎりぎりを通り、抜いたらすぐ線へ戻る。動く車の伸ばした箱を制約に入れると、toyota2 の他車
    # 0.65〜0.7 倍・2 台で並んでいる間・戻る途中に 4 本中 3 本で接触した（最小距離 9〜13cm 対 19〜37cm）。
    # 以前は動く車が窓に居るだけで止まっている物にも QP を回さなかった
    qp_tracks = [st for st, tr in zip(hit_tracks, tracks) if not tr.moving]
    if qp_tracks and not ok.any():
        qc = _qp_cands(*_qp_grid(x, s_full, full, path, room, d0), (d0, d1, d2), qp_tracks, cfg, s_car)
        if qc:
            q_rows = np.array([c[:8] for c in qc], dtype=float)
            q_kn = [c.knots for c in qc]
            ok2, cost2, first2, fails2, gap2 = eval_cand(q_rows, x, kr, v_cap, al, ds, room_l, room_r, v0,
                                                         eval_tracks, cfg, d0, lon=lon, knots=q_kn,
                                                         room_fine=room_fine, motion=motion, v_run=v_run)
            cands = np.vstack([cands, q_rows])
            knots += q_kn
            ok, cost = np.concatenate([ok, ok2]), np.concatenate([cost, cost2])
            first, gap = np.concatenate([first, first2]), np.concatenate([gap, gap2])
            fails = {k: v + fails2.get(k, 0) for k, v in fails.items()}
            line = cands[:, 4] == 0.0
    if abs(d0) < _ON_LINE_M and (ok & line).any():
        best = int(np.argmin(np.where(ok, cost, np.inf)))
        if line[best]:
            return OvertakeResult("clear", None, None, [], None, len(cands), "")
    if prev is not None:
        side_prev = math.copysign(1.0, prev.dT) if abs(prev.dT) > 1e-3 else 0.0
        side = np.sign(cands[:, 4])
        cost = cost + np.where((side != 0) & (side_prev != 0) & (side != side_prev), _SWITCH_COST, 0.0)
        if kept_row:
            cost[kept_i] -= _KEEP_BONUS
            # 動く相手を抜こうと横へ出ている間は、続ける候補が通れる限りそれを続ける（乗り換えは落ちたときだけ）。
            # ★時間の差だけで選び直すと、横ずれ・長さの違う候補へ周期ごとに乗り換え、そのたびの横の動きで速度が落ち
            #   （外側を線 2.7〜3.5m/s のところ 2.1〜2.6m/s）、出る側まで入れ替わって抜き切れなかった（toyota2 の他車 0.7 倍）
            if keep_side and ok[kept_i] and any(m is not None for m in motion):
                cost[kept_i] = float(np.min(cost)) - 1.0
    hit_line = first[line]
    lead = tracks[int(hit_line[hit_line >= 0][0])] if (hit_line >= 0).any() else None

    def _cand(i: int) -> Cand:
        return Cand(*cands[i], knots=knots[i])

    if not ok.any():
        k = int(np.argmax(gap))
        ranked = [_cand(k)] if np.isfinite(gap[k]) or gap[k] == np.inf else []
        return OvertakeResult("blocked", None, ranked[0] if ranked else None, ranked, lead, len(cands),
                              f"候補 {len(cands)} 本すべて不可（"
                              + "・".join(f"{k}{v}" for k, v in fails.items() if v) + "）")
    order = np.argsort(np.where(ok, cost, np.inf))
    top = [int(i) for i in order[:min(6, int(ok.sum()))]]
    kept = kept_row and int(order[0]) == kept_i
    return OvertakeResult("avoid", None, _cand(top[0]), [_cand(i) for i in top], lead, len(cands), "", kept)


def _qp_grid(x: np.ndarray, s_full: np.ndarray, full: np.ndarray, path: RaceLine, room: tuple, d0: float):
    """QP の節点（車の位置から格子の最後の点まで等間隔）と、制約を掛ける経路の点（車より先・節点の範囲の中）での
    元の曲率・道幅の上下（`_qp_cands` の引数）。出発点が道幅の外なら、最初の 1m は出発点まで許す（`eval_cand` と同じ）。"""
    n = len(path)
    x_end = float(x[-1])
    K = max(5, int(round(x_end / _QP_STEP)) + 1)
    xq = np.linspace(0.0, x_end, K)
    m = (s_full > 1e-6) & (s_full < x_end - 1e-6)
    xe = s_full[m]
    kf = path.kappa[full] if len(path.kappa) == n else curvature(path.xy, True)[full]
    fade = np.clip(1.0 - xe, 0.0, 1.0)
    rl_all, rr_all = room[0][full] - _QP_ROOM_IN, room[1][full] - _QP_ROOM_IN

    def _lim(xc):
        # 下限は線の上（0）。確かめは 0.005 まで許すので、解が境目に張り付いても落ちない
        return (np.maximum(np.interp(xc, s_full, rl_all), max(d0, 0.0) * fade),
                -np.maximum(np.interp(xc, s_full, rr_all), max(-d0, 0.0) * fade))

    hi, lo = _lim(xe)
    return xq, xe, kf[m], hi, lo


def build(path: RaceLine, index: int, cand: Cand, s_cum: np.ndarray, obstacle: Obstacle | None,
          clearance: float = math.inf) -> AvoidPlan:
    """候補を経路の点へ当てはめた一時経路（点の数と添字は元の経路と同じ）。"""
    n = len(path)
    L = path.length
    nrm = normals(path.xy)
    s_end = cand.L1 if cand.dT == 0.0 else cand.S2 + cand.L3
    s_end = min(s_end, 0.9 * L)
    back = 10
    span = int(math.ceil(s_end / max(L / n, 1e-3))) + 2
    idx = (index - back + np.arange(back + span)) % n
    # 車からの弧長。先頭（車の後ろ）だけ ±L/2 で決め、あとは点の間の長さを足していく（`plan` の `s_full` と同じ）。
    # ★全部を ±L/2 で折り返していた頃は、周長の半分より先まで続く候補（QP の候補は終わりの小さな残りのぶん長い）で
    #   先の点を車の後ろと取り違え、そこで経路が折れて曲率の確かめで落ちた（周 15m の自宅コースで障害物の手前で
    #   "blocked" になり、止まり切れずに当たった）
    x = ((s_cum[idx[0]] - cand.s0 + 0.5 * L) % L - 0.5 * L
         + np.concatenate([[0.0], np.cumsum(np.diff(s_cum[idx]) % L)]))
    d, _, _ = _shapes(np.array([cand[:8]], dtype=float), [cand.knots], np.maximum(x, 0.0))
    d = d[0]
    # ★ 車の後ろは今の向き（d'）のまま `BACK_TANGENT_M` だけ延ばす（その先は一定）。後ろを一定の d0 にすると、向きが
    #   線とずれている間（横へ出る・戻る途中）は車の位置で経路が折れ、曲率の確かめ（`_overtake_ok`）がその折れ目で
    #   落ちて「仕掛けては blocked」を繰り返した（sim.bench --mover の記録を同じ入力で解き直すと、選んだ候補が
    #   車の位置の曲率で落ちたのは |d'| 中央 0.4 の 31/213 回。延ばすと 7 回）
    back_x = x < 0.0
    d[back_x] = cand.d0 + cand.d1 * np.maximum(x[back_x], -BACK_TANGENT_M)
    xy = path.xy.copy()
    xy[idx] += nrm[idx] * d[:, None]
    rl = RaceLine(xy=xy, v=path.v.copy(), kappa=curvature(xy, True), length=path.length, closed=True)
    # 窓は車の位置から先（後ろの点もずらすが、確かめ・戻ったかの判定には使わない。速度も車の位置から先だけで付ける
    # — `Slam2dRaceLine._avoid_timed`）
    keep = np.abs(d[back:]) > 1e-4
    ahead = idx[back:]
    win = ahead[keep] if keep.any() else ahead[:1]
    return AvoidPlan(rl, win, float(cand.dT if cand.dT != 0.0 else cand.d0), obstacle, clearance)

