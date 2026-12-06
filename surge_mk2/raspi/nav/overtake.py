"""障害物・他車を避けて追い抜く一時経路（Frenet 格子、時間の軸を持たない静的な部分経路）。

毎周期（点群 10Hz）、今の姿勢から、レーシングラインに対する横ずれ `d(s)` の候補をまとめて作り、
**その瞬間の地図の道幅（`room`）と障害物の位置**とだけ幾何で照らして、通れるもののうち窓を抜ける時間が
いちばん短いものを選ぶ（Werling ら 2010 の Frenet 格子）。

    d(s) = 5次多項式  今の状態 (d0, d0', d0'') → (dT, 0, 0)        0 ≤ s < L1   （入る）
         = dT                                                     L1 ≤ s < S2  （並ぶ）
         = dT · (1 − smoothstep((s − S2) / L3))                   S2 ≤ s       （戻る）

障害物は Frenet 上の矩形（経路に沿った範囲 × 横の範囲）。LiDAR に見えるのは手前の面だけなので、前の物は奥へ
`opp_length` の見えない厚みを足す。**速度は、相手が経路に沿って進む速さ u だけを使う**（車間の変化率。予測・相手の線や
速さの学習は持たない — 2026-12-01 の作り替え、`docs/archive/review_2026-12-01_slam2d.md` §5）:

- 前を進む相手の箱は、自車が追いつくまでに相手が進むぶん `[s_lo, s_hi]/(1−r)` へ伸ばす（r = u ÷ 相手の居る所の経路の
  速度。自車も相手も経路の速度に比例して走るとしたときに重なる区間）。戻る候補は窓の中で戻るものだけなので、
  **窓の中で抜き切れない追い抜きは始めない**。r ≥ `_R_MAX` は窓の外まで塞ぐ（付いていく）
- 動く車は自分の線を走り横へ寄ってくるので、箱を横に `w_grow_max` 太らせる（予測はしない）
- 塞がれたら "blocked" と前の相手（`lead`）を返す。付いていく速さは呼び出し側の付いていく制御が決める
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import NamedTuple

import numpy as np

from .avoid import AvoidPlan
from .centerline import normals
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

    def at(self, x: float) -> tuple[float, float, float]:
        d, d1, d2 = _profile(np.array([x]), *(np.array([v]) for v in self[1:]))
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
            return np.interp(u, ENV_U, self.env[0])
        return self.a_accel * np.sqrt(np.maximum(1.0 - u * u, 0.0))

    def dec(self, v, kap, k=None):
        g = self.grip if k is None else self.grip[k]
        u = v * v * np.abs(kap) / np.maximum(g, 1e-6)
        if self.env is not None:
            return np.interp(u, ENV_U, self.env[1])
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
    for k in range(K - 2, -1, -1):
        a = lon.dec(v[:, k + 1], kap_c[:, k + 1], k + 1)
        v[:, k] = np.minimum(v[:, k], np.sqrt(v[:, k + 1] ** 2 + 2.0 * a * dsm[:, k]))
    ok = v[:, 0] >= v_now - 0.3
    v[:, 0] = np.minimum(v[:, 0], max(v_now, 0.0))
    for k in range(K - 1):
        a = lon.acc(v[:, k], kap_c[:, k], k)
        v[:, k + 1] = np.minimum(v[:, k + 1], np.sqrt(v[:, k] ** 2 + 2.0 * a * dsm[:, k]))
    return np.maximum(v, 0.05), ok


def _collide(x, d, dd, tracks: list[Track], cfg: OvertakeConfig, d_start: float):
    """候補ごとに当たる障害物があるか (C,)、当たる最初の障害物の番号 (C,)（無ければ -1）、前後で重なる間の横の間隔の
    最小 (C,)（余裕を引いた後。負 = 重なる。通れる候補が無いときに「いちばん離れていられる」候補を選ぶのに使う）。"""
    C = d.shape[0]
    hit = np.zeros(C, dtype=bool)
    first = np.full(C, -1)
    gap = np.full(C, np.inf)
    swing = cfg.half_width + cfg.front * np.abs(dd)              # 向きのずれで角が横へ出るぶん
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
        s_ov = (car_hi > tr.s_lo - cfg.margin_long) & (car_lo < tr.s_hi + cfg.margin_long)
        lat = np.maximum(tr.d_lo - m_lat - (d_up + swing), (d_dn - swing) - (tr.d_hi + m_lat))
        gap = np.minimum(gap, np.where(s_ov, lat, np.inf).min(axis=1))
        h = (s_ov & (lat < 0.0)).any(axis=1)
        first = np.where(h & (first < 0), j, first)
        hit |= h
    return hit, first, gap


def eval_cand(cands: np.ndarray, x, kr, v_cap, a_lat, ds, room_l, room_r, v_now, tracks, cfg: OvertakeConfig,
              d_start: float, lon: _Long | None = None, keep_last: bool = False):
    """候補 (C, 8) をまとめて評価する。戻り値 `(使えるか, 時間のコスト, 当たる最初の障害物, 落ちた理由, 横の間隔)`。

    `keep_last` なら最後の候補（乗っている計画を続けるもの）の道幅・曲率の確かめに `_KEEP_ROOM_TOL`・`_KEEP_KAPPA_TOL`
    だけ許す（一度確かめて乗った形を、格子のずれによる標本化の差で落とさない）。"""
    d, dd, ddd = _profile(x, *cands[:, 1:].T)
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
        dm_, _, dddm = _profile(xm, *cands[g0, 1:].T)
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
        v, vk = _speeds(kap_c[sub], v_cap, a_lat, dsc, v_now, cfg, lon)
        t = np.concatenate([np.zeros((sub.size, 1)), np.cumsum(2.0 * dsc / (v[:, :-1] + v[:, 1:]), axis=1)], axis=1)
        h, f1, g1 = _collide(x, d[sub], dd[sub], tracks, cfg, d_start)
        g = geo[sub]
        v_ok[sub], hit[sub], first[sub], gap[sub] = vk, h, f1, np.where(g, g1, -np.inf)
        ok[sub] = vk & ~h & g
        # 順位付けの時間: 線より長い道のりは損として数えるが、短い道のり（カーブの内側）は得にしない。★本当の道のりで
        #   比べると、速度の上限（`v_max`・見通し）で抑えた所では内側へずれる候補が線より速くなり、障害物が見えるたびに
        #   線を外れて内側を走った
        w = np.maximum(1.0, ds[None, :] / np.maximum(dsc, 1e-9))
        ds_ = d[sub]
        cost[sub] = ((np.diff(t, axis=1) * w).sum(axis=1) + _END_COST * np.abs(ds_[:, -1])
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
    if tr.u < MOVING_MIN_SPEED:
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
            tracks.append(tr._replace(u=u, moving=u >= MOVING_MIN_SPEED))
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
    for tr in tracks:
        k = int(np.argmin(np.abs(s_full - max(tr.s_lo, 0.0))))
        hit_tracks.append(_stretch(tr, float(v_line[full[k]]), H, cfg))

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
    if prev is not None and x_prev is not None:
        L1r = prev.L1 - x_prev
        if L1r > 0.05:
            rows.append((s_car, d0, d1, d2, prev.dT, L1r, prev.S2 - x_prev, prev.L3))
        elif prev.S2 - x_prev > 0.0:
            rows.append((s_car, d0, d1, d2, prev.dT, 0.05, prev.S2 - x_prev, prev.L3))
        elif prev.S2 + prev.L3 - x_prev > 0.05:
            L1r = prev.S2 + prev.L3 - x_prev
            rows.append((s_car, d0, d1, d2, 0.0, L1r, L1r, 1.0))
    kept_row = len(rows) > n_before
    cands = np.array(rows, dtype=float)
    ok, cost, first, fails, gap = eval_cand(cands, x, kr, v_cap, al, ds, room_l, room_r, v0, hit_tracks, cfg, d0,
                                            lon=lon, keep_last=kept_row)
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
            cost[-1] -= _KEEP_BONUS
    hit_line = first[line]
    lead = tracks[int(hit_line[hit_line >= 0][0])] if (hit_line >= 0).any() else None
    if not ok.any():
        k = int(np.argmax(gap))
        ranked = [Cand(*cands[k])] if np.isfinite(gap[k]) or gap[k] == np.inf else []
        return OvertakeResult("blocked", None, ranked[0] if ranked else None, ranked, lead, len(cands),
                              f"候補 {len(cands)} 本すべて不可（"
                              + "・".join(f"{k}{v}" for k, v in fails.items() if v) + "）")
    order = np.argsort(np.where(ok, cost, np.inf))
    top = [int(i) for i in order[:min(6, int(ok.sum()))]]
    kept = kept_row and int(order[0]) == len(rows) - 1
    return OvertakeResult("avoid", None, Cand(*cands[top[0]]), [Cand(*cands[i]) for i in top], lead,
                          len(cands), "", kept)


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
    x = (s_cum[idx] - cand.s0 + 0.5 * L) % L - 0.5 * L
    d, _, _ = _profile(np.maximum(x, 0.0), *(np.array([v]) for v in cand[1:]))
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

