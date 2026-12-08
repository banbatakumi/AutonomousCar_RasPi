"""Pure Pursuit — レーシングラインを追う。

`docs/system_overview.md` §7 の自転車モデル（**base_link = 後輪車軸の中心**）が
そのまま使える。Pure Pursuit の標準式が後輪基準で書かれているのが、
原点をそこに置いた理由のひとつ。

    δ = atan( 2·L·sin(η) / Ld )      L=ホイールベース, η=目標点への方位, Ld=前方注視距離

## lookahead は速度に比例させる

`Ld = k_v·v + Ld_min`。固定にすると、低速では大回りし、高速では蛇行が発散する
（§14「低速では動くのに、速度を上げた瞬間に蛇行が発散する」）。

## 遅延補償 — 「今どこか」ではなく「舵が効き始めるときどこか」

§14 の実測要求どおり、ステアリングは 50〜200ms 遅れ、UART 往復と Python の処理で
さらに 30〜50ms 乗る。合計 150ms は 3 m/s なら **45cm 先**。現在位置で目標点を
選ぶと、その 45cm ぶん常に手遅れの舵を切る。

**判断する場所を `t_delay` 秒後の予測位置へ進める。** 予測は今の速度と実舵角を
使った自転車モデルで、`config/vehicle.toml` の `[dynamics]` が既定値を与える。

## 速度は舵の注視点ではなく、すぐ先のプロファイルから読む（`speed_preview_s`）

舵の注視点（遅延予測 + `k·v + min`）の速度を指令すると、2m/s で約1.5m・0.75s 先の
速度を今出すことになり、**コーナーの手前で早く減速しすぎ、立ち上がりでは早く
踏みすぎる**。速度は遅延予測の位置から `v·speed_preview_s` だけ先の値にする
（速度ループの遅れを埋めるぶんだけ先を見る）。`None` なら従来どおり注視点の速度。

## 曲率フィードフォワード — 注視区間で平均した曲率を、足元の曲率に差し替える（`ff_gain`）

Pure Pursuit は「今の位置から注視点へ届く円弧」の曲率を出すので、経路の上に
**ぴったり乗っていても**、注視区間（3m/s で約1.6m）で平均した曲率で曲がる。
曲率が変わり続ける S 字では、これが**内側を切る定常的な偏り**になった（toyota2・
3m/s で ±15cm、横G を上げると衝突）。「車が経路の点 i に経路の向きで居たら
Pure Pursuit が出す曲率」`κ_ideal` を求め、その点の経路の曲率 `κ_path` との差を足す:

    κ = κ_pp + g·(κ_path − κ_ideal)

経路上にいれば `κ = κ_path`（偏りなし）で、ずれの修正は Pure Pursuit のまま残る。

## 横偏差は「評価」であって「入力」ではない

`cross_track` は Pure Pursuit の計算には入らない（純粋に目標点への方位だけで
決まる）。**走りの良し悪しを人間が読むための数字**として返している。
これが増え続けるなら lookahead か遅延補償が合っていない。
"""

from __future__ import annotations

import math
from typing import NamedTuple

import numpy as np

from .raceline import RaceLine

__all__ = ["Pursuit", "PursuitConfig", "SteerMap", "Track", "follow", "pursuit_of", "steer_for_target", "steer_of",
           "track"]


class SteerMap(NamedTuple):
    """同定した舵の効き（`config/vehicle.toml` の `[dynamics]`、`Vehicle.steer_map`）。

        実舵角 d = servo_gain × 指令
        実効舵角 δ = gain·d + cubic·d³ + offset        （曲率 κ = tan(δ)/L）

    既定値は幾何どおりの車（指令 = 実効舵角）。★経路側は `Vehicle.kappa_max` でこの効きを
    通した限界まで半径を使うのに、追従が `atan(L·κ)` をそのまま指令すると、経路の上に
    乗っていても曲率が足りない（同定値で κ=2.0 のとき 91%。半径0.5mで外へ 1.5〜6.6cm）。

    **アンダーステア** `understeer`（K [rad/(m/s²)]、走行中に学習する。`nav/understeer.py`）: 速く曲がると
    同じ舵でも曲がり方が足りない。曲率 κ = tan(δ)/(L + K·v²)。`effective`・`command` に車速 `v` を渡すと、
    実効舵角を「運動学の式 κ = tan(δ)/L で同じ曲率になる舵角」に読み替える（追従は運動学のまま書ける）。
    K = 0 か v = 0 なら今まで通り。
    """

    gain: float = 1.0
    cubic: float = 0.0
    servo_gain: float = 1.0
    offset: float = 0.0
    understeer: float = 0.0
    wheelbase: float = 0.23

    def _speed_factor(self, v: float) -> float:
        """(L + K·v²) / L。1 なら補正なし。"""
        if self.understeer == 0.0 or v == 0.0:
            return 1.0
        return max(0.2, 1.0 + self.understeer * v * v / self.wheelbase)

    def effective(self, steer_actual: float, v: float = 0.0) -> float:
        """実舵角 → 実効舵角 [rad]（車速 `v` を渡すとアンダーステアのぶんを引いた運動学の等価な舵角）。"""
        d = self.gain * steer_actual + self.cubic * steer_actual ** 3 + self.offset
        f = self._speed_factor(v)
        return d if f == 1.0 else math.atan(math.tan(d) / f)

    def command(self, delta: float, max_steer: float, v: float = 0.0) -> float:
        """欲しい実効舵角（運動学の等価な舵角）→ 指令舵角 [rad]（`±max_steer` で頭打ち）。

        有限でない `delta` は NaN を返す（頭打ちにしない）。`max(-M, min(M, nan))` は Python では `+M` なので、
        姿勢・舵の NaN が舵の上限の指令に化けて、planning_node の「NaN は制動」の検査をすり抜けていた
        （2026-12-08 のレビュー B-6 の調査で見つけた）。
        """
        if not math.isfinite(delta):
            return math.nan
        f = self._speed_factor(v)
        if f != 1.0:
            delta = math.atan(math.tan(delta) * f)
        t = delta - self.offset
        d = t / self.gain if abs(self.gain) > 1e-6 else t
        if self.cubic != 0.0:
            lim = max_steer * max(abs(self.servo_gain), 1e-6)
            for _ in range(4):                     # ニュートン法（3次は単調な範囲で使う）
                slope = self.gain + 3.0 * self.cubic * d * d
                if slope < 0.2:
                    break                          # 効きが寝る所より先は解かない（頭打ちにする）
                d = max(-lim, min(lim, d - (self.gain * d + self.cubic * d ** 3 - t) / slope))
        cmd = d / self.servo_gain if abs(self.servo_gain) > 1e-6 else d
        return max(-max_steer, min(max_steer, cmd))


class PursuitConfig(NamedTuple):
    wheelbase: float = 0.23                #: L [m]（実測確定）
    #: 最大路面舵角 [rad]。**呼び出し側が `Vehicle.max_steer` を渡すこと**（この既定は
    #: `vehicle.toml` の現在値（リンクの換算後、約 26.5°）に合わせた値）
    max_steer: float = 0.46175
    lookahead_k: float = 0.8               #: `Ld = k·v + min` の k [s]
    lookahead_min: float = 0.35            #: [m]
    delay_s: float = 0.15                  #: 遅延補償の時間 [s]
    #: 速度を読む先読み時間 [s]（遅延予測の位置から）。`None` = 舵の注視点の速度
    speed_preview_s: float | None = None
    #: 曲率フィードフォワードの重み（0 = 従来の Pure Pursuit、モジュール docstring）
    ff_gain: float = 0.0
    #: フィードフォワードの曲率を測る弦 [m]
    ff_chord: float = 0.4
    #: 舵の効き（曲率 ⇄ 指令舵角の変換に使う）
    steer_map: SteerMap = SteerMap()


class Pursuit(NamedTuple):
    steer: float                           #: 路面舵角 [rad] 反時計回り正
    speed: float                           #: 目標速度 [m/s]
    index: int                             #: 追っている経路点の添字
    cross_track: float                     #: 横偏差 [m]。**左にずれていれば正**
    target: tuple[float, float]            #: 目標点 [m]（GUI に描く）
    lookahead: float                       #: 使った前方注視距離 [m]
    #: 開いた経路の終点までの残り [m]（弧長）。閉じた経路では `inf`
    remaining: float = math.inf


def _predict(x: float, y: float, yaw: float, v: float, steer: float,
             wheelbase: float, dt: float) -> tuple[float, float, float]:
    """自転車モデルで `dt` 秒先を予測する。**遅延補償の中身。**"""
    if dt <= 0.0 or abs(v) < 1e-3:
        return x, y, yaw
    dyaw = v / wheelbase * math.tan(steer) * dt
    if abs(dyaw) < 1e-6:
        return x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw), yaw
    r = v * dt / dyaw
    return (x + r * (math.sin(yaw + dyaw) - math.sin(yaw)),
            y - r * (math.cos(yaw + dyaw) - math.cos(yaw)),
            yaw + dyaw)


def steer_for_target(eta: float, lookahead: float, wheelbase: float, max_steer: float) -> float:
    """狙点までの方位 `eta`[rad]・距離 `lookahead`[m] を舵角[rad]に変換する。

    Pure Pursuit の標準式 δ = atan(2L·sinη / Ld)。**この式自体は自己位置を
    要らない** — 自分（後輪車軸）を原点とした目標点の方位と距離さえあれば
    決まる。`follow()` が `pose` を使うのは、地図座標系の経路点列から
    「今の自分から見た目標点」を切り出す前段のためで、この式のためではない。

    `lookahead` は正の値を仮定（呼び出し側で下限を保証すること。ここでは
    0 除算だけ避ける）。

    **狙点が真横より後ろ（|η|>90°）なら最大舵角に飽和させる。** 式の `sinη` は 90° を超えると
    減るので、そのままだと後ろ寄りの狙点ほど舵が戻って旋回をやめてしまう。

    有限でない `eta`（姿勢の NaN）は NaN を返す（`SteerMap.command` と同じ理由。頭打ちにすると舵の上限に化ける）。
    """
    if not math.isfinite(eta):
        return math.nan
    eta = (eta + math.pi) % (2.0 * math.pi) - math.pi
    if abs(eta) > 0.5 * math.pi:
        return math.copysign(max_steer, eta)
    steer = math.atan2(2.0 * wheelbase * math.sin(eta), max(lookahead, 1e-3))
    return max(-max_steer, min(max_steer, steer))


def _ff_correction(path: RaceLine, i: int, goal, step: float, chord: float) -> float:
    """`κ_path − κ_ideal`（モジュール docstring「曲率フィードフォワード」）。"""
    n = len(path)
    h = max(1, int(round(chord / 2.0 / max(step, 1e-6))))

    def pt(j):
        return path.xy[j % n] if path.closed else path.xy[min(max(j, 0), n - 1)]

    a, b, c = pt(i - h), pt(i), pt(i + h)
    ab, bc, ca = math.dist(a, b), math.dist(b, c), math.dist(c, a)
    cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    k_path = 2.0 * cross / (ab * bc * ca) if ab * bc * ca > 1e-9 else 0.0
    t = pt(i + 1) - pt(i - 1)
    yaw = math.atan2(t[1], t[0])
    eta = math.atan2(goal[1] - b[1], goal[0] - b[0]) - yaw
    eta = (eta + math.pi) % (2.0 * math.pi) - math.pi
    k_ideal = 2.0 * math.sin(eta) / max(math.dist(goal, b), 1e-3)
    return k_path - k_ideal


def nearest_index(path: RaceLine, x: float, y: float, hint: int = -1,
                  window: int = 0) -> int:
    """いちばん近い経路点。`hint` の周りだけ探せば速いが、**既定は全探索**。

    全探索でも 400 点なら 10μs 程度。`window` を使うのは、8の字のように
    経路が自分と交差するコースで**別の周回の点に飛び移るのを防ぎたい**とき。
    """
    xy = path.xy
    if hint >= 0 and window > 0:
        n = len(path)
        idx = hint + np.arange(-window, window + 1)
        idx = idx % n if path.closed else idx[(idx >= 0) & (idx < n)]
        if len(idx):
            w = xy[idx]
            return int(idx[np.argmin((w[:, 0] - x) ** 2 + (w[:, 1] - y) ** 2)])
    return int(np.argmin((xy[:, 0] - x) ** 2 + (xy[:, 1] - y) ** 2))


class Track(NamedTuple):
    """`follow()` のうち舵を決める前までの量（`track()` が返す）。MPC は舵を自分で決めるのでこれだけを使う。"""

    px: float                              #: 遅延補償した位置・向き（`delay_s` 先）
    py: float
    pyaw: float
    index: int                             #: 予測位置の最寄りの経路点
    cross_track: float                     #: 横偏差 [m]（現在位置で測る。左が正）
    lookahead: float                       #: 前方注視距離 [m]
    step: float                            #: 経路の点の間隔 [m]
    goal: tuple[float, float]              #: 狙点 [m]
    remaining: float                       #: 開いた経路の終点までの残り [m]（閉じた経路は inf）
    speed: float                           #: 目標速度 [m/s]


def track(path: RaceLine, pose: tuple[float, float, float], v_now: float,
          steer_now: float, cfg: PursuitConfig, *, hint: int = -1) -> Track:
    """`follow()` の舵以外（添字・横偏差・狙点・速度）。引数は `follow()` と同じ。

    MPC（`mpc.MPCFollower.follow`）は添字・横偏差・速度を Pure Pursuit と同じ定義で返す（比べられるように）
    が、舵は自分で決める。以前は毎回 `follow()` を丸ごと回していた（2026-12-08 のレビュー P-5）。
    """
    sm = cfg.steer_map
    px, py, pyaw = _predict(*pose, v_now, sm.effective(steer_now, v_now), cfg.wheelbase, cfg.delay_s)

    i = nearest_index(path, px, py, hint, window=len(path) // 4 if hint >= 0 else 0)

    # 横偏差は**現在位置**で測る（予測位置で測ると自分の予測を評価してしまう）
    j = nearest_index(path, pose[0], pose[1], hint,
                      window=len(path) // 4 if hint >= 0 else 0)
    n = len(path)
    if path.closed:
        tx = path.xy[(j + 1) % n] - path.xy[j]
    else:
        jj = min(j, n - 2)
        tx = path.xy[jj + 1] - path.xy[jj]
    to_car = np.array([pose[0], pose[1]]) - path.xy[j]
    nrm = np.hypot(*tx)
    cross = float((tx[0] * to_car[1] - tx[1] * to_car[0]) / nrm) if nrm > 1e-9 else 0.0

    # `cfg.lookahead_k * abs(v_now) >= 0` なので、この式は常に既に
    # `cfg.lookahead_min` 以上（`max()` で下限を張る必要はない）
    ld = cfg.lookahead_k * abs(v_now) + cfg.lookahead_min
    # 経路上を弧長 `ld` ぶん進んだ点。**直線距離ではなく弧長**で取る
    # （ヘアピンでは直線距離だと「出口の点」が近くに見えてショートカットする）
    if path.closed:
        step = max(path.length / n, 1e-6)          # 長さ0（点が1つ）の経路でも落ちない
        k = (i + max(1, int(round(ld / step)))) % n
        goal = path.xy[k]
        remaining = math.inf
    else:
        # 開いた経路: 終点の先は**終点の接線方向へ延ばした点**を狙う。終点そのものを
        # 狙うと、近づくほど注視距離が縮んで舵が暴れる
        step = max(path.length / max(1, n - 1), 1e-6)
        remaining = max(0.0, (n - 1 - i) * step)
        k = min(n - 1, i + max(1, int(round(ld / step))))
        goal = path.xy[k]
        over = ld - remaining
        if over > 0.0 and n >= 2:
            t = path.xy[-1] - path.xy[-2]
            t = t / max(float(np.hypot(*t)), 1e-9)
            goal = path.xy[-1] + t * over

    kv = k
    if cfg.speed_preview_s is not None:
        m = int(round(max(0.0, v_now) * cfg.speed_preview_s / max(step, 1e-6)))
        kv = (i + m) % n if path.closed else min(n - 1, i + m)
    return Track(px=px, py=py, pyaw=pyaw, index=i, cross_track=cross, lookahead=ld, step=step,
                 goal=(float(goal[0]), float(goal[1])), remaining=remaining, speed=float(path.v[kv]))


def steer_of(path: RaceLine, tr: Track, v_now: float, cfg: PursuitConfig) -> float:
    """`track()` の結果から Pure Pursuit の舵 [rad]（指令舵角）。"""
    dx, dy = tr.goal[0] - tr.px, tr.goal[1] - tr.py
    eta = math.atan2(dy, dx) - tr.pyaw
    eta = (eta + math.pi) % (2.0 * math.pi) - math.pi
    dist = math.hypot(dx, dy)
    if cfg.ff_gain > 0.0 and len(path) >= 5:
        kap = 2.0 * math.sin(eta) / max(dist, 1e-3)
        kap += cfg.ff_gain * _ff_correction(path, tr.index, tr.goal, tr.step, cfg.ff_chord)
        delta = math.atan(cfg.wheelbase * kap)
    else:
        delta = steer_for_target(eta, dist, cfg.wheelbase, math.pi / 2.0)
    return cfg.steer_map.command(delta, cfg.max_steer, v_now)


def pursuit_of(tr: Track, steer: float) -> Pursuit:
    """`track()` の結果と舵から `Pursuit`。"""
    return Pursuit(steer=steer, speed=tr.speed, index=tr.index, cross_track=tr.cross_track,
                   target=tr.goal, lookahead=tr.lookahead, remaining=tr.remaining)


def follow(path: RaceLine, pose: tuple[float, float, float], v_now: float,
           steer_now: float, cfg: PursuitConfig, *, hint: int = -1) -> Pursuit:
    """1周期ぶんの追従。

    :param pose: 現在の base_link 姿勢（map フレーム）
    :param v_now: 現在の車速 [m/s]。lookahead と遅延補償に使う
    :param steer_now: 現在の**実**舵角 [rad]（指令値ではない）
    """
    tr = track(path, pose, v_now, steer_now, cfg, hint=hint)
    return pursuit_of(tr, steer_of(path, tr, v_now, cfg))
