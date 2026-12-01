"""速度指令 — 経路の速度プロファイルとその傾きを、STM32 の車速PI（加速度フィードフォワードつき、★v0.21）へ渡す。

STM32 は車速PIの出力に「`speed_ff_nm_per_m_s2` × 目標車速の傾き＋転がり抵抗」を足す（`config/vehicle.toml` の `[control]`）。
Pi はプロファイルの速度と傾きをそのまま送り（`ref_command`）、遅れは指令が効くころの場所を読む先読み `lead_s` で見込む。
車速がプロファイルよりずっと低いとき（迂回の後・走り出し）は、摩擦円の中で追いつく速度に置き換えてから送る（`catch_up`）。

★以前は Pi 側で速度PIの遅れを逆算して前倒しする `SpeedFF`（ファームの FF が無い頃の方式）と、経路の速度をそのまま送る
方式も残していた。ファームの FF が前提になったので消した（2026-12-01）。
"""

from __future__ import annotations

import math

import numpy as np

from .raceline import RaceLine

__all__ = ["path_accel", "arc_index", "catch_up", "ref_command"]

def path_accel(path: RaceLine) -> np.ndarray:
    """経路の各点 i → i+1 の加速度 [m/s²]（速度プロファイルの傾きから。`a = Δ(v²)/(2Δs)`）。"""
    n = len(path)
    if n < 2:
        return np.zeros(n)
    v = np.asarray(path.v, dtype=np.float64)
    if path.closed:
        nxt = np.roll(path.xy, -1, axis=0)
        v1 = np.roll(v, -1)
    else:
        nxt = np.vstack([path.xy[1:], path.xy[-1:]])
        v1 = np.append(v[1:], v[-1])
    ds = np.maximum(np.hypot(*(nxt - path.xy).T), 1e-6)
    a = (v1 * v1 - v * v) / (2.0 * ds)
    if not path.closed:
        a[-1] = 0.0
    return a


#: ファームの加速度フィードフォワードが有効なときの、目標車速のランプの下限 [m/s²]（`ref_command`）。
#: 定速の区間で目標が 0 の傾きに固まらず、車速の小さなずれを詰められるだけの値
REF_ACCEL_MIN = 0.3
#: 同じく、ランプをプロファイルの加速度の何倍にするか（1 より少し大きく。目標が先へ逃げない）
REF_ACCEL_GAIN = 1.1
#: 同じく、車速のずれを詰める時間の既定 [s]。**呼び出し側は `Vehicle.speed_loop_tau_s`（速度PIの
#: 比例項の時定数 1/(車体の利得×kp)）を渡す**——PI が偏差 Δv を詰める初めの傾きは Δv/τ なので、
#: ランプをそれより絞ると PI より先に目標が詰まらない。これは未同定（τ=0）のときの値
REF_CATCH_S = 0.15


def ref_command(path: RaceLine, pos: float, v_now: float, *, lead_s: float,
                acc: np.ndarray | None = None, catch_s: float = 0.0) -> tuple[float, float]:
    """ファームの加速度フィードフォワード（★v0.21）が有効なときの `(目標速度, ランプの加速度)`。

    STM32 は目標車速を `accel_limit` の傾きで動かし、**その傾きに要るトルクを先に足す**
    （`drive.c`、`[control]` の `speed_ff_*`）。だから Pi は「プロファイルそのもの」を渡せばよい:

    - 目標速度 = 指令が届くころ（`lead_s` 秒後）に居る場所のプロファイルの速度
    - ランプ = そこでのプロファイルの加速度（の `REF_ACCEL_GAIN` 倍）

    STM32 の目標はプロファイルと同じ傾きで動き、車速PIは残ったずれだけを直す。車速がプロファイルから外れている
    ときは、その差を `catch_s`（速度PIの時定数。0 なら `REF_CATCH_S`）で詰められるランプまで許す
    （速すぎるときに減速が遅れない）。
    """
    n = len(path)
    if n < 2:
        return (float(path.v[0]) if n else 0.0), 0.0
    closed = path.closed
    step = max(path.length / (n if closed else max(1, n - 1)), 1e-6)
    if acc is None:
        acc = path_accel(path)
    q = pos + max(0.0, v_now) * lead_s / step
    v_ref = _lerp(path.v, q, closed)
    a = abs(_lerp(acc, q, closed))
    catch = catch_s if catch_s > 1e-6 else REF_CATCH_S
    ramp = max(REF_ACCEL_MIN, REF_ACCEL_GAIN * a, abs(v_ref - v_now) / catch)
    return max(0.0, v_ref), ramp


#: `catch_up` が先を見る距離 [m]
CATCH_UP_M = 6.0


def catch_up(path: RaceLine, index: int, v_now: float, *, a_accel: float, a_grip,
             ahead_m: float = CATCH_UP_M) -> RaceLine:
    """今の車速から**摩擦円の中で加速して**プロファイルに追いつくまでの速度を付けた経路。

    ★ 経路の速度は「1周を通して走っている」前提で引いてある。迂回の後・走り出し・障害物で減速
    した後は、車速がそれよりずっと低い。そのまま追わせると速度PIが全開に
    なり、次のコーナーへ**全開で加速しながら**入る——横に要る力と前後に使う力が同時に限界を
    超え、外へ膨らんで壁に当たった（sim.bench の toyota2、迂回の後）。目標を下げる
    だけでは、速度PIの積分が溜まっていて加速が止まらない。そこで `index` から先を、今の車速から
    出発して「横に使っているぶんを引いた加速度」で届く速度に置き換える（前向きの 1 パス）。
    コーナーの手前で加速が自然に細り、プロファイルに合流した先は元のまま。

    点の数と添字は元の経路と同じ。`index` より後ろ・`ahead_m` より先は元の速度。
    """
    n = len(path)
    if n < 3:
        return path
    closed = path.closed
    step = max(path.length / (n if closed else max(1, n - 1)), 1e-6)
    kap = np.abs(path.kappa) if len(path.kappa) == n else np.zeros(n)
    v = np.array(path.v, dtype=np.float64, copy=True)
    # `a_grip` は点ごとの配列でもよい（走行中に学習した横グリップ、`nav/grip.py`）
    grip = np.broadcast_to(np.asarray(a_grip, dtype=np.float64), (n,))
    vi = max(float(v_now), 0.05)
    i = index % n if closed else min(max(index, 0), n - 1)
    for _ in range(max(1, int(ahead_m / step))):
        if vi >= v[i]:
            break                              # プロファイルに追いついた
        v[i] = vi
        ay = vi * vi * float(kap[i])
        g = float(grip[i])
        r = 1.0 - ay * ay / (g * g) if g > 1e-9 else 1.0
        vi = math.sqrt(vi * vi + 2.0 * (a_accel * math.sqrt(r) if r > 0.0 else 0.0) * step)
        i += 1
        if closed:
            i %= n
        elif i >= n:
            break
    return RaceLine(**{**path._asdict(), "v": v})


def arc_index(path: RaceLine, i: int, x: float, y: float) -> float:
    """点 `(x, y)` の経路上の位置を「添字＋端数」で返す（最寄り点 `i` の前後の線分へ射影）。

    添字だけで読むと 0.1m 刻みで速度が段になり、50Hz で読むたびに加速度が跳ねる。
    """
    n = len(path)
    if n < 2:
        return float(i)
    xy = path.xy

    def seg(a: int, b: int) -> tuple[float, float]:
        ax, ay = xy[a]
        dx, dy = xy[b, 0] - ax, xy[b, 1] - ay
        d2 = dx * dx + dy * dy
        t = ((x - ax) * dx + (y - ay) * dy) / d2 if d2 > 1e-12 else 0.0
        t = max(0.0, min(1.0, t))
        return t, (ax + t * dx - x) ** 2 + (ay + t * dy - y) ** 2

    if path.closed:
        prev, nxt = (i - 1) % n, (i + 1) % n
    else:
        prev, nxt = max(i - 1, 0), min(i + 1, n - 1)
    best = float(i)
    best_d = math.inf
    if nxt != i:
        t, d = seg(i, nxt)
        best, best_d = i + t, d
    if prev != i:
        t, d = seg(prev, i)
        if d < best_d:
            best = (i - 1) + t
    return best


def _lerp(arr: np.ndarray, pos: float, closed: bool) -> float:
    n = len(arr)
    if closed:
        pos %= n
        i = int(pos)
        f = pos - i
        return float(arr[i] * (1.0 - f) + arr[(i + 1) % n] * f)
    pos = max(0.0, min(float(n - 1), pos))
    i = min(int(pos), n - 2) if n >= 2 else 0
    f = pos - i
    return float(arr[i] * (1.0 - f) + arr[min(i + 1, n - 1)] * f)
