"""MPC 経路追従 — 経路座標の線形化自転車モデルで、舵角の列を最適化する。

Pure Pursuit（`purepursuit.py`）の代わりに舵だけを決める。速度は経路の速度プロファイルを
そのまま使う（速度PI・TC は STM32）。`follow()` と同じ引数・同じ `Pursuit` を返すので、
planner が差し替えるだけで比較できる。

## モデル（base_link = 後輪車軸中心）

経路に対する横偏差 `e_y`（左が正）と向きの偏差 `e_psi`、舵角 `δ`（実効舵角）:

    e_y'   = v·sin(e_psi)
    e_psi' = v·tan(δ)/L − κ_ref·v/(1 − κ_ref·e_y)

経路の曲率 `κ_ref` の先で `δ_ref = atan(L·κ_ref)`（曲率を丸ごと打ち消す舵角）の周りに
線形化する。`e=0, δ=δ_ref` が平衡点なので、フィードフォワードは別に要らない。

    e_{k+1} = A_k·e_k + B_k·(δ_k − δ_ref_k)
    A = [[1, v·dt], [−v·dt·κ², 1]],  B = [0, v·dt·sec²(δ_ref)/L]

舵の1次遅れ（τ≈1ms）は無視し、**むだ時間は初期状態を `delay_s` 先へ進めて**扱う
（`purepursuit._predict`。Pure Pursuit と同じ遅延補償）。

## 最適化

決定変数は各ステップの舵角 `δ_0..δ_{N-1}`（実効舵角）。コストは

    Σ (q_y·e_y² + q_psi·e_psi²)（最終ステップは ×3） + r_u·Σ(δ−δ_ref)² + r_d·Σ(Δδ)²

を `numpy` だけで凝縮した QP（N×N）にし、箱制約（`|δ| ≤ 限界`、前回の舵角から舵レートで
届く範囲）を**射影ニュートン法**（有効制約を固定して残りを解く）で解く。FISTA は条件数が悪く40反復でも収束せず、舵が振動した。scipy・cvxpy は Pi の依存に無いので使わない。
まず制約なしの解析解を箱へ射影して初期値にするので、制約が効かない場面（ほとんど）は
その場で収束する。前回解は1つずらして次周期の初期値の候補にする。

## 車速で延びる遅れ（`delay_per_speed`）

舵→ヨーの遅れは車速とともに延びる（自転車モデルではヨー応答の固有角振動数が車速にほぼ反比例して下がる）。
`delay_s` は校正 3（1.0m/s で舵を振る）の値なので、`follow()` は呼ばれるたびにその時の車速で
`delay_s + delay_per_speed·(min(v, delay_max_speed) − delay_ref_speed)⁺` に置き換えてから、遅延補償・Pure Pursuit の代わりの舵・
指令の履歴に使う。実機 `surge_20261128_072613` の相互相関では、指令→ヨーが 1〜2m/s で約 50ms・3〜4.5m/s で約 75ms
（`docs/tv_feedback_design.md` §2.1）。

## モデルに無いずれの推定（外乱オブザーバ、`dist_tau_s`）

上のモデルは「後輪軸は車体の向きに進む」「舵は効きの換算どおりに曲げる」前提で、実機はどちらも外れる。
コーナーで後輪が横に滑ると後輪軸は車体より外へ進み（横すべり角。実機 `surge_20261128_072613` で横 G 4m/s² で
約 3.6°）、ステアは横力に押されて指令より少し戻る。MPC から見ると「車体は内を向いているので戻れる」と映り、
舵を足さないまま外へずれて釣り合っていた（全カーブで外へ中央 7.5cm）。

そこで、呼ばれるたびに「前回の偏差＋モデル＋今の推定」から今の偏差を予測し、実際の偏差との差で次の 2 つを
更新して、予測（遅延の補償と最適化の両方）に足す:

    e_y'   = v·(sin(e_psi) + β)          β  … 横の流れ（横すべり角 [rad]）
    e_psi' = v·(tan(δ)/L − κ_ref + Δκ)   Δκ … 曲がり方のずれ [1/m]

学習ではない（保存しない・その場の推定だけ）。値の形（横 G に比例する等）も仮定しない。時定数 `dist_tau_s` は
推定の速さで、位置の補正が点群の周期（0.1s）ごとにしか入らないので、その数周期ぶんにする。偏差の測り方は
planner が渡す姿勢しだいで、推測航法で経路をずらすモード（e2e 系）では横すべりが見えず効かない（悪さもしない）。

**有限でない測定（NaN・Inf の姿勢・車速・舵）は推定に入れない。** `abs(nan) > 閾値` は偽なので跳びの検査を
すり抜け、さらに `max(-M, min(M, nan))` は Python では `+M` を返すので、舵の NaN 1回で `dkappa` が上限に
張り付き、以後の舵が偏った（2026-12-08 のレビュー B-6）。推定が有限でなくなったら（保険）0 に戻して警告を出す。
"""

from __future__ import annotations

import math
from typing import NamedTuple

import numpy as np

from ..core.log import get_logger
from .delay import steer_delay_at
from .purepursuit import Pursuit, PursuitConfig, SteerMap, _predict, nearest_index, pursuit_of, steer_of, track
from .raceline import RaceLine

_log = get_logger("nav")

__all__ = ["MPCConfig", "MPCFollower", "steer_rate_for"]

#: モデルに使う速度の下限 [m/s]（停止中・量子化された低速で時間刻みの弧長が潰れないように）
V_FLOOR = 0.3


class MPCConfig(NamedTuple):
    wheelbase: float = 0.23
    max_steer: float = 0.46175             #: 指令舵角の上限 [rad]（`Vehicle.max_steer`）
    steer_rate: float = 7.0                #: 舵レートの上限 [rad/s]。実機の値は `steer_rate_for(vehicle.cmd_steer_rate_limit_rad_s)`
    horizon: int = 20                      #: 予測ステップ数 N
    dt: float = 0.1                        #: 1ステップの時間 [s]
    delay_s: float = 0.06                  #: 遅延補償の時間 [s]（`delay_ref_speed` 以下の車速での値）
    #: 遅延補償が車速で延びる分 [s/(m/s)] と、その基準の車速 [m/s]（`nav.delay.steer_delay_slope`）。0 = 延ばさない
    delay_per_speed: float = 0.0
    delay_ref_speed: float = 1.0
    delay_max_speed: float = 0.0           #: これより速い所では延ばさない [m/s]。0 = 上限なし
    period: float = 0.1                    #: 制御周期 [s]（LiDAR 10Hz。出した指令を覚える間隔）
    q_y: float = 100.0                     #: 横偏差の重み [1/m²]
    q_psi: float = 30.0                    #: 向き偏差の重み [1/rad²]
    r_u: float = 0.1                       #: 経路の曲率に要る舵角からのずれの重み
    r_d: float = 5.0                       #: 舵角の変化（ステップ間）の重み
    terminal: float = 3.0                  #: 最終ステップの状態重みの倍率
    iters: int = 12                        #: 射影ニュートンの反復上限
    steer_map: SteerMap = SteerMap()
    servo_gain: float = 1.0                #: 指令→実舵角の定常ゲイン（箱の上限に使う）
    #: 速度を読む先読み時間 [s]（`PursuitConfig.speed_preview_s`）
    speed_preview_s: float | None = None
    #: モデルに無いずれ（横すべり・曲がり方）の推定の時定数 [s]（モジュール docstring）。0 = 推定しない。
    #: 位置の補正は点群の周期（0.1s）ごとにしか入らないので、その 3 周期ぶん
    dist_tau_s: float = 0.3


#: 外乱の推定値の上限（壊れた入力で舵が振り切れないための保険）。横すべり角 [rad]・曲がり方のずれ [1/m]
SLIP_MAX = 0.15
DKAPPA_MAX = 0.5
#: 推定を更新する条件: 車速の下限 [m/s]、呼び出しの間隔の上限 [s]、1 回の予測の外れの上限 [m]・[rad]
#: （これを超える外れは再特定・経路の乗り換えによる飛びで、ずれの推定に入れない）
DIST_V_MIN = 0.5
DIST_DT_MAX = 0.2
DIST_JUMP_Y = 0.10
DIST_JUMP_PSI = 0.2

#: 指令の履歴を遅延補償の時間より長く残す分 [s]（車速が上がって遅れが延びたときに要る指令を捨てない）
SENT_KEEP_MARGIN_S = 0.1

#: 舵レートの制限が無い（`cmd_steer_rate_limit_rad_s = 0`）ときに箱制約へ入れる値 [rad/s]。0 を渡すと舵が動かなくなる
NO_STEER_RATE_LIMIT = 1.0e3


def steer_rate_for(cmd_steer_rate_limit_rad_s: float) -> float:
    """`MPCConfig.steer_rate` に入れる値。実機の舵は COMMAND のレート制限（`[safety] cmd_steer_rate_limit_rad_s`）で
    ランプした参照に追従するので、その値を予測の制約にする。0 以下（制限なし）なら `NO_STEER_RATE_LIMIT`。"""
    return cmd_steer_rate_limit_rad_s if cmd_steer_rate_limit_rad_s > 0 else NO_STEER_RATE_LIMIT


#: MPC が向きのずれを線形に扱える上限 [rad]。超えたら Pure Pursuit の舵を返す（`MPCFollower.fallback`）
E_PSI_LINEAR_MAX = 1.2


class MPCFollower:
    """前回解を持つ MPC 追従。planner が1つ持ち、`reset()` で捨てる。"""

    def __init__(self) -> None:
        self._warm: np.ndarray | None = None
        #: 出した実効舵角の履歴 `(出した時刻 [s], 舵角)`（新しい順）。遅延の間にまだ効いていない
        #: 指令を予測に入れる。★ 時刻で持つ。「呼ばれるたびに1周期進む」
        #: 前提の並びだと、同じ周期に2回呼ばれる（回避経路へ乗り換えた周期）と履歴が2つ進み、
        #: 呼ぶ周期を変える（点群の合間の 50Hz）こともできない
        self._sent: list[tuple[float, float]] = []
        self._clock = 0.0                  # `now` を渡さない呼び出し用の内部時計
        #: 直近の解の診断（GUI・ベンチ用）
        self.last_iters = 0
        self.last_cost = 0.0
        #: 直近の呼び出しで MPC を使わず Pure Pursuit の舵を返した理由（使ったら空文字）。planner が理由の表示に使う
        self.fallback = ""
        #: モデルに無いずれの推定（モジュール docstring）: 横すべり角 [rad]・曲がり方のずれ [1/m]
        self.slip = 0.0
        self.dkappa = 0.0
        #: 前回の偏差の測定 `(時刻, 経路の xy, e_y, e_psi, 車速, 実効舵角, 経路の曲率)`。★経路は `id()` ではなく
        #: 配列そのものを持って `is` で比べる。毎周期作り直す経路（e2e 系・追い抜きの一時経路）は前の配列が解放され、
        #: 新しい配列が同じ id を再利用しうる（CPython）。そうなると別の経路に対する偏差の差を「ずれ」として推定に入れる
        self._obs: tuple | None = None

    def reset(self) -> None:
        self._warm = None
        self._sent = []
        self._clock = 0.0
        self.slip = 0.0
        self.dkappa = 0.0
        self._obs = None

    @staticmethod
    def _errors(path: RaceLine, px: float, py: float, pyaw: float, hint: int):
        """姿勢の経路に対する偏差 `(i, e_y, e_psi, s_off, κ_i)`。接線が取れなければ None。

        ★ 偏差は「最寄りの点」ではなく、**経路上へ射影した位置**で測る。点 `i` から経路に沿って
        `s_off` 進んだ所では、経路の向きは `κ·s_off` だけ回っている。最寄りの点の接線のまま測ると、
        点と点の間（10cm）を進む間に向きの偏差が `κ·刻み`（κ 1.85 で 0.1rad）だけ直線的に増え、
        次の点へ移った瞬間に跳ね戻る**のこぎり波**になる。10Hz で回していた間は 1 周期に 1 点以上
        進むので隠れていたが、50Hz では 1 点を 2〜5 周期かけて通るので舵指令がそのまま振れた
        （実機の記録、ヘアピン 1.1m/s で約 11Hz・±0.05rad。走行中の学習の誤検出の元にもなった）
        """
        n = len(path)
        i = nearest_index(path, px, py, hint, window=n // 4 if hint >= 0 else 0)
        if path.closed:
            t = path.xy[(i + 1) % n] - path.xy[i - 1]
        else:
            t = path.xy[min(i + 1, n - 1)] - path.xy[max(i - 1, 0)]
        tn = math.hypot(*t)
        if tn < 1e-9 or len(path.kappa) != n:
            return None
        ty = math.atan2(t[1], t[0])
        e_y = (t[0] * (py - path.xy[i, 1]) - t[1] * (px - path.xy[i, 0])) / tn
        dx, dy = px - path.xy[i, 0], py - path.xy[i, 1]
        s_off = (t[0] * dx + t[1] * dy) / tn
        k_i = float(path.kappa[i])
        if not path.closed and (i == 0 or i == n - 1):
            s_off = 0.0                           # 端点の外側へは延ばさない
        s_lim = path.length / max(1, n)           # 射影が隣の点を大きく越えることは無い（保険）
        s_off = max(-s_lim, min(s_lim, s_off))
        e_y -= 0.5 * k_i * s_off * s_off          # 円弧は接線から κ·s²/2 だけ内側にある
        e_psi = (pyaw - (ty + k_i * s_off) + math.pi) % (2.0 * math.pi) - math.pi
        return i, e_y, e_psi, s_off, k_i

    def _observe(self, path: RaceLine, pose, v: float, delta_now: float, cfg: MPCConfig,
                 now: float, hint: int) -> None:
        """今の姿勢の偏差を測り、前回からの予測との差でずれの推定（`slip`・`dkappa`）を更新する。"""
        if cfg.dist_tau_s <= 0.0:
            self.slip = self.dkappa = 0.0
            return
        if not (math.isfinite(self.slip) and math.isfinite(self.dkappa)):
            _log.warning(f"MPC のずれの推定が有限でない（slip={self.slip}・dkappa={self.dkappa}）。0 に戻す")
            self.slip = self.dkappa = 0.0
            self._obs = None
        if not all(math.isfinite(x) for x in (pose[0], pose[1], pose[2], v, delta_now)):
            self._obs = None                      # 測れなかった周期。前後をつながない
            return
        m = self._errors(path, pose[0], pose[1], pose[2], hint)
        if m is None:
            self._obs = None
            return
        _, e_y, e_psi, _, k_i = m
        cur = (now, path.xy, e_y, e_psi, v, delta_now, k_i)
        prev = self._obs
        if prev is not None and prev[1] is cur[1] and now - prev[0] <= 1e-3:
            # ★ 同じ時刻にもう一度呼ばれた（`plan()` と `tick()` が同じ車両状態で呼ぶ）。比べる基準は前の
            #   時刻の観測のまま残す。ここで基準を差し替えると、点群で直した姿勢の跳び——推測航法は車体の
            #   向きに進むので、後輪の横すべりはこの跳びにしか現れない——が毎回「時間差 0」で捨てられ、
            #   横すべりの推定が 0 のまま動かなかった（toyota2・slam2d_route、2026-12-08）
            return
        self._obs = cur
        if prev is None or prev[1] is not cur[1]:
            return                                # 経路が替わった（偏差の基準が違う）
        dt = now - prev[0]
        vm = 0.5 * (v + prev[4])
        if not (1e-3 < dt <= DIST_DT_MAX) or vm < DIST_V_MIN:
            return
        L = cfg.wheelbase
        ey0, epsi0, d0, k0 = prev[2], prev[3], 0.5 * (prev[5] + delta_now), prev[6]
        ey_pred = ey0 + vm * dt * (math.sin(epsi0) + self.slip)
        epsi_pred = epsi0 + vm * dt * (math.tan(d0) / L - k0 / max(1.0 - k0 * ey0, 0.2) + self.dkappa)
        r_y = e_y - ey_pred
        r_psi = (e_psi - epsi_pred + math.pi) % (2.0 * math.pi) - math.pi
        if not (abs(r_y) <= DIST_JUMP_Y and abs(r_psi) <= DIST_JUMP_PSI):
            return                                # 再特定・乗り換えの飛び（NaN もここで落ちる）
        # r/(v·dt) がその間の外れの大きさ。時定数 `dist_tau_s` のローパスで推定に入れる（ゲイン dt/τ）
        g = 1.0 / (vm * cfg.dist_tau_s)
        self.slip = max(-SLIP_MAX, min(SLIP_MAX, self.slip + g * r_y))
        self.dkappa = max(-DKAPPA_MAX, min(DKAPPA_MAX, self.dkappa + g * r_psi))

    def _predict_delay(self, pose, v, delta_now, cfg: MPCConfig, now: float):
        """`delay_s` 先の姿勢。まだ効いていない自分の指令を順に当てはめる（Smith 予測器）。

        指令は `delay_s` 遅れて効く。`age` 秒前に出した指令は、`delay_s − age` 後に効き始める
        （`purepursuit._predict` は今の舵角のまま進めるので、舵が速く動くと予測が外れて振動した）。
        """
        x, y, yaw = pose
        t, delta = 0.0, delta_now
        pend = [(cfg.delay_s - (now - ts), d) for ts, d in self._sent]
        pend = [(te, d) for te, d in reversed(pend) if te > 1e-9]   # 効き始めの早い順
        for te, d in pend + [(cfg.delay_s, None)]:
            te = min(te, cfg.delay_s)
            if te > t:
                x, y, yaw = _predict(x, y, yaw, v, delta, cfg.wheelbase, te - t)
                t = te
            if d is not None:
                delta = d
        if self.slip or self.dkappa:
            # モデルに無いずれ（`_observe`）も遅延の間ぶん進める: 横へ v·τ·β、向きは v·τ·Δκ
            dd = v * cfg.delay_s
            x -= dd * self.slip * math.sin(yaw)
            y += dd * self.slip * math.cos(yaw)
            yaw += dd * self.dkappa
        return x, y, yaw

    # ── 経路の切り出し ──

    @staticmethod
    def _horizon(path: RaceLine, i: int, speeds: np.ndarray, cfg: MPCConfig, s0: float = 0.0):
        """各ステップの（経路の添字, 曲率）。弧長 `v·dt` ずつ進める。

        :param s0: 点 `i` から経路に沿って測った今の位置 [m]（点と点の間のどこに居るか）。曲率は
            隣の点との間を線形に補間して読む（点へ丸めると、点をまたぐたびに参照が 1 点ぶん跳ぶ）
        """
        n = len(path)
        step = max(path.length / (n if path.closed else max(1, n - 1)), 1e-6)
        idx = np.empty(cfg.horizon, dtype=int)
        kap = np.empty(cfg.horizon)
        s = s0
        for k in range(cfg.horizon):
            f = i + s / step
            j = int(math.floor(f))
            w = f - j
            j1 = j + 1
            if path.closed:
                a, b = j % n, j1 % n
                kap[k] = (1.0 - w) * path.kappa[a] + w * path.kappa[b]
            else:
                a, b = min(max(j, 0), n - 1), min(max(j1, 0), n - 1)
                # 開経路の終点の先は直進（`follow` と同じ）
                kap[k] = 0.0 if j > n - 1 else (1.0 - w) * path.kappa[a] + w * path.kappa[b]
            idx[k] = b if w >= 0.5 else a
            v = max(float(path.v[idx[k]]), V_FLOOR)
            speeds[k] = v
            s += v * cfg.dt
        return idx, kap

    def follow(self, path: RaceLine, pose: tuple[float, float, float], v_now: float,
               steer_now: float, cfg: MPCConfig, *, hint: int = -1,
               now: float | None = None) -> Pursuit:
        """:param now: 今の時刻 [s]（単調増加なら何でもよい。車両状態の取得時刻を渡す）。
            `None` なら「呼ばれるたびに `cfg.period` 進む」とみなす（単体の閉ループ試験用）"""
        if now is None:
            self._clock += cfg.period
            now = self._clock
        if cfg.delay_per_speed > 0.0 and math.isfinite(v_now):
            # 車速で延びる遅れ（モジュール docstring）。以下はこの車速での遅れで通す
            cfg = cfg._replace(delay_s=steer_delay_at(cfg.delay_s, cfg.delay_per_speed, cfg.delay_ref_speed, v_now,
                                                       cfg.delay_max_speed))
        sm = cfg.steer_map
        pcfg = PursuitConfig(wheelbase=cfg.wheelbase, max_steer=cfg.max_steer,
                             delay_s=cfg.delay_s, speed_preview_s=cfg.speed_preview_s,
                             steer_map=sm)
        # 添字・横偏差・速度・残りは Pure Pursuit と同じ定義（比較できるように）。舵は下で MPC が決めるので
        # Pure Pursuit の舵は、MPC が解けなかったとき（`_pp`）だけ計算する（レビュー P-5）
        tr = track(path, pose, v_now, steer_now, pcfg, hint=hint)

        def _pp() -> Pursuit:
            return pursuit_of(tr, steer_of(path, tr, v_now, pcfg))

        delta_now = sm.effective(steer_now, v_now)
        if not math.isfinite(delta_now):
            # 実舵角が測れなかった周期（テレメトリの NaN）。舵の遅れは τ≈1ms なので、直前に出した指令が
            # ほぼ実舵角。★NaN のまま進めると指令の履歴（`_sent`）に NaN が入り、以後の予測が全部 NaN に
            # なって `command()` の範囲の切り詰めが舵の上限を出し続けた（1回の NaN で旋回し続ける）
            delta_now = self._sent[0][1] if self._sent else 0.0
        n = len(path)
        # 接線が取れない・曲率の列が経路と合わない（曲率なしで作った経路）なら Pure Pursuit の舵で返す
        self.fallback = ""
        if len(path.kappa) != n:
            self.fallback = "経路の接線・曲率が取れない"
            return _pp()
        self._observe(path, pose, v_now, delta_now, cfg, now, hint)
        px, py, pyaw = self._predict_delay(pose, v_now, delta_now, cfg, now)
        m = self._errors(path, px, py, pyaw, hint)
        if m is None:
            self.fallback = "経路の接線・曲率が取れない"
            return _pp()
        i, e_y, e_psi, s_off, k_i = m
        if abs(e_psi) > E_PSI_LINEAR_MAX:
            # 線形化（sin ψ ≈ ψ）の範囲外。値を切って解くと静かに誤った舵を出すので、向きの大きなずれでも
            # 幾何で正しい Pure Pursuit の舵にする（レビュー L12）
            self.fallback = f"向きのずれ {math.degrees(e_psi):+.0f}° が MPC の範囲外"
            return _pp()

        N = cfg.horizon
        v = np.empty(N)
        idx, kap = self._horizon(path, i, v, cfg, s_off)
        L = cfg.wheelbase
        d_ref = np.arctan(L * kap)
        sec2 = 1.0 + (L * kap) ** 2
        a_dt = v * cfg.dt

        # 予測行列 X = F·e0 + G·u（u = δ − δ_ref、X は k=1..N の (e_y, e_psi)）
        F = np.zeros((2 * N, 2))
        G = np.zeros((2 * N, N))
        Dv = np.zeros(2 * N)                      # モデルに無いずれ（`_observe`）が予測に足す偏差
        a_prev = np.eye(2)
        g_prev = np.zeros((2, N))
        d_prev = np.zeros(2)
        for k in range(N):
            A = np.array([[1.0, a_dt[k]], [-a_dt[k] * kap[k] ** 2, 1.0]])
            a_prev = A @ a_prev
            g_prev = A @ g_prev
            g_prev[1, k] += a_dt[k] * sec2[k] / L
            d_prev = A @ d_prev + a_dt[k] * np.array([self.slip, self.dkappa])
            F[2 * k:2 * k + 2] = a_prev
            G[2 * k:2 * k + 2] = g_prev
            Dv[2 * k:2 * k + 2] = d_prev

        w = np.tile([float(cfg.q_y), float(cfg.q_psi)], N)
        w[-2:] *= cfg.terminal
        x_off = F @ np.array([e_y, e_psi]) - G @ d_ref + Dv
        GtW = G.T * w
        D = np.eye(N) - np.eye(N, k=-1)
        c = np.zeros(N)
        c[0] = -delta_now
        H = GtW @ G + cfg.r_u * np.eye(N) + cfg.r_d * (D.T @ D)
        g = GtW @ x_off - cfg.r_u * d_ref + cfg.r_d * (D.T @ c)

        # 箱制約: 絶対値の限界と、今の舵角から舵レートで届く範囲
        lim = cfg.max_steer * max(abs(cfg.servo_gain), 1e-6)
        lo_abs, hi_abs = sm.effective(-lim, v_now), sm.effective(lim, v_now)
        # 1 つ目の指令は**前回の指令から今回までの時間**（呼び出し周期。50Hz なら 0.02s）で届く範囲、
        # 以降は予測の刻み（`dt`）ごとに足す。全部 `dt` 刻みにすると、周期が刻みより短いとき
        # 次の指令の舵レートが実際の 5 倍まで許される
        prev_t = self._sent[0][0] if self._sent else None
        dt_call = cfg.dt if prev_t is None or now - prev_t < 1e-4 else min(cfg.dt, now - prev_t)
        reach = cfg.steer_rate * (dt_call + cfg.dt * np.arange(N))
        lo = np.maximum(lo_abs, delta_now - reach)
        hi = np.minimum(hi_abs, delta_now + reach)
        hi = np.maximum(hi, lo)

        free = np.linalg.solve(H, -g)
        d = np.clip(free, lo, hi)
        self.last_iters = 0
        if not np.array_equal(d, free):           # 制約が効く → 射影ニュートン法
            if self._warm is not None and len(self._warm) == N:
                w0 = np.clip(self._warm, lo, hi)
                if 0.5 * w0 @ H @ w0 + g @ w0 < 0.5 * d @ H @ d + g @ d:
                    d = w0

            def cost(x):
                return 0.5 * x @ H @ x + g @ x

            for it in range(cfg.iters):
                grad = H @ d + g
                eps = 1e-9
                act = ((d <= lo + eps) & (grad > 0)) | ((d >= hi - eps) & (grad < 0))
                fr = ~act
                self.last_iters = it + 1
                if not fr.any():
                    break
                step = np.zeros(N)
                step[fr] = np.linalg.solve(H[np.ix_(fr, fr)], -grad[fr])
                if np.max(np.abs(step)) < 1e-6:
                    break
                c0, a_ = cost(d), 1.0
                while a_ > 1e-3:                   # 射影しながら下がる所まで刻む
                    nd = np.clip(d + a_ * step, lo, hi)
                    if cost(nd) < c0 - 1e-12:
                        break
                    a_ *= 0.5
                else:
                    break
                d = nd
        if not np.all(np.isfinite(d)):
            # 解が有限でない（入力の姿勢・曲率の異常）。履歴に入れず（入れると以後の予測が全部汚れる）、
            # Pure Pursuit の舵で返す
            self._warm = None
            self.fallback = "MPC の解が有限でない"
            return _pp()
        # 前回解は、次に呼ばれるまでに 1 刻み（`dt`）進むなら 1 つずらす。刻みより短い間隔で
        # 呼ばれる（50Hz）なら、ずらさない方が近い
        last = self._sent[0][0] if self._sent else None
        shift = last is None or now - last >= 0.5 * cfg.dt
        self._warm = np.r_[d[1:], d[-1]] if shift else d.copy()
        if last is not None and abs(now - last) < 1e-4:
            self._sent[0] = (now, float(d[0]))     # 同じ時刻にもう一度呼ばれた（経路を乗り換えた）
        else:
            self._sent.insert(0, (now, float(d[0])))
        # 車速が上がると次の呼び出しの遅れが延びるので、少し長めに残す（遅れより古い指令は予測で読み飛ばす）
        self._sent = [(ts, x) for ts, x in self._sent if now - ts < cfg.delay_s + SENT_KEEP_MARGIN_S][:16]
        self.last_cost = float(0.5 * d @ H @ d + g @ d)

        steer = sm.command(float(d[0]), cfg.max_steer, v_now)

        # GUI に描く点: 予測軌道の中ほど（経路の点を横偏差ぶん法線へずらす）
        X = (F @ np.array([e_y, e_psi]) + G @ (d - d_ref) + Dv).reshape(N, 2)
        m = N // 2
        j = idx[m]
        tj = path.xy[(j + 1) % n] - path.xy[j - 1] if path.closed else \
            path.xy[min(j + 1, n - 1)] - path.xy[max(j - 1, 0)]
        tjn = max(math.hypot(*tj), 1e-9)
        tgt = (float(path.xy[j, 0] - tj[1] / tjn * X[m, 0]),
               float(path.xy[j, 1] + tj[0] / tjn * X[m, 0]))
        return pursuit_of(tr, steer)._replace(target=tgt, lookahead=float(np.sum(v[:m + 1]) * cfg.dt))
