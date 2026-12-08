"""`Slam2dRaceLine` の走行中の学習（横グリップ・前後の包絡・アンダーステア）を走行へつなぐ部品。

## なぜ分けたか

学習器そのもの（`nav/grip.py` の `GripLearner`・`nav/understeer.py` の `UndersteerLearner`）と、それを周期ごとに
走行へつなぐ状態（学習の門・前兆で落とした速度・上げた速度を車の先にだけ反映する窓・保存の鍵）は、以前は
`Slam2dRaceLine` の属性（`_grip_*`・`_us_*`）として平坦に並んでいた（2026-12-08 のコードレビュー VC-1・VC-2）。
ここでは状態と、それだけで決まる判断をこのクラスに閉じ込め、持ち主は `self.grip.xxx` で明示的に触る。

## 持ち主との分担

- ここ: 学習器・学習の状態・保存と読み込み・門（`gate`）を受けてからの観測・前兆の上限・`AutoState.grip` の中身
- 持ち主（`Slam2dRaceLine`）: 門の判断（経路に乗ったか・障害物・推測航法・曲がり切れない区間など、持ち主の
  状況でしか決まらないもの）・速度プロファイルの作り直し（`_spd`・`_timed`・`_retime`）
- 車の諸元（`Vehicle`）は持たない。持ち主が後から差し替えることがある（`sim.bench --assume`）ので、要る所で引数に受ける

振る舞いは分ける前と同じ（`sim.bench` の trace がバイト一致することを確かめて分けた）。
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, Callable

import numpy as np

from ..nav import grip as grip_mod
from ..nav import raceline as rl_mod
from ..nav.understeer import UndersteerLearner
from . import mapstore

if TYPE_CHECKING:
    from ..core.vehicle import Vehicle
    from ..msgs.types import AutoState, VehicleState

__all__ = ["GripLink"]

#: 学習で上げた速度を反映しない、車の先の距離 [m] と時間 [s]（足元の目標速度を跳ばさない、`hold`）
_GRIP_AHEAD_M = 1.5
_GRIP_AHEAD_S = 0.6
#: 学習した値を地図の横へ保存する間隔 [s]
_GRIP_SAVE_S = 10.0
#: 別の線へ乗り換えてから、学習を止めておく時間 [s]
_GRIP_SWITCH_QUIET_S = 1.5
#: 学習の門（`gate`）を `plan()` が最後に決めてからこれ以上経ったら、計画が止まっている（点群が来ない・
#: 計画が詰まっている）とみなして学習に標本を入れない [ns]。点群 10Hz の 3 周期ぶん（`observe`）
_GRIP_GATE_STALE_NS = 300_000_000


class GripLink:
    """横グリップ・前後・アンダーステアの学習器と、それを走行へつなぐ状態。

    `reset()` は今の学習値を地図の横へ保存してから戻す（読むのは `name`・`saved`・`us_saved`）。
    `tok`（速度の作り直しの鍵に入れる通し番号）と `plan`（計画のラップ）は戻さない。
    """

    def __init__(self, vehicle: Vehicle) -> None:
        v = vehicle
        #: 横グリップの学習（`nav/grip.py`、`grip_learn` が 1 の間だけ働く）。舵角から出る曲率に
        #: 掛ける遅れはヨーの応答ぶん（舵そのものの遅れは実舵角に入っている）
        self.learner = grip_mod.GripLearner(yaw_wn=v.yaw_natural_freq_rad_s, yaw_zeta=v.yaw_damping)
        #: アンダーステア勾配の学習（`nav/understeer.py`）。遅れはヨーの応答ぶん
        self.us = UndersteerLearner(
            v.steer_map,
            lag_s=(2.0 * v.yaw_damping / v.yaw_natural_freq_rad_s if v.yaw_natural_freq_rad_s > 1e-6 else 0.0),
            lock=v.max_steer * v.steer_servo_gain)
        #: 計画のラップ [s] と、それを出した `path.v`（`GripLearner` へ渡す）:
        #: (path.v, 比べる相手の横の値, 計画のラップ, 横だけ戻したラップ)
        self.plan: tuple = (None, -1.0, 0.0, 0.0)
        #: 速度へ反映済みの学習の通し番号（速度の作り直しの鍵に入れる。`reset()` で 1 つ進める）
        self.tok = 0
        self.name = ""
        self._clear()

    def _clear(self) -> None:
        """`reset()` で戻す状態（宣言もここ）。"""
        #: 保存済みの (アンダーステア勾配, 舵の上限で出せる横加速度)
        self.us_saved: tuple = (0.0, 0.0)
        self.on = False
        #: 読み込んだ地図の名前（学習した横グリップの保存先）
        self.name = ""
        #: 学習を止めている理由（空 = 学習してよい）と、それを決めた時刻 [ns]
        self.gate = "走行していない"
        self.gate_t = 0
        #: 今の場所で計画している前後の加速度 [m/s²]（持ち主の `_speed_cmd`）
        self.ax = 0.0
        #: 同じく、計画の横の使い具合（横加速度 ÷ 横の限界。前後の包絡の学習が使う）
        self.u = 0.0
        #: 追いつく途中か（`_speed_cmd`）と、プロファイルの速度 [m/s]
        self.catch = False
        self.vp: float | None = None
        #: この時刻 [ns] までは学習しない（別の線へ乗り換えた直後。横へ数 cm 跳ぶぶんが前兆に見える）と、その理由
        self.quiet_ns = 0
        self.quiet_why = ""
        #: 「舵が上限」が最後に掛かっていた時刻 [ns]（0 = 「舵が上限の直後」も解けている）と、その間の横偏差の最大 [m]
        self.sat_ns = 0
        self.sat_cross = 0.0
        #: 経路の各点の `(求める横加速度, 限界)`（`levels`）: [(経路の点, 鍵, 配列の組)]（直近の3本）
        self.cache: list[tuple] = []
        #: 上げた速度を車の先にだけ反映するための上限（`hold`）:
        #: (経路の点, 点ごとの上限, 窓の始まりの添字, 窓の点の数)
        self.hold_cap: tuple | None = None
        #: 学習を重ねる前の速度 (経路の点, 速度)（持ち主の `_timed` が入れる。`begin` が足元の上限に使う）
        self.plain: tuple | None = None
        #: 速度へ反映済みの学習の版 `(ver, ver_down)`
        self.ver: tuple = (-1, -1)
        #: 前兆で落とした速度をこの周期の指令に掛けたか
        self.capped = False
        #: 前回保存した値の鍵と、保存した時刻 [s]
        self.saved: tuple = (0, 0.0)
        self.save_t = 0.0

    def reset(self) -> None:
        """今の値を地図の横へ保存してから戻す（`tok` は 1 つ進める。前の走行の鍵と重ならないように）。"""
        self.save()
        self._clear()
        self.learner.reset()
        self.us.reset()
        self.tok += 1

    # ── 読み出し ──

    def quiet(self, t_ns: int, why: str) -> None:
        """時刻 `t_ns` から `_GRIP_SWITCH_QUIET_S` のあいだ学習を止める（持ち主の `_grip_end` の門）。"""
        self.quiet_ns = int(t_ns) + int(_GRIP_SWITCH_QUIET_S * 1e9)
        self.quiet_why = why

    def learned(self) -> tuple[float, float, float] | None:
        """学習した全体の値 `(横, 加速, 減速)` [m/s²]（学習していない・まだ値が無いなら `None`）。"""
        m = self.learner.map
        if not self.on or m.level <= 0.0 or m.accel <= 0.0 or m.decel <= 0.0:
            return None
        return m.level, m.accel, m.decel

    def scalar(self) -> dict | None:
        """`speed_kwargs` の `grip` に渡す全体の値（回避の線の比較用）。"""
        lv = self.learned()
        if lv is None:
            return None
        return dict(a_lat=lv[0], a_grip=lv[0], a_accel=lv[1], a_brake=lv[2])

    def levels(self, path: rl_mod.RaceLine) -> tuple[np.ndarray, np.ndarray] | None:
        """経路の各点の `(求める横加速度, 限界の見積もり)` [m/s²]（学習していなければ `None` = 同定値）。"""
        if not self.on:
            return None
        g = self.learner
        key = g.ver
        for ref, k, arr in self.cache:
            if ref is path.xy and k == key:
                return arr
        arr = g.levels(path.xy)
        self.cache = [(path.xy, key, arr)] + self.cache[:2]
        return arr

    def hold(self, path: rl_mod.RaceLine) -> np.ndarray | None:
        """学習で上げた直後、車の先の一定距離は前の速度のままにする上限（点ごと。無ければ `None`）。"""
        h = self.hold_cap
        return h[1] if h is not None and h[0] is path.xy else None

    def cap(self) -> tuple[float, float] | None:
        """前兆で落としている `(目標速度 [m/s], 落とす速さ [m/s²])`。落としていなければ `None`。

        落とす速さを限界の一部に抑えるのは、強く減速するとそのぶん横に使える力が減るため。
        """
        g = self.learner
        if not self.on or g.cap is None:
            return None
        return g.cap, max(0.5, g.cfg.cap_decel * g.map.level)

    def lock_a(self) -> float | None:
        """速度の計画に使う、舵の上限で出せる横加速度（まだ測れていなければ `None`）。鍵に使うので 0.1 刻みに丸める。"""
        a = self.us.a_lock
        return None if a is None else round(a, 1)

    def us_note(self) -> str:
        """reason の注記: 学習したアンダーステア勾配と、舵の上限で出せる横加速度（無ければ空）。"""
        us = self.us
        if us.ready:
            note = f"・舵の効き K {us.k * 1000:.2f}e-3"
        elif us.prior:
            note = f"・舵の効き K {us.prior * 1000:.2f}e-3（保存値）"
        else:
            note = ""
        if us.a_lock is not None:
            note += f"・舵の上限で横 {us.a_lock:.1f}m/s²"
        return note

    # ── 周期ごと ──

    def begin(self, vs: VehicleState, p: dict[str, float], vehicle: Vehicle, cross_thr: float,
              path: rl_mod.RaceLine | None, hint: int) -> None:
        """周期の初めに学習の設定を渡し、値が変わっていれば速度の作り直しを予約する。

        ★ 上げた速度は車より十分先の点にだけ反映する。上げただけの変更なら、車の先
        `_GRIP_AHEAD_M`（または `_GRIP_AHEAD_S` 秒ぶん）は今の速度を上限に残し、そこを抜けたら外す。
        下げる変更は全体へすぐ反映する。

        :param cross_thr: 安全装置 2（線から外れた）のしきい値 [m]（持ち主が壁からの余裕から決める）
        :param path: 今追っている経路と、その最寄り点の添字 `hint`
        """
        on = p.get("grip_learn", 0) > 0
        if on != self.on:
            self.on = on
            self.hold_cap = None
            self.ver = (-1, -1)
        # この先の判断で止まる・抑える場合に備えて、いったん「学習しない」にしておく（`end`）
        self.gate = "走行を抑えている"
        self.gate_t = int(vs.t_capture)
        self.capped = False
        if not on:
            return
        g = self.learner
        down_only = p["grip_down_only"] > 0
        v = vehicle
        g.configure(init_level=p["grip_init"] * v.a_lat_max,
                    max_level=p["grip_max"],
                    down_only=down_only)
        # 安全装置 2（線から外れた）のしきい値も壁からの余裕に合わせる（`_cross_cap` と同じ割合。内外の小さい方）。
        # 固定の 0.12m は余裕 0.08m より大きく、壁に届いてから働いていた
        g.cfg.cross_thr = cross_thr
        # 前後の上限の包絡は、校正の値（直線）に既定の形を掛けた所から始め、計画が包絡で決まっている所で実際に出た値に
        # 合わせる（`grip.LongLearner`）。校正の値は出発点にだけ使う。天井は目標車速のランプの上限
        # `[safety] cmd_accel_limit_m_s2`（それより上は指令が届かない）
        g.long.configure(acc_init=v.a_accel_max, dec_init=v.a_decel_max,
                         acc_max=v.speed_ramp_max_m_s2, dec_max=v.speed_ramp_max_m_s2,
                         down_only=down_only, loop_tau_s=v.speed_loop_tau_s)
        i = hint
        n = len(path) if path is not None else 0
        hold = self.hold_cap
        ver = (g.ver + g.long.ver, g.ver_down + g.long.ver_down)
        if ver != self.ver:
            raised = self.ver[0] >= 0 and ver[1] == self.ver[1]
            self.ver = ver
            self.tok += 1
            self.hold_cap = None
            if raised and path is not None and path.closed and 0 <= i < n and len(path.v) == n:
                m = int(max(_GRIP_AHEAD_M, abs(vs.speed) * _GRIP_AHEAD_S) / (path.length / n)) + 1
                cap = np.full(n, np.inf)
                idx = (i + np.arange(min(m, n))) % n
                plain = self.plain
                src = plain[1] if plain is not None and plain[0] is path.xy and len(plain[1]) == n \
                    else path.v
                cap[idx] = src[idx]
                self.hold_cap = (path.xy, cap, i, m)
            else:
                g.long.note_change()            # 足元のプロファイルが変わる
        elif hold is not None and (path is None or hold[0] is not path.xy
                                   or (i - hold[2]) % max(n, 1) >= hold[3]):
            self.hold_cap = None                # 窓を抜けた。上限を外して作り直す
            self.tok += 1
            g.long.note_change()

    def end(self, st: AutoState, vs: VehicleState, path: rl_mod.RaceLine, cross: float, gate: str,
            spd: Callable[[], dict]) -> str:
        """この周期の門 `gate`（空 = 学習してよい）を受けて学習へ渡し、前兆で落とした速度を指令に掛ける。
        reason の注記を返す。

        :param cross: この周期の横偏差 [m]
        :param spd: `path` に速度を付ける設定（持ち主の `_spd`）を返す関数。計画のラップを測り直すときだけ呼ぶ
        """
        g = self.learner
        self.gate = gate
        g.observe_cross(0.0 if gate else cross)
        if path.closed and len(path.v) == len(path):
            # 計画のラップ（減速を試す形を重ねる前の速度で）と、横の上限だけを学習の「比べる相手」へ
            # 戻したときのラップ。加速・減速が変わって縮んだぶんを、横を上げた効果と分ける
            plain = self.plain
            v = plain[1] if plain is not None and plain[0] is path.xy and len(plain[1]) == len(path) \
                else path.v
            ref = g.ref_level
            if self.plan[0] is not v or self.plan[1] != ref:
                lap_ref = 0.0
                if ref > 0.0:
                    # 横の上限だけを採用済みの段に戻す（前後の包絡は今のまま）
                    kw = dict(spd())
                    kw["a_lat"] = kw["a_grip"] = np.full(len(path), max(ref, g.floor))
                    lap_ref = rl_mod._travel_time(path.xy, rl_mod.retime(path, **kw).v, True)
                self.plan = (v, ref, rl_mod._travel_time(path.xy, v, True), lap_ref)
            g.observe_plan(self.plan[2], self.plan[3])
        t = vs.t_capture / 1e9
        cap = self.cap()
        if cap is not None and cap[0] < st.target_speed:
            st.target_speed, st.accel_limit = cap
            self.capped = True
        if t - self.save_t > _GRIP_SAVE_S:
            self.save_t = t
            self.save()
        m = g.map
        lg = g.long
        # 記録から判定を追えるように（`AutoState.grip`）。実機では真値が無いので、これが唯一の手がかり
        st.grip = {
            "lat": round(m.level, 3), "acc": round(m.accel, 3), "dec": round(m.decel, 3),
            "v_plan": round(self.vp or 0.0, 3), "a_plan": round(self.ax, 3),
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

    def observe(self, vs: VehicleState, pose_now, vehicle: Vehicle) -> None:
        """車両状態 1 つぶんを横グリップの学習へ渡す（100Hz）。`pose_now` は車速とジャイロで今へ進めた姿勢。"""
        t = int(vs.t_capture)
        gate = self.gate
        if not gate and t - self.gate_t > _GRIP_GATE_STALE_NS:
            gate = "計画が止まっている"
        g = self.learner
        x, y, _ = pose_now
        v = vehicle
        kappa = math.tan(v.steer_map.effective(vs.steer_actual)) / v.wheelbase
        # 追いつく途中（`speedctl.catch_up`）は、計画の加速度ではなく今の車速から届く速度を指令して
        # いる。加速・減速の測定には使わない（横は見る）
        g.observe(t / 1e9, x, y, vs.speed, vs.yaw_rate, kappa, a_x=self.ax, gate=gate,
                  tc_active=vs.tc_active, v_plan=self.vp,
                  long_gate="追いつく途中" if self.catch else "", u_plan=self.u,
                  a_y=float(vs.accel[1]) if vs.imu_ok and len(vs.accel) > 1 else None)

    def observe_us(self, vs: VehicleState) -> None:
        """車両状態 1 つぶんをアンダーステアの学習へ渡す（100Hz）。

        **横グリップの学習の門（舵が上限・障害物・自己位置の戻り等）は使わない。** K は舵・ヨーレート・
        車速だけの関係で、自己位置にも経路にも依らない。標本を選ぶのは学習器自身の条件（車速・舵の速さ・
        残差）だけにする。横グリップの門を使うと（`surge_20261106_024246` で確認）、
        「舵が上限（の直後）」が横加速度のいちばん大きい区間（|a_y| 平均 4.3m/s²、RACE の約 35%）を捨て、
        アンダーステアが大きい標本ほど落ちる選び方になって K が 1.9e-3 → 0.5e-3 と下がり続けた
        （同じ記録を門無しで通すと約 2.1e-3 で安定）。"""
        t = vs.t_capture / 1e9
        self.us.observe(t, float(vs.speed), float(vs.yaw_rate), float(vs.steer_actual),
                        float(vs.accel[0]) if vs.imu_ok and len(vs.accel) > 0 else None)
        if not self.on and t - self.save_t > _GRIP_SAVE_S:
            self.save_t = t
            self.save()

    # ── 保存と読み込み ──

    def load(self, name: str) -> None:
        """地図 `name` の横に保存した学習値を読む（無ければ初期値から）。地図をまたぐ記録は持たない。"""
        self.save()
        g = self.learner
        g.reset()
        self.name = name
        self.cache = []
        self.hold_cap = None
        self.ver = (-1, -1)
        self.tok += 1
        self.saved = (0, 0.0)
        self.us.reset()
        self.us_saved = (0.0, 0.0)
        text = mapstore.load_grip(name)
        if not text:
            return                              # 新しい地図は同定値 × `grip_init` から学習する
        try:
            m = grip_mod.GripMap.from_json(text)
            g.load(m)
            # アンダーステア勾配は保存した値から（推定が使えるようになるまではこのまま）
            self.us.reset(prior=m.understeer, lock_prior=m.lock_ay)
            self.us_saved = (m.understeer, m.lock_ay)
        except (ValueError, TypeError, KeyError):
            pass                                # 壊れた・古い形式。初期値から学習し直す

    def save(self) -> None:
        """学習した値を地図の横へ書く（学習器が保存に値すると言い（`worth_saving`）、前回から
        変わっているときだけ）。"""
        g = self.learner
        name = self.name
        if not name:
            return
        g.mark_best()
        us = self.us
        if us.ready:
            g.map.understeer, g.map.understeer_s = us.k, us.strong_s
        lock_ay = us.a_lock or 0.0
        g.map.lock_ay = lock_ay
        us_now = (us.k if us.ready else self.us_saved[0], lock_ay)
        us_new = abs(us_now[0] - self.us_saved[0]) > 1e-4 or abs(us_now[1] - self.us_saved[1]) > 0.01
        if not g.worth_saving():
            if us_new:
                # 横グリップは保存する段階でない（読み込んだ値を `back_off` 倍した途中など）。ファイルの K・`a_lock` だけを書き換える
                self.us_saved = us_now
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
        self.us_saved = us_now
        key = (g.ver + g.long.ver, m.best_lat, tuple(m.best_acc), tuple(m.best_dec), round(m.understeer, 5),
               round(m.lock_ay, 2))
        if key == self.saved:
            return
        self.saved = key
        try:
            mapstore.save_grip(name, g.map.to_json())
        except OSError:
            pass
