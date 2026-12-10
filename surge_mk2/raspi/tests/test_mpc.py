"""MPC 経路追従（`nav/mpc.py`）のテスト。

経路座標の線形化自転車モデルで舵を決める。ここでは車を自転車モデルで動かす閉ループで、
収束・制約・開経路の終端・計算時間を確かめる。
"""

import math
import time
import unittest


import numpy as np

from raspi.auto.registry import PLANNERS, merged_params
from raspi.nav.mpc import MPCConfig, MPCFollower
from raspi.nav.purepursuit import SteerMap
from raspi.tests.test_laptime import _line, stadium

L = 0.23


def run(path, pose, cfg, v=2.0, t=6.0, dt=0.05):
    """自転車モデルの閉ループ。舵は指令どおり（遅れなし）。戻り値は (横偏差列, 舵列)。"""
    mpc = MPCFollower()
    x, y, yaw = pose
    steer = 0.0
    cross, steers = [], []
    for _ in range(int(t / dt)):
        pp = mpc.follow(path, (x, y, yaw), v, steer, cfg, hint=-1)
        steer = pp.steer
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v / L * math.tan(steer) * dt
        cross.append(pp.cross_track)
        steers.append(steer)
    return np.array(cross), np.array(steers)


def straight(length=20.0, v=2.0):
    n = int(length / 0.05)
    return _line(np.c_[np.arange(n) * 0.05, np.zeros(n)], closed=False, v=v)


class TestSteerForTarget(unittest.TestCase):
    def test_target_behind_saturates_instead_of_straightening(self):
        from raspi.nav.purepursuit import steer_for_target
        m = 0.46
        for sign in (1, -1):
            a = steer_for_target(sign * math.radians(80), 1.0, L, m)
            b = steer_for_target(sign * math.radians(120), 1.0, L, m)
            c = steer_for_target(sign * math.radians(175), 1.0, L, m)
            self.assertEqual(b, sign * m)
            self.assertEqual(c, sign * m)
            self.assertGreaterEqual(abs(b), abs(a))


class TestMPC(unittest.TestCase):
    def test_path_without_curvature_falls_back_to_pure_pursuit(self):
        """曲率の列が経路と合わない（空）経路でも落ちず、Pure Pursuit の舵を返す。"""
        from raspi.nav.purepursuit import PursuitConfig, follow
        base = straight()
        path = type(base)(**{**base._asdict(), "kappa": np.zeros(0)})
        cfg = MPCConfig(wheelbase=L)
        pose = (1.0, 0.1, 0.0)
        out = MPCFollower().follow(path, pose, 1.0, 0.0, cfg, now=0.0)
        want = follow(path, pose, 1.0, 0.0,
                      PursuitConfig(wheelbase=L, max_steer=cfg.max_steer, delay_s=cfg.delay_s,
                                    speed_preview_s=cfg.speed_preview_s, steer_map=cfg.steer_map))
        self.assertEqual(out.steer, want.steer)

    def setUp(self):
        self.cfg = MPCConfig(wheelbase=L, delay_s=0.0, period=0.05)

    def test_steer_rate_limit_uses_the_call_interval(self):
        """50Hz で呼ばれるなら、次の指令の変化は舵レート×0.02s まで（予測刻み 0.1s ぶんではない）。"""
        cfg = MPCConfig(wheelbase=L, delay_s=0.0, steer_rate=3.0, r_d=0.0, r_u=0.0)
        mpc = MPCFollower()
        path = straight()
        a = mpc.follow(path, (1.0, 0.4, 0.0), 1.0, 0.0, cfg, now=0.0)
        b = mpc.follow(path, (1.0, 0.4, 0.0), 1.0, a.steer, cfg, now=0.02)
        self.assertLessEqual(abs(b.steer - a.steer), 3.0 * 0.02 + 1e-6)

    def test_直線で横ずれが収束する(self):
        cross, _ = run(straight(), (0.0, 0.3, 0.0), self.cfg)
        self.assertLess(abs(cross[-1]), 0.01)
        self.assertGreater(cross[0], 0.25)         # 左にずれていれば正

    def test_周回を内外へ偏らず回る(self):
        path = _line(stadium(r=1.0, straight=4.0), closed=True, v=1.5)
        t = path.xy[1] - path.xy[0]
        cross, _ = run(path, (path.xy[0, 0], path.xy[0, 1], math.atan2(t[1], t[0])),
                       self.cfg, v=1.5, t=12.0)
        self.assertLess(np.max(np.abs(cross)), 0.05)        # 直線→半円の入りの一瞬を含む

    def test_舵レートと舵角の制約を守る(self):
        cfg = self.cfg._replace(steer_rate=3.0)
        _, st = run(straight(), (0.0, 1.0, 0.0), cfg, dt=cfg.dt)
        self.assertLessEqual(np.max(np.abs(st)), cfg.max_steer + 1e-9)
        self.assertLessEqual(np.max(np.abs(np.diff(st))), cfg.steer_rate * cfg.dt + 1e-6)

    def test_開経路の終端で舵が暴れない(self):
        _, st = run(straight(3.0, 1.0), (2.0, 0.0, 0.0), self.cfg, v=1.0, t=3.0)
        self.assertLess(np.max(np.abs(st)), 0.05)

    def test_舵の効きを通した指令を返す(self):
        sm = SteerMap(servo_gain=0.5)
        a = MPCFollower().follow(straight(), (0.0, 0.03, 0.0), 2.0, 0.0,
                                 self.cfg._replace(steer_map=sm, servo_gain=0.5, max_steer=1.0))
        b = MPCFollower().follow(straight(), (0.0, 0.03, 0.0), 2.0, 0.0,
                                 self.cfg._replace(max_steer=1.0))
        # 効きが半分なら、同じ実効舵角のために指令は2倍（左にずれているので右＝負）
        self.assertLess(b.steer, 0.0)
        self.assertAlmostEqual(a.steer, 2.0 * b.steer, delta=abs(b.steer) * 0.05)

    def test_計算時間(self):
        path = _line(stadium(), closed=True, v=2.0)
        mpc = MPCFollower()
        mpc.follow(path, (0.0, -1.0, 0.0), 2.0, 0.0, self.cfg)
        t0 = time.perf_counter()
        for _ in range(50):
            mpc.follow(path, (0.0, -0.9, 0.1), 2.0, 0.0, self.cfg)
        self.assertLess((time.perf_counter() - t0) / 50, 0.005)

    def test_同じ時刻に2回呼んでも履歴は1つしか進まない(self):
        """回避経路へ乗り換えた周期は `follow` を2回呼ぶ。以前は「呼ぶたびに1周期進む」並びで、
        2回目で履歴が2つ進み、遅延の予測がずれた。"""
        cfg = MPCConfig(wheelbase=L, delay_s=0.15)
        path = straight()
        mpc = MPCFollower()
        for k in range(5):
            mpc.follow(path, (k * 0.2, 0.2, 0.0), 2.0, 0.0, cfg, now=1.0 + 0.1 * k)
        n = len(mpc._sent)
        a = mpc.follow(path, (1.0, 0.2, 0.0), 2.0, 0.0, cfg, now=1.5)
        b = mpc.follow(path, (1.0, 0.2, 0.0), 2.0, 0.0, cfg, now=1.5)
        self.assertEqual(len(mpc._sent), min(n + 1, len(mpc._sent)))
        self.assertEqual(sum(1 for t, _ in mpc._sent if abs(t - 1.5) < 1e-9), 1)
        self.assertAlmostEqual(a.steer, b.steer, places=6)

    def test_履歴は時刻で持ち遅延より古いものは捨てる(self):
        cfg = MPCConfig(wheelbase=L, delay_s=0.06)
        path = straight()
        mpc = MPCFollower()
        for k in range(20):                        # 50Hz で呼ぶ
            mpc.follow(path, (k * 0.04, 0.1, 0.0), 2.0, 0.0, cfg, now=k * 0.02)
        ages = [19 * 0.02 - t for t, _ in mpc._sent]
        from raspi.nav.mpc import SENT_KEEP_MARGIN_S
        self.assertTrue(all(a < 0.06 + SENT_KEEP_MARGIN_S + 1e-6 for a in ages))
        self.assertGreaterEqual(len(mpc._sent), 3)

    def test_50Hzで呼んでも収束する(self):
        cfg = MPCConfig(wheelbase=L, delay_s=0.0)
        mpc = MPCFollower()
        x, y, yaw, steer = 0.0, 0.3, 0.0, 0.0
        path = straight()
        for k in range(300):
            pp = mpc.follow(path, (x, y, yaw), 2.0, steer, cfg, now=k * 0.02)
            steer = pp.steer
            x += 2.0 * math.cos(yaw) * 0.02
            y += 2.0 * math.sin(yaw) * 0.02
            yaw += 2.0 / L * math.tan(steer) * 0.02
        self.assertLess(abs(y), 0.02)

    def test_経路の点の間を進んでも舵が振れない(self):
        """★ 経路の上をぴったり走る車には、点と点の間のどこに居ても同じ舵を返す。

        偏差を「最寄りの点」の接線で測ると、点の間（10cm）を進む間に向きの偏差が κ·刻み だけ
        増えて次の点で跳ね戻り、50Hz では舵指令がのこぎり波になる（実機の記録: ヘアピンで
        約 11Hz・±0.05rad。半径 0.55m の円では指令の幅 0.16rad）。経路上へ射影した位置で測る。
        """
        from raspi.nav import raceline as rl
        r = 0.55
        n = int(round(2.0 * math.pi * r / 0.1))
        th = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
        xy = np.c_[r * np.cos(th), r * np.sin(th)]
        path = rl.RaceLine(xy=xy, v=np.full(n, 1.2), kappa=rl.curvature(xy), length=2.0 * math.pi * r)
        cfg = MPCConfig()
        steer = math.atan(cfg.wheelbase / r)
        m = MPCFollower()
        out = []
        for k in range(60):
            a = 0.3 + k * (1.2 * 0.02) / r             # 円の上を 1.2m/s・50Hz で進む（偏差 0）
            pose = (r * math.cos(a), r * math.sin(a), a + math.pi / 2.0)
            out.append(m.follow(path, pose, 1.2, steer, cfg, now=k * 0.02).steer)
        out = np.asarray(out[5:])
        self.assertLess(out.max() - out.min(), 0.005)
        self.assertAlmostEqual(float(out.mean()), steer, delta=0.02)

    def test_舵レートは車両のCOMMANDの制限を使う(self):
        """planner の MPC は `[safety] cmd_steer_rate_limit_rad_s`（実機の舵がランプする速さ）を舵レートの制約にする。
        0（制限なし）なら大きな値にして、舵が止まらない。"""
        from dataclasses import replace
        from raspi.auto import slam2d_raceline as sr
        from raspi.auto.registry import merged_params
        from raspi.core.vehicle import Vehicle
        from raspi.nav.mpc import NO_STEER_RATE_LIMIT, steer_rate_for
        p = merged_params("slam2d_route", {})
        veh = replace(Vehicle.load(), cmd_steer_rate_limit_rad_s=3.5)
        self.assertEqual(sr.mpc_config(p, veh).steer_rate, 3.5)
        self.assertEqual(steer_rate_for(0.0), NO_STEER_RATE_LIMIT)

    def test_plannerの切替パラメータ(self):
        keys = {s.key for s in PLANNERS["slam2d_raceline"].params}
        self.assertIn("ctrl_mode", keys)
        self.assertEqual(merged_params("slam2d_raceline", {})["ctrl_mode"], 1.0)   # 既定は MPC


class TestSpeedDependentDelay(unittest.TestCase):
    """車速で延びる遅れ（`MPCConfig.delay_per_speed`）。"""

    def _one(self, cfg, v):
        mpc = MPCFollower()
        out = None
        for k in range(6):                         # 指令の履歴が遅延補償に効くよう何回か呼ぶ
            out = mpc.follow(straight(v=v), (k * 0.1 * v, 0.15, 0.05), v, 0.02, cfg, now=0.1 * k)
        return out.steer

    def test_同じ車速の一定の遅れと同じ舵を出す(self):
        base = MPCConfig(wheelbase=L, delay_s=0.045, dist_tau_s=0.0)
        slope = base._replace(delay_per_speed=0.011, delay_ref_speed=1.0)
        for v in (0.8, 1.0, 2.5, 4.0):
            fixed = base._replace(delay_s=0.045 + 0.011 * max(0.0, v - 1.0))
            self.assertAlmostEqual(self._one(slope, v), self._one(fixed, v), places=9, msg=f"v={v}")

    def test_基準の車速以下と傾き0は今までと同じ(self):
        base = MPCConfig(wheelbase=L, delay_s=0.045, dist_tau_s=0.0)
        self.assertEqual(self._one(base._replace(delay_per_speed=0.011), 0.9), self._one(base, 0.9))
        self.assertEqual(self._one(base._replace(delay_per_speed=0.0), 4.0), self._one(base, 4.0))

    def test_実際の遅れが車速で延びる車で横偏差が減る(self):
        """車の舵は指令から `0.045 + 0.02·(v−1)` 遅れて効く（4m/s で 0.105s）。一定の遅れを見込む MPC は
        S 字で遅れを取り返せず、車速で延ばすと横偏差が減る。"""
        from raspi.nav.delay import steer_delay_at

        def closed_loop(cfg, v=4.0, dt=0.01, t=6.0):
            n = 400
            s = np.arange(n) * 0.05
            xy = np.c_[s, 0.35 * np.sin(s / 1.6)]     # 曲率の大きな S 字
            path = _line(xy, closed=False, v=v)
            mpc = MPCFollower()
            x, y, yaw = 0.0, 0.0, math.atan2(xy[1, 1] - xy[0, 1], xy[1, 0] - xy[0, 0])
            true_delay = steer_delay_at(0.045, 0.02, 1.0, v)
            queue: list[tuple[float, float]] = []
            steer_eff, err = 0.0, []
            for k in range(int(t / dt)):
                now = k * dt
                if k % 2 == 0:                      # 50Hz で指令
                    pp = mpc.follow(path, (x, y, yaw), v, steer_eff, cfg, now=now)
                    queue.append((now + true_delay, pp.steer))
                    err.append(abs(pp.cross_track))
                while queue and queue[0][0] <= now:
                    steer_eff = queue.pop(0)[1]
                x += v * math.cos(yaw) * dt
                y += v * math.sin(yaw) * dt
                yaw += v / L * math.tan(steer_eff) * dt
                if x > s[-1] - 2.0:
                    break
            return float(np.sqrt(np.mean(np.square(err[50:]))))

        fixed = MPCConfig(wheelbase=L, delay_s=0.045, dist_tau_s=0.0, max_steer=0.47)
        speed = fixed._replace(delay_per_speed=0.02, delay_ref_speed=1.0)
        e_fixed, e_speed = closed_loop(fixed), closed_loop(speed)
        self.assertLess(e_speed, 0.8 * e_fixed, f"一定 {e_fixed:.4f}m・車速で延ばす {e_speed:.4f}m")

    def test_plannerは車両の傾きを渡す(self):
        from dataclasses import replace
        from raspi.auto import slam2d_raceline as sr
        from raspi.core.vehicle import Vehicle
        p = merged_params("slam2d_route", {})
        veh = replace(Vehicle.load(), yaw_lag_s_per_m_s=0.011, yaw_lag_ref_speed_m_s=1.0)
        cfg = sr.mpc_config(p, veh)
        self.assertEqual((cfg.delay_per_speed, cfg.delay_ref_speed), (0.011, 1.0))
        self.assertEqual(sr.mpc_config(p, Vehicle.load()).delay_per_speed, Vehicle.load().yaw_lag_s_per_m_s)

    def test_上限の車速より上では延ばさない(self):
        from raspi.nav.delay import steer_delay_at
        self.assertAlmostEqual(steer_delay_at(0.045, 0.011, 1.0, 5.0, 4.0), 0.045 + 0.033)
        self.assertAlmostEqual(steer_delay_at(0.045, 0.011, 1.0, 3.0, 4.0), 0.045 + 0.022)
        self.assertAlmostEqual(steer_delay_at(0.045, 0.011, 1.0, 5.0), 0.045 + 0.044)   # 上限なし
        base = MPCConfig(wheelbase=L, delay_s=0.045, dist_tau_s=0.0)
        capped = base._replace(delay_per_speed=0.011, delay_max_speed=4.0)
        self.assertAlmostEqual(self._one(capped, 5.0), self._one(base._replace(delay_s=0.078), 5.0), places=9)


if __name__ == "__main__":
    unittest.main()


class TestDisturbanceObserver(unittest.TestCase):
    """モデルに無いずれの推定（`MPCConfig.dist_tau_s`、`MPCFollower._observe`）。"""

    def test_lateral_drift_is_estimated_and_cancelled(self):
        """車が横へ一定の角度 β で流れる（後輪の横すべり）なら、推定がβに近づき、横偏差が残らない。"""
        beta = 0.04
        path = straight(30.0)
        cfg = MPCConfig()
        mpc = MPCFollower()
        x, y, yaw, steer, v, dt = 0.0, 0.0, 0.0, 0.0, 2.0, 0.02
        cross = []
        for k in range(int(8.0 / dt)):
            pp = mpc.follow(path, (x, y, yaw), v, steer, cfg, now=k * dt)
            steer = pp.steer
            x += v * (math.cos(yaw) - beta * math.sin(yaw)) * dt
            y += v * (math.sin(yaw) + beta * math.cos(yaw)) * dt
            yaw += v / L * math.tan(steer) * dt
            cross.append(pp.cross_track)
        self.assertAlmostEqual(mpc.slip, beta, delta=0.01)
        self.assertLess(abs(np.mean(cross[-50:])), 0.01)

    def test_rebuilt_path_is_not_compared(self):
        """毎回作り直す経路（同じ形でも別の配列）では推定しない。★`id()` で比べていた頃は、解放された前の配列の
        id を新しい配列が再利用すると、別の経路に対する偏差の差を「ずれ」として推定に入れえた。"""
        from raspi.nav.raceline import RaceLine
        cfg = MPCConfig()
        mpc = MPCFollower()
        base = np.c_[np.arange(200) * 0.05, np.zeros(200)]
        kap, v = np.zeros(200), np.full(200, 2.0)
        for k in range(100):
            xy = base.copy()
            xy[:, 1] += 0.004 * k                      # 作り直すたびに横へずらす（前の配列を手放すと同じ id になりやすい）
            path = RaceLine(xy=xy, v=v, kappa=kap, length=9.95, closed=False)
            mpc.follow(path, (1.0, 0.0, 0.0), 2.0, 0.0, cfg, now=k * 0.02)
            del path, xy
        self.assertEqual((mpc.slip, mpc.dkappa), (0.0, 0.0))


class TestDisturbanceObserverNaN(unittest.TestCase):
    """B-6: 外乱オブザーバに NaN が1回入っても、推定が上限値（`max(-M, min(M, nan))` は +M）に張り付かない。"""

    def _run(self, bad_at, field):
        path = straight(30.0)
        cfg = MPCConfig()
        mpc = MPCFollower()
        x, y, yaw, steer, v, dt = 0.0, 0.02, 0.0, 0.0, 2.0, 0.02
        for k in range(int(3.0 / dt)):
            s_in, v_in, pose = steer, v, (x, y, yaw)
            if k == bad_at:
                if field == "steer":
                    s_in = float("nan")
                elif field == "speed":
                    v_in = float("nan")
                else:
                    pose = (x, float("nan"), yaw)
            try:
                pp = mpc.follow(path, pose, v_in, s_in, cfg, now=k * dt)
            except ValueError:
                pp = None                           # 車速の NaN は注視点の計算で例外（planner が制動に読み替える）
            if pp is not None and math.isfinite(pp.steer):
                steer = pp.steer
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            yaw += v / L * math.tan(steer) * dt
        return mpc

    def test_nan_input_does_not_pin_the_estimate(self):
        from raspi.nav.mpc import DKAPPA_MAX, SLIP_MAX
        for field in ("steer", "speed", "pose"):
            mpc = self._run(50, field)
            self.assertTrue(math.isfinite(mpc.slip) and math.isfinite(mpc.dkappa), field)
            self.assertLess(abs(mpc.dkappa), 0.5 * DKAPPA_MAX, field)
            self.assertLess(abs(mpc.slip), 0.5 * SLIP_MAX, field)

    def test_one_nan_does_not_keep_the_car_turning(self):
        """★舵・姿勢の NaN 1回で、指令の履歴が NaN に汚れて舵の上限を出し続けていた（調査で見つけた）。
        NaN の周期は NaN（planning_node が制動に読み替える）か有限の舵で、その後は経路に戻る。"""
        for field in ("steer", "pose"):
            path = straight(30.0)
            cfg = MPCConfig()
            mpc = MPCFollower()
            x, y, yaw, steer, v, dt = 0.0, 0.02, 0.0, 0.0, 2.0, 0.02
            for k in range(int(3.0 / dt)):
                s_in, pose = steer, (x, y, yaw)
                if k == 50:
                    s_in, pose = (float("nan"), pose) if field == "steer" else (s_in, (x, float("nan"), yaw))
                pp = mpc.follow(path, pose, v, s_in, cfg, now=k * dt)
                if k == 50:
                    self.assertFalse(math.isfinite(pp.steer) and abs(pp.steer) > 0.3, field)
                if math.isfinite(pp.steer):
                    steer = pp.steer
                x += v * math.cos(yaw) * dt
                y += v * math.sin(yaw) * dt
                yaw += v / L * math.tan(steer) * dt
            self.assertLess(abs(y), 0.02, field)

    def test_non_finite_estimate_is_reset_to_zero(self):
        mpc = MPCFollower()
        mpc.slip, mpc.dkappa = float("nan"), float("inf")
        path = straight(30.0)
        with self.assertLogs("surge.nav", level="WARNING"):
            mpc.follow(path, (1.0, 0.0, 0.0), 2.0, 0.0, MPCConfig(), now=0.0)
        self.assertEqual((mpc.slip, mpc.dkappa), (0.0, 0.0))


class TestTrackMatchesFollow(unittest.TestCase):
    """P-5: MPC は Pure Pursuit を丸ごと回さず `track()` だけを使う。添字・横偏差・速度・残りは
    `follow()` と同じ値、MPC が解けないときの舵は `follow()` の舵と同じであること。"""

    def test_track_and_steer_reproduce_follow(self):
        import random

        from raspi.nav.purepursuit import PursuitConfig, follow, pursuit_of, steer_of, track
        rng = random.Random(0)
        for path in (_line(stadium(r=1.0, straight=4.0)), straight(10.0)):
            for ff, prev in ((0.0, None), (0.7, 0.4)):
                cfg = PursuitConfig(ff_gain=ff, speed_preview_s=prev,
                                    steer_map=SteerMap(gain=1.03, cubic=-0.2, understeer=0.002))
                for _ in range(200):
                    j = rng.randrange(len(path))
                    pose = (path.xy[j, 0] + rng.uniform(-0.3, 0.3), path.xy[j, 1] + rng.uniform(-0.3, 0.3),
                            rng.uniform(-math.pi, math.pi))
                    v, st, hint = rng.uniform(0, 4), rng.uniform(-0.4, 0.4), rng.choice([-1, j])
                    tr = track(path, pose, v, st, cfg, hint=hint)
                    self.assertEqual(pursuit_of(tr, steer_of(path, tr, v, cfg)),
                                     follow(path, pose, v, st, cfg, hint=hint))

    def test_mpc_reports_the_pure_pursuit_index_and_speed(self):
        from raspi.nav.purepursuit import PursuitConfig, follow
        path = _line(stadium(r=1.0, straight=4.0), v=1.7)
        cfg = MPCConfig(speed_preview_s=0.3)
        pcfg = PursuitConfig(wheelbase=cfg.wheelbase, max_steer=cfg.max_steer, delay_s=cfg.delay_s,
                             speed_preview_s=cfg.speed_preview_s, steer_map=cfg.steer_map)
        mpc = MPCFollower()
        for k, yaw in enumerate((0.05, 0.1, 1.5)):          # 最後は向きのずれが範囲外 → Pure Pursuit の舵
            pose = (1.0, -0.95, yaw)
            got = mpc.follow(path, pose, 2.0, 0.02, cfg, hint=10, now=k * 0.02)
            pp = follow(path, pose, 2.0, 0.02, pcfg, hint=10)
            self.assertEqual((got.index, got.cross_track, got.speed, got.remaining),
                             (pp.index, pp.cross_track, pp.speed, pp.remaining))
        self.assertTrue(mpc.fallback)
        self.assertEqual(got, pp)


class TestDisturbanceObserverScanCorrection(unittest.TestCase):
    """横すべりは、点群で直した姿勢の跳びにしか現れない（推測航法は車体の向きに進む）。`plan()` と `tick()` が
    同じ時刻に呼ぶと、以前はその跳びが「時間差 0」で毎回捨てられ、推定が 0 のまま動かなかった
    （toyota2・slam2d_route の sim.bench、2026-12-08。直してラップ平均 9.8 → 8.0s）。"""

    def test_slip_seen_only_through_scan_corrections_is_estimated(self):
        beta, v, dt = 0.04, 2.0, 0.02
        path = straight(40.0)
        cfg = MPCConfig()
        mpc = MPCFollower()
        x_true = y_true = 0.0
        x_dr, y_dr = 0.0, 0.0                       # 推測航法（向きに進むだけ。横すべりを知らない）
        for k in range(int(6.0 / dt)):
            now = k * dt
            x_true += v * dt
            y_true += v * beta * dt
            x_dr += v * dt
            mpc._observe(path, (x_dr, y_dr, 0.0), v, 0.0, cfg, now, -1)        # tick（推測航法）
            if k % 5 == 0:                                                      # 点群が来た: 姿勢を直す
                x_dr, y_dr = x_true, y_true
                mpc._observe(path, (x_dr, y_dr, 0.0), v, 0.0, cfg, now, -1)    # plan（同じ時刻）
        self.assertAlmostEqual(mpc.slip, beta, delta=0.01)
