"""`raspi/nav/overtake.py`（Frenet 格子・時間の軸を持たない静的な部分経路で追い抜く一時経路）のテスト。

半径5mの円周コース（反時計回り、道幅は `room` で与える）で確かめる:

- 経路の上に何も無ければ "clear"（何もしない）
- 静止物は横へ避け、車体＋余裕が重ならない。避ける間に速度を抑えない
- 前を同じ向きに走る遅い車は、追いつくまでに相手が進むぶん箱を伸ばして抜く（車間の変化率だけを使う）
- 窓の中で抜き切れない追い抜きは始めない。今は自車より速い相手も消さずに付いていく
- 道幅が足りなければ "blocked" で、付いていく相手（`lead`）を返す
- 後ろの車は数えない。もう並んでいる車は、今より近づかなければ塞がない
- 横へずれた途中から引き直しても、前の計画の上に居れば形が連続する
- 計算時間（Mac で数 ms）
- 格子で通れないときの QP の候補: スプラインの線形式と評価の一致・QP の解法（KKT・C 版との一致）・壁に沿って戻る形（`TestQp`）
"""

import math
import time
import unittest


import numpy as np

from raspi.nav import overtake as ot
from raspi.nav.obstacles import Obstacle
from raspi.nav.raceline import RaceLine, curvature

R = 5.0


def _ring(v=3.0) -> RaceLine:
    n = int(2 * math.pi * R / 0.1)
    a = np.arange(n) * 2 * math.pi / n
    xy = np.column_stack([R * np.cos(a), R * np.sin(a)])
    return RaceLine(xy=xy, v=np.full(n, v), kappa=curvature(xy), length=2 * math.pi * R)


def _cfg(**kw) -> ot.OvertakeConfig:
    base = dict(half_width=0.09, front=0.30, rear=0.07, kappa_max=math.tan(0.47) / 0.23,
                a_brake=3.0, a_accel=3.0)
    base.update(kw)
    return ot.OvertakeConfig(**base)


def _room(path, half=0.7):
    keep = 0.09 + 0.05
    return (np.full(len(path), half - keep), np.full(len(path), half - keep))


def _at(path, s, d=0.0, r=0.10, vx_along=0.0):
    """経路の始点から弧長 s・横 d の円柱（経路に沿った速度 vx_along）。"""
    a = s / R
    rr = R - d                    # 反時計回りなので左（+d）は内側
    x, y = rr * math.cos(a), rr * math.sin(a)
    t = (-math.sin(a), math.cos(a))
    ang = np.linspace(-math.pi / 2, math.pi / 2, 9) + math.atan2(-t[1], -t[0])   # 後ろから来る車に見える半周
    pts = np.column_stack([x + r * np.cos(ang), y + r * np.sin(ang)])
    return Obstacle(x, y, r, len(pts), pts, vx_along * t[0], vx_along * t[1])


def _plan(path, obs, v_now=3.0, pose=None, prev=None, half=0.7, **kw):
    pose = pose or (R, 0.0, math.pi / 2)
    return ot.plan(path, 0, pose, v_now, path.v, 6.0, _room(path, half), obs, _cfg(**kw), prev=prev)


def _min_gap(path, res, obs: Obstacle, cfg):
    """選んだ候補の車体（base_link から前後・半幅）と、静止物の点との最小距離 [m]。"""
    seg = np.hypot(*np.diff(np.vstack([path.xy, path.xy[:1]]), axis=0).T)
    s_cum = np.concatenate([[0.0], np.cumsum(seg[:-1])])
    pl = ot.build(path, 0, res.cand, s_cum, None)
    xy = pl.path.xy
    t = np.gradient(xy, axis=0)
    t /= np.hypot(*t.T)[:, None]
    best = math.inf
    for i in range(0, 120):
        c, s = t[i]
        for fx in np.linspace(-cfg.rear, cfg.front, 8):
            for fy in (-cfg.half_width, cfg.half_width):
                px = xy[i, 0] + fx * c - fy * s
                py = xy[i, 1] + fx * s + fy * c
                best = min(best, float(np.hypot(obs.pts[:, 0] - px, obs.pts[:, 1] - py).min()))
    return best


class TestOvertake(unittest.TestCase):
    def test_clear_when_nothing_on_the_line(self):
        path = _ring()
        self.assertEqual(_plan(path, []).status, "clear")
        self.assertEqual(_plan(path, [_at(path, 4.0, d=0.6)]).status, "clear")

    def test_static_obstacle_is_avoided_with_margin_at_full_speed(self):
        path = _ring()
        o = _at(path, 4.0)
        res = _plan(path, [o])
        self.assertEqual(res.status, "avoid")
        self.assertGreater(abs(res.cand.dT), 0.09 + 0.10 + 0.10 - 0.02)
        self.assertGreater(_min_gap(path, res, o, _cfg()), 0.08)

    def test_late_obstacle_uses_a_short_entry(self):
        # 1.2m 手前で見つけても、曲がれる限界の内側の短い入り方で避けられる（下げた速度で）
        path = _ring(v=2.0)
        res = _plan(path, [_at(path, 1.6)], v_now=2.0)
        self.assertEqual(res.status, "avoid")

    def test_slower_car_is_overtaken_with_longer_side_by_side(self):
        path = _ring()
        static = _plan(path, [_at(path, 3.0, r=0.09)])
        mover = _plan(path, [_at(path, 3.0, r=0.09, vx_along=1.5)])
        self.assertEqual(mover.status, "avoid")
        # 抜く間に相手が進むので、並ぶ区間の終わりは静止物より先
        self.assertGreater(mover.cand.S2, static.cand.S2 + 0.5)

    def test_narrow_road_is_blocked_and_reports_the_lead(self):
        """道幅が足りなければ横へ出ない。前の相手に付いていく（線のまま付いていく候補が通れれば "clear"）相手を
        `lead` で返す。"""
        path = _ring()
        o = _at(path, 3.0, vx_along=1.0)
        res = _plan(path, [o], half=0.25)
        self.assertIn(res.status, ("blocked", "clear"))
        self.assertIsNotNone(res.lead)
        self.assertGreater(res.lead.u, 0.5)

    def test_car_behind_is_ignored(self):
        # 後ろから速い車が来ても、こちらの計画は塞がない（止まって避けない）
        path = _ring()
        self.assertEqual(_plan(path, [_at(path, -0.3, vx_along=4.0)]).status, "clear")

    def test_car_alongside_inside_the_margin_does_not_block(self):
        # 横 5cm（余裕 10cm の内側）に並んでいる車がいても、今より近づかない候補は通れる
        path = _ring()
        o = _at(path, 0.1, d=-(0.09 + 0.05 + 0.09), r=0.09)
        res = _plan(path, [o])
        self.assertIn(res.status, ("clear", "avoid"))

    def test_hairpin_obstacle_is_projected_onto_its_own_branch(self):
        # U 字（直線 → 半径 0.3m の折り返し → 直線）。折り返した先の線の上の物は、足元の横（反対の枝）
        # ではなく、経路に沿って先の位置として出る
        a = np.linspace(-math.pi / 2, math.pi / 2, 10)
        xy = np.vstack([np.column_stack([np.arange(-2.0, 0.0, 0.1), np.full(20, -0.3)]),
                        np.column_stack([0.3 * np.cos(a), 0.3 * np.sin(a)]),
                        np.column_stack([np.arange(0.0, -2.0, -0.1), np.full(20, 0.3)])])
        path = RaceLine(xy=xy, v=np.full(len(xy), 2.0), kappa=curvature(xy, False),
                        length=float(np.hypot(*np.diff(xy, axis=0).T).sum()), closed=False)
        from raspi.nav.centerline import normals
        nrm = normals(xy)
        order = np.arange(len(xy))
        s_rel = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]) - 1.9
        o = Obstacle(-0.2, 0.3, 0.05, 5, np.array([[-0.2, 0.25], [-0.2, 0.3], [-0.2, 0.35]]))
        tr = ot.frenet_tracks(path, order, s_rel, nrm, [o])
        far = [t for t in tr if t.s_lo > 1.0]
        self.assertTrue(far, tr)
        self.assertLess(abs(0.5 * (far[0].d_lo + far[0].d_hi)), 0.1)

    def test_replanning_on_the_previous_plan_is_continuous(self):
        path = _ring()
        o = _at(path, 5.0)
        r1 = _plan(path, [o])
        # 前の計画どおり 1m 進んだ位置から引き直す
        d, d1, _ = r1.cand.at(1.0)
        a = 1.0 / R
        pose = ((R - d) * math.cos(a), (R - d) * math.sin(a), a + math.pi / 2 + math.atan(d1))
        r2 = ot.plan(path, 10, pose, 3.0, path.v, 6.0, _room(path), [o], _cfg(), prev=r1.cand)
        self.assertEqual(r2.status, "avoid")
        for x in (0.3, 1.0, 2.0):
            self.assertAlmostEqual(r2.cand.at(x)[0], r1.cand.at(1.0 + x)[0], delta=0.01)

    def test_fast_enough(self):
        path = _ring()
        obs = [_at(path, 4.0), _at(path, 7.0, d=-0.3, vx_along=1.0)]
        _plan(path, obs)
        t0 = time.perf_counter()
        for _ in range(10):
            _plan(path, obs)
        ms = (time.perf_counter() - t0) * 100.0
        self.assertLess(ms, 15.0, f"{ms:.1f}ms")


class TestBuild(unittest.TestCase):
    def test_path_behind_the_car_follows_its_heading(self):
        """★ 向きが線とずれた途中（横へ出る・戻る）で作り直しても、車の位置で経路が折れない。後ろを一定の横ずれに
        していた頃は、車の位置の 3 点の曲率が向きのずれ ÷ 点の間隔（0.3 ÷ 0.1m）ほど跳ね、曲率の確かめで候補が落ちて
        「仕掛けては blocked」を繰り返した（sim.bench --mover）。"""
        path = _ring()
        seg = np.hypot(*np.diff(np.vstack([path.xy, path.xy[:1]]), axis=0).T)
        s_cum = np.concatenate([[0.0], np.cumsum(seg[:-1])])
        cand = ot.Cand(0.0, 0.2, 0.3, 0.0, 0.0, 2.0, 2.0, 1.0)      # 横 0.2m・向き tan 0.3 から線へ戻る
        pl = ot.build(path, 0, cand, s_cum, None)
        n = len(path)
        near = [(k % n) for k in range(-2, 3)]
        # 候補そのものの曲率（Frenet の近似）と同じくらい: 元の線 1/R に、戻る 5 次式の d'' のぶん
        d, _, dd = ot._profile(np.array([0.0, 0.1, 0.2]), *(np.array([v]) for v in cand[1:8]))
        k_cand = 1.0 / R / (1.0 - 0.2 / R) + float(np.abs(dd).max())
        self.assertLess(float(np.abs(pl.path.kappa[near]).max()), 1.5 * k_cand)

    def test_long_candidate_past_half_the_lap_does_not_fold(self):
        """★候補が周長の半分より先まで続いても、先の点を「車の後ろ」と取り違えない。x を ±L/2 で折り返して出して
        いた頃は、半分より先の点に車の後ろの横ずれが入り、その先で 0 へ跳ねて曲率が限界の 2.5〜4.7 倍になった
        （QP の候補は終わりの小さな残りのぶん長く、周 15m の自宅コースで「曲率 465%」→ 間に合わず障害物に当たった）。"""
        path = _ring()
        seg = np.hypot(*np.diff(np.vstack([path.xy, path.xy[:1]]), axis=0).T)
        s_cum = np.concatenate([[0.0], np.cumsum(seg[:-1])])
        cand = ot.Cand(0.0, 0.1, 0.05, 0.0, 0.25, 2.0, 13.0, 5.0)    # 終わりは 18m 先（周 31.4m の半分より先）
        pl = ot.build(path, 0, cand, s_cum, None)
        ahead = slice(0, 200)                                         # 車から 20m 先まで（後ろの点は確かめに使わない）
        off = np.hypot(*(pl.path.xy - path.xy).T)[ahead]
        self.assertLess(float(np.abs(np.diff(off)).max()), 0.02)      # 入る 5 次式の傾き（約 0.12）ぶんまで
        self.assertLess(float(np.abs(pl.path.kappa[ahead]).max()), 2.0 / R)
        self.assertGreater(float(off[150]), 0.05)                     # 15m 先はまだ戻っている途中                     # 15m 先はまだ戻っている途中


class TestClosingRate(unittest.TestCase):
    """`plan_static`: その瞬間の障害物の位置と、経路に沿って進む速さ（車間の変化率）だけで引く。"""

    def setUp(self):
        self.path = _ring()

    def test_car_we_cannot_catch_is_followed_not_dropped(self):
        """今は自車より速い相手も消さず、横へ出ずに付いていく（カーブで減速する相手に追突しない）。"""
        res = _plan(self.path, [_at(self.path, 2.0, vx_along=5.0)])
        self.assertEqual(res.status, "blocked")
        self.assertAlmostEqual(res.lead.u, 5.0, delta=0.05)

    def test_lead_is_the_nearest_obstacle_on_the_line(self):
        """線の上に複数居るとき、付いていく・止まる相手（`lead`）は経路に沿っていちばん近い物。★障害物は点の数の
        多い順に並ぶ（`obstacles.detect`）ので、遠くの大きな物が先に来ても近い物を返す（遠い物を返すと、
        "blocked" のとき近い物の手前で減速しない — `Slam2dRaceLine._overtake_hit`）。"""
        near = _at(self.path, 1.5, vx_along=5.0)
        far = _at(self.path, 4.0, r=0.3)
        for obs in ([far, near], [near, far]):
            res = _plan(self.path, obs, half=0.25)
            self.assertIsNotNone(res.lead)
            self.assertIs(res.lead.src, near)

    def test_slower_car_is_stretched_by_the_closing_rate(self):
        """前を進む相手は、追いつくまでに進むぶん先まで塞ぐ。抜き切るまで横に居る（戻るのが静止物より先）。"""
        a = _plan(self.path, [_at(self.path, 3.0)])
        b = _plan(self.path, [_at(self.path, 3.0, vx_along=1.5)])
        self.assertEqual(b.status, "avoid")
        self.assertGreater(b.cand.S2, a.cand.S2 + 1.0)

    def test_pass_that_cannot_finish_in_the_room_is_not_started(self):
        """横の道幅が途中で尽き、その手前で相手の前に出られないなら横へ出ない（"blocked" で付いていく）。"""
        n = len(self.path)
        s = np.arange(n) * self.path.length / n
        room_l = np.where(s > 7.0, 0.15, 0.7)
        room_r = room_l.copy()
        pose = (R, 0.0, math.pi / 2)
        res = ot.plan(self.path, 0, pose, 3.0, self.path.v, 6.0, (room_l, room_r),
                             [_at(self.path, 3.0, vx_along=1.5)], _cfg())
        self.assertEqual(res.status, "blocked")
        self.assertIsNotNone(res.lead)
        self.assertAlmostEqual(res.lead.u, 1.5, delta=0.05)
        self.assertAlmostEqual(res.lead.s_lo, 3.0 - 0.10, delta=0.08)   # 返す相手は実際の位置
        # 止まっている物なら同じ道幅で避けられる
        res2 = ot.plan(self.path, 0, pose, 3.0, self.path.v, 6.0, (room_l, room_r),
                              [_at(self.path, 3.0)], _cfg())
        self.assertEqual(res2.status, "avoid")

    def test_unseen_depth_is_added_behind_the_visible_face(self):
        """見えているのは手前の面だけ。奥へ `opp_length` の厚みを足して、その先で戻る。"""
        cfg = _cfg()
        res = _plan(self.path, [_at(self.path, 4.0)])
        self.assertEqual(res.status, "avoid")
        self.assertGreaterEqual(res.cand.S2, 4.0 - 0.10 + cfg.opp_length + cfg.margin_long - cfg.rear - 0.25)


class TestTimedOpponent(unittest.TestCase):
    """動く相手は「今の速さ比 r のまま線に沿って進む」とし、自車がそこへ着く時刻の位置で照らす（`_motion`）。"""

    def test_opponent_slows_where_the_line_slows(self):
        # 線の速度が s<2 で 2m/s、s≥2 で 1m/s。r=0.5 なら s=0→2 に 2 秒、2→3 に 2 秒
        s_g = np.linspace(-1.0, 10.0, 1101)
        v_g = np.where(s_g < 2.0, 2.0, 1.0)
        mo = ot._motion(0.0, 0.5, s_g, v_g)
        self.assertAlmostEqual(float(ot._opp_rear(mo, 0.0)), 0.0, delta=1e-9)
        self.assertAlmostEqual(float(ot._opp_rear(mo, 2.0)), 2.0, delta=0.02)
        self.assertAlmostEqual(float(ot._opp_rear(mo, 4.0)), 3.0, delta=0.02)
        # 表の先も最後の速さのまま進む（止まらない）
        self.assertGreater(float(ot._opp_rear(mo, 30.0)), 10.0)

    def test_overtake_in_progress_is_kept(self):
        """横へ出て遅い相手を抜いている途中は、続ける候補が通れる限りそれを続ける（時間の差で乗り換えない）。
        続ける候補をわざと損にしても（`_KEEP_BONUS` を負に）選ばれる。静止物だけなら選び直す。"""
        path = _ring()

        def replan(u):
            o = _at(path, 3.0, d=0.2, r=0.09, vx_along=u)
            r1 = _plan(path, [o])
            x = 1.5                                  # 前の計画どおり進み、相手は u·t 進んだ所
            d, d1, _ = r1.cand.at(x)
            a = x / R
            pose = ((R - d) * math.cos(a), (R - d) * math.sin(a), a + math.pi / 2 + math.atan(d1))
            o2 = _at(path, 3.0 + u * x / 3.0, d=0.2, r=0.09, vx_along=u)
            return ot.plan(path, int(round(x / path.length * len(path))), pose, 3.0, path.v, 6.0, _room(path), [o2],
                           _cfg(), prev=r1.cand)

        orig = ot._KEEP_BONUS
        ot._KEEP_BONUS = -10.0
        try:
            moving, still = replan(1.5), replan(0.0)
        finally:
            ot._KEEP_BONUS = orig
        self.assertEqual(moving.status, "avoid")
        self.assertTrue(moving.kept)
        self.assertFalse(still.kept)


class TestLongitudinalModel(unittest.TestCase):
    """前後に出せる加速度は速度プロファイルと同じモデル（横の使い具合 u = v²|κ| ÷ 横の限界 で減る）。"""

    def test_friction_circle_reduces_braking_in_a_corner(self):
        lon = ot._Long(np.array([4.0]), 3.0, 2.5, None)
        self.assertAlmostEqual(float(lon.dec(np.array([2.0]), np.array([0.0]))[0]), 2.5)
        # u = 2²·0.8/4 = 0.8 → 2.5·√(1−0.64) = 1.5
        self.assertAlmostEqual(float(lon.dec(np.array([2.0]), np.array([0.8]))[0]), 1.5, places=6)

    def test_learned_envelope_is_interpolated(self):
        lon = ot._Long(np.array([4.0]), 3.0, 2.5, ((3.0, 2.0, 1.0), (2.6, 2.0, 0.8)))
        # u = 0.25 → 減速の包絡 2.6 と 2.0 の中間
        self.assertAlmostEqual(float(lon.dec(np.array([1.0]), np.array([1.0]))[0]), 2.3, places=6)
        self.assertAlmostEqual(float(lon.acc(np.array([2.0]), np.array([0.0]))[0]), 3.0)

    @unittest.skipIf(ot._NATIVE_LIB is None, "C 版が組めない環境")
    def test_native_speeds_bit_exact(self):
        """候補の速度の C 版（`ot_speeds`）は Python 版とビット一致する（包絡・摩擦円・道のりの形の全部）。"""
        rng = np.random.default_rng(3)
        cfg = _cfg()
        for env in (None, ((3.0, 2.0, 1.0), (2.6, 2.0, 0.8)), ((2.0, 2.0, 2.0), (1.0, 1.0, 0.0))):
            for per_cand in (False, True):
                C, K = 17, 31
                kap = rng.normal(0.0, 0.6, (C, K))
                kap[0, 5] = 0.0
                v_cap = rng.uniform(0.5, 4.0, K)
                a_lat = rng.uniform(2.0, 5.0, K)
                ds = rng.uniform(0.1, 0.3, (C, K - 1)) if per_cand else rng.uniform(0.1, 0.3, K - 1)
                lon = ot._Long(rng.uniform(1.0, 5.0, K), 3.0, 2.5, env)
                for v_now in (0.0, 1.7, 9.0):
                    vc, okc = ot._speeds(kap, v_cap, a_lat, ds, v_now, cfg, lon)
                    saved, ot._NATIVE = ot._NATIVE, None
                    try:
                        vp, okp = ot._speeds(kap, v_cap, a_lat, ds, v_now, cfg, lon)
                    finally:
                        ot._NATIVE = saved
                    self.assertTrue(np.array_equal(vc, vp))
                    self.assertTrue(np.array_equal(okc, okp))


class TestRecordState(unittest.TestCase):
    """`Slam2dRaceLine._record_state`: 追い抜きの判定とアンダーステアの学習を `AutoState` に載せる（記録用）。"""

    def _planner(self, status, lead):
        from types import SimpleNamespace
        us = SimpleNamespace(k=0.0021, ready=True, a_lock=4.8)
        return SimpleNamespace(_ot_status=status, _ot_lead=lead, _avoid_ms=3.456, grip=SimpleNamespace(us=us))

    def test_overtake_and_understeer_are_recorded(self):
        from raspi.auto.slam2d_raceline import Slam2dRaceLine
        from raspi.msgs import AutoState

        lead = ot.Track(s_lo=1.2, s_hi=1.5, d_lo=-0.1, d_hi=0.1, u=0.8, moving=True, src=None)
        st = AutoState(grip={"lat": 5.0})
        p = {"obstacle_avoid": 1.0}
        Slam2dRaceLine._record_state(self._planner("blocked", lead), st, p)
        self.assertEqual(st.overtake, "blocked")
        self.assertEqual((st.ot_lead_s, st.ot_lead_d, st.ot_lead_u), (1.2, 0.0, 0.8))
        self.assertEqual(st.avoid_ms, 3.46)
        self.assertEqual(st.grip["lat"], 5.0)               # 横グリップの学習の値は消さない
        self.assertEqual((st.grip["us_k"], st.grip["us_ready"], st.grip["us_lock"]), (0.0021, 1.0, 4.8))

    def test_overtake_is_empty_when_avoidance_is_off(self):
        from raspi.auto.slam2d_raceline import Slam2dRaceLine
        from raspi.msgs import AutoState

        st = AutoState()
        Slam2dRaceLine._record_state(self._planner("blocked", None), st, {"obstacle_avoid": 0.0})
        self.assertEqual((st.overtake, st.avoid_ms), ("", 0.0))
        self.assertIn("us_k", st.grip)                      # アンダーステアの学習は常に載る


class TestPathLength(unittest.TestCase):
    def test_offset_path_is_longer_on_the_outside(self):
        """横ずれした経路の道のり: カーブの外側（右 = 負、左カーブ κ>0）は (1 − κd) 倍に伸びる。"""
        ds = np.full(10, 0.2)
        kr = np.full(11, 0.5)
        d = np.full((1, 11), -0.4)
        np.testing.assert_allclose(ot._path_ds(ds, kr, d, np.zeros((1, 11)))[0], 0.2 * 1.2)
        np.testing.assert_allclose(ot._path_ds(ds, kr, -d, np.zeros((1, 11)))[0], 0.2 * 0.8)


if __name__ == "__main__":
    unittest.main()


class TestQp(unittest.TestCase):
    """格子で通れないときの QP の候補（`_qp_cands`）と、その部品。"""

    def test_spline_basis_matches_eval(self):
        """制約に使う線形式（`_spline_basis`）と、候補の評価（`_spline_eval`）が同じ形を表す。"""
        rng = np.random.default_rng(0)
        xs = np.linspace(0.0, 5.0, 21)
        ys, s0 = rng.normal(0.0, 0.2, len(xs)), 0.3
        xe = np.linspace(0.05, 4.95, 77)
        (V, v), (V1, v1), (V2, v2), _ = ot._spline_basis(xs, xe)
        d, d1, d2 = ot._spline_eval(ot._spline(xs, ys, s0), xe)
        np.testing.assert_allclose(V @ ys + v * s0, d, atol=1e-9)
        np.testing.assert_allclose(V1 @ ys + v1 * s0, d1, atol=1e-9)
        np.testing.assert_allclose(V2 @ ys + v2 * s0, d2, atol=1e-8)

    def _qp_cases(self, count):
        rng = np.random.default_rng(1)
        for k in range(count):
            n, m = int(rng.integers(3, 12)), int(rng.integers(2, 25))
            L = rng.normal(size=(n, n))
            P = L @ L.T * 0.1 + np.eye(n) * 0.01
            q = rng.normal(size=n)
            A = rng.normal(size=(m, n))
            c = rng.normal(size=m)
            lo, hi = c - rng.uniform(0.0, 1.0, m), c + rng.uniform(0.0, 1.0, m)
            if k % 4 == 0:
                lo[0] = hi[0] = c[0]                                  # 等式の行も混ぜる
            yield P, q, A, lo, hi

    def test_qp_solves_and_detects_infeasible(self):
        P = np.eye(2)
        q = np.array([-1.0, -1.0])
        A = np.array([[1.0, 1.0], [1.0, 0.0]])
        for solve in (ot._qp_solve, ot._qp_solve_py):
            x, viol = solve(P, A, np.array([-10.0, -10.0]), np.array([1.0, 10.0]), q)
            np.testing.assert_allclose(x, [0.5, 0.5], atol=1e-12)     # x1 + x2 ≤ 1 が効く
            self.assertLess(viol, 1e-12)
            A2 = np.array([[1.0, 0.0], [1.0, 0.0]])                   # x1 ≥ 1 と x1 ≤ −1 は両立しない
            _, viol2 = solve(P, A2, np.array([1.0, -10.0]), np.array([10.0, -1.0]), q)
            self.assertEqual(viol2, math.inf)

    def test_qp_solution_satisfies_kkt(self):
        """解けた問題の解は KKT 条件（制約を守る・Px + q = Aᵀλ・効く側の乗数の符号）を満たす = 厳密な最適解。"""
        solved = 0
        for P, q, A, lo, hi in self._qp_cases(200):
            x, viol = ot._qp_solve_py(P, A, lo, hi, q)
            if viol == math.inf:
                continue
            solved += 1
            self.assertLess(viol, 1e-9)
            nrm = np.linalg.norm(A, axis=1)
            Ax = A @ x
            on_lo, on_hi = (Ax - lo) / nrm < 1e-8, (hi - Ax) / nrm < 1e-8
            act = on_lo | on_hi
            lam = np.linalg.lstsq(A[act].T, P @ x + q, rcond=None)[0] if act.any() else np.zeros(0)
            np.testing.assert_allclose(A[act].T @ lam if act.any() else 0.0, P @ x + q, atol=1e-8)
            free = ~(on_lo & on_hi)[act]                              # 等式（両側）は符号を問わない
            self.assertTrue(np.all(lam[free & on_lo[act]] >= -1e-8))
            self.assertTrue(np.all(lam[free & on_hi[act]] <= 1e-8))
        self.assertGreater(solved, 50)

    @unittest.skipIf(ot._NATIVE_LIB is None, "C 版が組めない環境")
    def test_native_qp_matches_python(self):
        """C の `qp_gi` は Python 版と同じ手順。乱数の QP で解と解なしの判定が一致する。"""
        for P, q, A, lo, hi in self._qp_cases(200):
            xc, vc = ot._qp_solve(P, A, lo, hi, q)
            xp, vp = ot._qp_solve_py(P, A, lo, hi, q)
            self.assertEqual(vc == math.inf, vp == math.inf)
            if vc < math.inf:
                np.testing.assert_allclose(xc, xp, atol=1e-9)

    def test_returning_after_the_front_passed_is_not_a_hit(self):
        """★車体の横の端は、相手と前後で重なる区間だけで測る。前端がもう相手の先に居るなら、線へ戻り始めた
        向きのずれ（前端·|d'|）で当たる扱いにしない（車体全体を太らせていた頃は、ここで全部の候補が落ちた）。"""
        cfg = _cfg(margin_lat=0.10, margin_long=0.10)
        tr = ot.Track(0.9, 1.4, -0.05, 0.05, 0.0, False, None)
        x = np.array([1.55, 1.60, 1.65])
        d = np.full((1, 3), 0.25)
        dd = np.full((1, 3), -0.5)                                      # 線へ戻る向き
        hit, _, gap = ot._collide(x, d, dd, [tr], cfg, 0.25)
        self.assertFalse(bool(hit[0]))
        self.assertGreater(float(gap[0]), 0.0)

    def test_qp_only_for_still_obstacles(self):
        """★QP の制約には止まっている物だけを入れる。動く車の箱は近似なので、ぎりぎりを通る QP の形では並んでいる
        間・戻る途中に接触した（toyota2 の他車 0.65〜0.7 倍・2 台で 4 本中 3 本）。動く車が窓に居ても、止まっている物
        には QP を回す。一度動いた物（`moved`）は今遅くても動く車として扱う（ヘアピンで遅くなった車）。"""
        calls = []
        saved_qp, saved_ev = ot._qp_cands, ot.eval_cand

        def ev(cands, *a, **k):                                     # 格子の候補は全部通れないことにする
            r = saved_ev(cands, *a, **k)
            return (np.zeros_like(r[0]),) + tuple(r[1:])

        ot._qp_cands = lambda *a, **k: calls.append(len(a[6])) or []
        ot.eval_cand = ev
        try:
            path = _ring()
            _plan(path, [_at(path, 2.0)])
            self.assertEqual(calls, [1])
            _plan(path, [_at(path, 2.0, vx_along=1.0)])
            self.assertEqual(calls, [1])
            _plan(path, [_at(path, 2.0, vx_along=0.1)._replace(moved=True)])
            self.assertEqual(calls, [1])
            _plan(path, [_at(path, 2.0), _at(path, 4.0, d=-0.3, vx_along=1.0)])
            self.assertEqual(calls, [1, 1])
        finally:
            ot._qp_cands, ot.eval_cand = saved_qp, saved_ev

    def test_qp_follows_the_wall_back_where_the_line_hugs_it(self):
        """障害物を左で抜けた先で、線が左の壁へ寄る（左の道幅が 0）。QP の形は道幅・障害物・曲率を守って戻る。"""
        cfg = _cfg(margin_lat=0.10)
        xe = np.arange(0.1, 6.0, 0.1)
        xq = np.linspace(0.0, 6.0, 25)
        kre = np.full(len(xe), 1.0 / R)
        hie = np.where((xe > 3.9) & (xe < 4.5), 0.0, 0.5)
        loe = np.full(len(xe), -0.05)                                   # 右は通れない
        tr = ot.Track(2.0, 2.4, -0.05, 0.05, 0.0, False, None)
        cands = ot._qp_cands(xq, xe, kre, hie, loe, (0.0, 0.0, 0.0), [tr], cfg, 0.0)
        self.assertEqual(len(cands), 1)
        c = cands[0]
        self.assertGreater(c.dT, 0.0)
        d, d1, d2 = ot._spline_eval(c.knots, xe)
        self.assertTrue(bool((d <= hie + 1e-3).all() and (d >= loe - 1e-3).all()))
        kap = kre / (1.0 - kre * d) + d2
        self.assertLess(float(np.abs(kap).max()), 0.95 * cfg.kappa_max)
        xf = np.arange(0.0, 6.0, ot._QP_COLLIDE_STEP)
        df, d1f, _ = ot._spline_eval(c.knots, xf)
        hit, _, _ = ot._collide(xf, df[None, :], d1f[None, :], [tr], cfg, 0.0)
        self.assertFalse(bool(hit[0]))
