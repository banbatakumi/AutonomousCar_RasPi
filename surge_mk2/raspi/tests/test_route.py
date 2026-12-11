"""道路グラフ・経路計画・経路の切替（`nav/roadgraph.py`・`nav/route.py`・
`nav/route_switch.py`）と、開いた経路のレーシングライン・追従のテスト。

合成した地図で**トポロジーが期待どおりか**（分岐の数・エッジの数）を先に確かめ、
その上で「経由点で枝を選べるか」「曲がれない分岐を通らないか」「逆走しないか」
「分岐の口で道幅を測りすぎないか」「切替は乗れる場所まで待つか」を試す。
"""

import json
import math
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock


import numpy as np

from raspi.auto._slam2d_nav import occgrid_from_trinary
from raspi.auto.route_config import RouteConfig, paint_avoid
from raspi.nav import centerline as cl_mod
from raspi.nav import raceline as rl_mod
from raspi.nav.purepursuit import PursuitConfig, follow
from raspi.nav.roadgraph import CorridorGrid, build_graph
from raspi.nav.route import (RouteError, Waypoint, build_raceline,
                             plan_loop, plan_to, snap, tightest_radius,
                             waypoints_from_traj)
from raspi.nav.route_switch import Mission, RouteSwitcher

RES = 0.025
KEEP = 0.11          # 車体半幅 0.09 + 余裕 0.02
HALF_WIDTH = 0.09


def _canvas(w_m: float, h_m: float) -> np.ndarray:
    """周りを未知（0）、中を空き（1）にした 3値地図。外周から 0.25m は未知。"""
    t = np.zeros((int(h_m / RES), int(w_m / RES)), dtype=np.uint8)
    return t


def _rect(t: np.ndarray, x0, y0, x1, y1, v: int) -> None:
    t[int(y0 / RES):int(y1 / RES), int(x0 / RES):int(x1 / RES)] = v


def _box_wall(t: np.ndarray, x0, y0, x1, y1, th=0.05) -> None:
    _rect(t, x0, y0, x1, y0 + th, 2)
    _rect(t, x0, y1 - th, x1, y1, 2)
    _rect(t, x0, y0, x0 + th, y1, 2)
    _rect(t, x1 - th, y0, x1, y1, 2)


def oval() -> np.ndarray:
    """6×4m の外壁と 4×2m の島。幅 0.95m の周回路。"""
    t = _canvas(7.0, 5.0)
    _rect(t, 0.5, 0.5, 6.5, 4.5, 1)
    _box_wall(t, 0.5, 0.5, 6.5, 4.5)
    _rect(t, 1.5, 1.5, 5.5, 3.5, 2)
    return t


def shortcut(gap: float = 0.8) -> np.ndarray:
    """オーバルの島を2つに割り、真ん中に上下をつなぐ近道（幅 `gap`）を開けたもの。"""
    t = oval()
    _rect(t, 1.5, 1.5, 5.5, 3.5, 1)
    _rect(t, 1.5, 1.5, 3.5 - gap / 2, 3.5, 2)
    _rect(t, 3.5 + gap / 2, 1.5, 5.5, 3.5, 2)
    return t


def graph_of(t: np.ndarray, traj=None):
    return build_graph(t, resolution=RES, origin=(0.0, 0.0), keep=KEEP, seed=(3.5, 1.0),
                       traj=traj)


def branches(g) -> int:
    return sum(1 for n in g.nodes if len(n.edges) >= 3)


class TestRoadGraph(unittest.TestCase):
    def test_oval_is_one_loop(self):
        g = graph_of(oval())
        self.assertEqual(branches(g), 0)
        self.assertEqual(len(g.edges), 1)
        e = g.edges[0]
        self.assertEqual(e.u, e.v)                 # 自己ループ（周回）
        # 周回路の中心線の長さ ≒ 2×(5+3) = 16m
        self.assertAlmostEqual(e.length, 16.0, delta=1.2)

    def test_shortcut_has_two_branches_three_edges(self):
        g = graph_of(shortcut())
        self.assertEqual(branches(g), 2)
        self.assertEqual(len(g.edges), 3)

    def test_too_narrow_passage_disappears(self):
        # 近道の幅 0.15m は車体（keep 0.11m ×2）より狭い → 通れない＝グラフに無い
        g = graph_of(shortcut(gap=0.15))
        self.assertEqual(branches(g), 0)
        self.assertEqual(len(g.edges), 1)

    def test_unknown_speckles_do_not_create_branches(self):
        t = shortcut()
        rng = np.random.default_rng(0)
        free = np.argwhere(t == 1)
        pick = free[rng.choice(len(free), size=300, replace=False)]
        t[pick[:, 0], pick[:, 1]] = 0              # 見えなかった単独セル
        g = graph_of(t)
        self.assertEqual(branches(g), 2)
        self.assertEqual(len(g.edges), 3)

    def test_thin_on_bounding_box_matches_full_grid(self):
        from raspi.nav.roadgraph import _thin, thin
        for t in (oval(), shortcut()):
            mask = t == 1
            self.assertTrue(np.array_equal(thin(mask), _thin(mask, 500)))
        self.assertFalse(thin(np.zeros((5, 5), dtype=bool)).any())

    def test_label_covers_free_space(self):
        g = graph_of(shortcut())
        free = shortcut() == 1
        # 空きのほぼ全部がどれかのエッジに割り当たる（外の未知・壁は -1）
        self.assertGreater((g.label[free] >= 0).mean(), 0.97)
        self.assertTrue((g.label[~free] < 0).all())

    def test_directions_from_trajectory(self):
        # 下の直線を +x 向きに走った軌跡 → 下を通るエッジは一方向になる
        xs = np.linspace(1.0, 6.0, 200)
        traj = np.column_stack([xs, np.full_like(xs, 1.0)])
        g = graph_of(shortcut(), traj=traj)
        bottom = int(g.label[int(1.0 / RES), int(2.0 / RES)])
        self.assertNotEqual(g.edges[bottom].dir_allowed, 0)


class TestRoute(unittest.TestCase):
    def setUp(self):
        self.t = shortcut()
        self.g = graph_of(self.t)
        self.grid = occgrid_from_trinary(self.t, resolution=RES, origin=(0.0, 0.0), seq=0)

    def _edges_near(self, x, y):
        return int(self.g.label[int(y / RES), int(x / RES)])

    #: 下の直線の左寄り、+x 向き（分岐点 (3.5, 1.0) からは離す。分岐点の上に
    #: 置くとどのエッジに吸着するかが決まらない）
    START = Waypoint(2.0, 1.0, 0.0)

    def test_duplicate_waypoint_does_not_add_a_lap(self):
        """同じ場所の経由点（二度押し・数cm手前）で、1周余計に回る経路にならない。"""
        base = plan_loop(self.g, [self.START, Waypoint(6.0, 2.5)])
        twice = plan_loop(self.g, [self.START, Waypoint(2.0, 1.0), Waypoint(6.0, 2.5)])
        behind = plan_loop(self.g, [self.START, Waypoint(1.98, 1.0), Waypoint(6.0, 2.5)])
        self.assertAlmostEqual(twice.length, base.length, delta=0.05)
        self.assertAlmostEqual(behind.length, base.length, delta=0.05)

    def test_too_close_goal_is_reached_after_a_lap_across_a_junction(self):
        """★ 止まり切れないほど近い停止点へは1周回ってから着く——**分岐をまたいでも**。

        車は分岐（3.5, 1.0）の手前、停止点はその先の別のエッジ。以前は「今のエッジを
        `min_len` 先まで進んだ点」を経由していて、その点がエッジの端で頭打ちになり、
        1.2m しかない経路がそのまま返っていた。
        """
        pose = (3.0, 1.0, 0.0)
        near = plan_to(self.g, pose, Waypoint(4.2, 1.0))
        self.assertLess(near.length, 1.5)
        # 向きを指定しない停止点: 止まり切れる長さの経路になる（反対側から着いてもよい）
        any_dir = plan_to(self.g, pose, Waypoint(4.2, 1.0), min_len=2.5)
        self.assertGreaterEqual(any_dir.length, 2.5)
        np.testing.assert_allclose(any_dir.xy[-1], [4.2, 1.0], atol=0.05)
        # 向き（+x）を指定した停止点: いったん通り過ぎて、1周してから同じ向きで着く
        far = plan_to(self.g, pose, Waypoint(4.2, 1.0, 0.0), min_len=2.5)
        self.assertGreater(far.length, near.length + 8.0)
        np.testing.assert_allclose(far.xy[-1], [4.2, 1.0], atol=0.05)
        d = np.hypot(far.xy[:, 0] - 4.2, far.xy[:, 1] - 1.0)
        self.assertLess(int(np.argmax(d < 0.1)), len(far.xy) // 4)

    def test_start_snaps_to_the_given_edges(self):
        """始点の吸着を今走っている経路のエッジに限れる（分岐の近くで別の枝を拾わない）。"""
        from raspi.nav.route import snap
        passage = self._edges_near(3.5, 2.5)
        bottom = self._edges_near(2.0, 1.0)
        self.assertEqual(snap(self.g, 3.5, 1.6).edge, passage)
        self.assertEqual(snap(self.g, 3.5, 1.6, edges={bottom}).edge, bottom)
        rp = plan_to(self.g, (3.45, 1.3, 0.0), Waypoint(6.0, 2.5), start_edges={bottom})
        self.assertEqual(rp.steps[0][0], bottom)

    def test_lead_in_joins_the_road_ahead_instead_of_the_foot(self):
        """★ `lead_in` を与えると、今の位置から中心線へ下ろした垂線の足ではなく、その先の道の点へ斜めにつなぐ。
        中心線から横に離れた所（レーシングラインの上）から引く停止経路が、始点の直後で横へ折れない。"""
        pose = (2.0, 1.25, 0.0)                     # 下の道（y=1.0）から 25cm 左
        foot = plan_to(self.g, pose, Waypoint(6.0, 2.5))
        ahead = plan_to(self.g, pose, Waypoint(6.0, 2.5), lead_in=1.0)
        def first_turn(rp):
            d = rp.xy[1] - rp.xy[0]
            return abs(math.degrees(math.atan2(d[1], d[0])))
        self.assertGreater(first_turn(foot), 60.0)
        self.assertLess(first_turn(ahead), 20.0)
        self.assertAlmostEqual(float(ahead.xy[1, 0]), 3.0, delta=0.1)
        np.testing.assert_allclose(ahead.xy[-1], foot.xy[-1])

    def test_goal_snaps_to_the_given_edges(self):
        """ゴールの吸着も今走っている経路のエッジに限れる（駐車で、枠のそばの枝へ曲がり切れないとき）。"""
        bottom = self._edges_near(2.0, 1.0)
        # 近道の通路のそばの枠: 全体から吸着すると通路（x=3.5）に入る
        free = plan_to(self.g, (1.0, 1.0, 0.0), Waypoint(3.5, 1.7), snap_radius=2.5, end_at_goal=False)
        self.assertGreater(float(free.xy[-1, 1]), 1.3)
        held = plan_to(self.g, (1.0, 1.0, 0.0), Waypoint(3.5, 1.7), snap_radius=2.5, end_at_goal=False,
                       start_edges={bottom}, goal_edges={bottom})
        self.assertAlmostEqual(float(held.xy[-1, 1]), 1.0, delta=0.1)
        self.assertEqual({e for e, _d in held.steps}, {bottom})

    def test_waypoint_selects_branch(self):
        start = self.START
        via_short = plan_loop(self.g, [start, Waypoint(3.5, 2.5)])
        full = plan_loop(self.g, [start, Waypoint(6.0, 2.5)])
        passage = self._edges_near(3.5, 2.5)
        self.assertIn(passage, via_short.edge_ids)
        self.assertNotIn(passage, full.edge_ids)
        self.assertLess(via_short.length, full.length)
        for r in (via_short, full):
            self.assertTrue(r.closed)
            gap = np.hypot(*(r.xy[-1] - r.xy[0]))
            self.assertLess(gap, 0.2)               # 閉じている

    def test_turn_limit_forbids_passage(self):
        # 近道に入るには 90°曲がる。上限 60°なら近道を通る周回は作れない
        start = self.START
        with self.assertRaises(RouteError):
            plan_loop(self.g, [start, Waypoint(3.5, 2.5)], turn_max_deg=60.0)
        plan_loop(self.g, [start, Waypoint(3.5, 2.5)], turn_max_deg=100.0)

    def test_no_u_turn_at_junction(self):
        # 下の直線を +x に進みながら、すぐ後ろ（-x 側）の点へ行く最短は「折り返し」だが、
        # それは許されない → 1周回って戻ってくる
        start = Waypoint(2.0, 1.0, 0.0)
        r = plan_loop(self.g, [start, Waypoint(1.5, 1.0, 0.0)])
        self.assertGreater(r.length, 10.0)

    def test_wrong_way_rejected(self):
        sp = snap(self.g, 2.0, 1.0)
        # 下の直線を +x 向きにしか通れないようにする（エッジの u→v が +x なら +1）
        self.g.edges[sp.edge].dir_allowed = +1 if sp.tangent[0] > 0 else -1
        with self.assertRaises(RouteError):
            plan_loop(self.g, [Waypoint(2.0, 1.0, math.pi)])
        plan_loop(self.g, [Waypoint(2.0, 1.0, 0.0)])

    def test_waypoint_off_road(self):
        with self.assertRaises(RouteError):
            plan_loop(self.g, [Waypoint(2.5, 2.5)])  # 島の中（道から 0.6m 以上）

    def test_corridor_blocks_unused_branch(self):
        # 近道を使わない経路の回廊では、下の直線の近道の口から上へ撃ったレイは
        # 近道の奥まで抜けない（分岐の口で道幅を測りすぎない）
        full = plan_loop(self.g, [self.START, Waypoint(6.0, 2.5)])
        corr = CorridorGrid(self.grid, self.g, full.edge_ids, full.node_ids(self.g))
        up = np.array([math.pi / 2])
        d_all = float(self.grid.raycast(3.5, 1.0, up, 3.0)[0])
        d_cor = float(corr.raycast(3.5, 1.0, up, 3.0)[0])
        self.assertGreater(d_all, 2.0)
        self.assertLess(d_cor, 1.2)

    def test_raceline_stays_on_road(self):
        r = plan_loop(self.g, [self.START, Waypoint(3.5, 2.5)])
        rl, cl = build_raceline(self.grid, self.g, r, half_width=HALF_WIDTH, margin=0.05,
                                lam=0.1, passes=2, v_max=2.0, v_min=0.3, a_lat=2.5,
                                a_accel=1.2, a_brake=1.8)
        clear = self.g.clearance
        col = (rl.xy[:, 0] / RES).astype(int)
        row = (rl.xy[:, 1] / RES).astype(int)
        self.assertGreaterEqual(float(clear[row, col].min()), HALF_WIDTH + 0.05 - RES)
        self.assertTrue(rl.closed)

    def test_plan_to_is_open_and_ends_at_goal(self):
        r = plan_to(self.g, (1.0, 1.0, 0.0), Waypoint(5.0, 1.0))
        self.assertFalse(r.closed)
        self.assertLess(np.hypot(*(r.xy[-1] - [5.0, 1.0])), 1e-6)
        self.assertAlmostEqual(r.length, 4.0, delta=0.3)
        # すぐ後ろのゴールへは1周回って行く
        back = plan_to(self.g, (3.0, 1.0, 0.0), Waypoint(2.5, 1.0), min_len=1.0)
        self.assertGreater(back.length, 10.0)

    def test_plan_to_park_ends_past_slot(self):
        # 道から外れた駐車枠 (4.0, 0.7) → 道の上の最寄り点 (≈4.0, 1.0) の 1m 先で終わる
        r = plan_to(self.g, (1.0, 1.0, 0.0), Waypoint(4.0, 0.7), snap_radius=2.5,
                    end_at_goal=False, extend=1.0)
        self.assertAlmostEqual(float(r.xy[-1, 0]), 5.0, delta=0.15)
        self.assertAlmostEqual(float(r.xy[-1, 1]), 1.0, delta=0.15)

    def test_waypoints_from_traj(self):
        xs = np.linspace(0, 10, 101)
        wps = waypoints_from_traj(np.column_stack([xs, np.zeros_like(xs)]), spacing=2.0)
        self.assertEqual(len(wps), 5)
        self.assertTrue(all(abs(w.yaw) < 1e-6 for w in wps))


def dead_end_stub(road: float = 0.6, stub: float = 0.55) -> np.ndarray:
    """幅 `road` の周回路の上辺から、幅 `stub` の行き止まりの枝が真上（x=3.5）へ出る地図。

    `surge_20261124_075042` の形（周回の上辺から北の行き止まりへ直角に曲がる）を小さくしたもの。
    """
    t = _canvas(7.0, 5.0)
    _rect(t, 0.5, 0.5, 6.5, 3.0, 1)
    _box_wall(t, 0.5, 0.5, 6.5, 3.0)
    _rect(t, 0.55 + road, 0.55 + road, 6.45 - road, 2.95 - road, 2)
    x0, x1 = 3.5 - stub / 2, 3.5 + stub / 2
    _rect(t, x0, 2.9, x1, 4.3, 1)
    _rect(t, x0 - 0.05, 2.95, x0, 4.35, 2)
    _rect(t, x1, 2.95, x1 + 0.05, 4.35, 2)
    _rect(t, x0, 4.3, x1, 4.35, 2)
    return t


class TestStopStart(unittest.TestCase):
    """停止経路の引き始め（`slam2d_route._calm_start`・`_smooth_start`）。sim.bench real_20261211 で、コーナーの途中から
    引いた停止経路が始点の直後で 80° 以上折れ、乗り換えた車が曲がり切れずに壁に当たった件。"""

    def test_calm_start_moves_to_where_the_line_follows_the_road(self):
        from raspi.auto import slam2d_route as sr
        xs = np.arange(0.0, 12.0, 0.05)
        # 今の線は x=2〜5 で中心線（y=0）から 30cm 内を通る（コーナーのショートカットの代わり）
        ys = np.where((xs > 2.0) & (xs < 5.0), 0.3, 0.0)
        path = rl_mod.RaceLine(xy=np.column_stack([xs, ys]), v=np.ones(len(xs)), kappa=np.zeros(len(xs)),
                               length=12.0, closed=False)
        cxs = np.arange(0.0, 12.0, 0.05)
        cl = cl_mod.Centerline(xy=np.column_stack([cxs, np.zeros(len(cxs))]),
                               normal=np.tile([0.0, 1.0], (len(cxs), 1)), w_left=np.ones(len(cxs)),
                               w_right=np.ones(len(cxs)), step=0.05, closed=False)
        order, s_fwd = sr.av_mod.forward_order(path, 0)
        m0 = int(np.searchsorted(s_fwd, 3.0))
        m = sr._calm_start(path, order, s_fwd, m0, cl, 11.0)
        self.assertGreaterEqual(float(path.xy[order[m], 0]), 5.0)
        self.assertLess(float(path.xy[order[m], 0]), 5.3)
        # もう中心線の上なら動かさない
        m1 = int(np.searchsorted(s_fwd, 1.0))
        self.assertEqual(sr._calm_start(path, order, s_fwd, m1, cl, 11.0), m1)

    def test_slower_than_flags_a_turn_within_the_head(self):
        """今の位置から引いた停止経路が、計算の間に進む区間（頭の長さ）で今の線より遅い速度を求めるなら使わない
        （すぐ先の分岐へ曲がり切れない）。区間の外の減速は見ない。"""
        from raspi.auto import slam2d_route as sr
        xs = np.arange(0.0, 6.0, 0.05)
        def line(v):
            return rl_mod.RaceLine(xy=np.column_stack([xs, np.zeros(len(xs))]), v=v, kappa=np.zeros(len(xs)),
                                   length=6.0, closed=False)
        head = rl_mod.RaceLine(xy=np.column_stack([xs[:61], np.zeros(61)]), v=np.full(61, 2.0),
                               kappa=np.zeros(61), length=3.0, closed=False)
        self.assertFalse(sr._slower_than(line(np.full(len(xs), 2.0)), head, 0.2))
        self.assertTrue(sr._slower_than(line(np.where(xs > 1.0, 1.4, 2.0)), head, 0.2))
        self.assertFalse(sr._slower_than(line(np.where(xs > 4.0, 1.4, 2.0)), head, 0.2))

    def test_smooth_start_matches_the_heading_of_the_current_line(self):
        from raspi.auto import slam2d_route as sr
        t = _canvas(6.0, 3.0)
        _rect(t, 0.0, 0.0, 6.0, 3.0, 1)
        grid = occgrid_from_trinary(t, resolution=RES, origin=(0.0, 0.0), seq=0)
        pl = sr.Slam2dRoute()
        p, vehicle = pl.merged({}), pl.vehicle
        pl.close()
        xs = np.arange(0.5, 5.5, 0.05)
        rl = rl_mod.RaceLine(xy=np.column_stack([xs, np.full(len(xs), 1.5)]), v=np.full(len(xs), 1.5),
                             kappa=np.zeros(len(xs)), length=5.0, closed=False)
        kw = sr._line_kwargs(p, vehicle)
        out = sr._smooth_start(rl, math.radians(20.0), grid, vehicle, p, kw, 1.5)
        self.assertIsNot(out, rl)
        d = out.xy[1] - out.xy[0]
        self.assertAlmostEqual(math.degrees(math.atan2(d[1], d[0])), 20.0, delta=4.0)
        np.testing.assert_allclose(out.xy[0], rl.xy[0])
        np.testing.assert_allclose(out.xy[-1], rl.xy[-1])
        self.assertLessEqual(float(np.abs(out.kappa).max()), kw["kappa_max"] + 1e-6)
        self.assertTrue(np.all(out.v <= rl.v + 1e-9))
        # 向きが揃っていればそのまま
        self.assertIs(sr._smooth_start(rl, math.radians(1.0), grid, vehicle, p, kw, 1.5), rl)


class TestParkStopOnLoop(unittest.TestCase):
    """★ 駐車の枠が行き止まりの枝にあり、周回から枝へ曲がり切れないなら、周回の上で止まって
    `ParkToPoint`（切り返し）に任せる（`slam2d_route._compute_stop`）。

    `surge_20261124_075042`: 周回の上辺から北の枝へ半径 21cm の直角を引き、曲がり切れずに壁に当たった。
    """

    def test_stops_on_the_loop_instead_of_turning_into_the_stub(self):
        from raspi.auto.route_config import Stop
        from raspi.auto.slam2d_raceline import PATH_STEP
        from raspi.auto.slam2d_route import Slam2dRoute, _compute_stop
        t = dead_end_stub()
        yc = 2.95 - 0.3                                     # 上辺の道の中心
        g = build_graph(t, resolution=RES, origin=(0.0, 0.0), keep=KEEP, seed=(3.5, 0.85))
        self.assertEqual(branches(g), 1)
        pl = Slam2dRoute()
        p, vehicle = pl.merged({}), pl.vehicle
        pl.close()
        p["turn_max_deg"] = 150.0                           # 枝への直角を経路として許す（実機の設定）
        loop = plan_loop(g, [Waypoint(2.0, yc, math.pi), Waypoint(1.0, 1.5)])
        edges = frozenset(loop.edge_ids)
        slot = Stop(3.5, 3.7, yaw=0.0, mode="park")
        # 吸着をグラフ全体にすると（従来）枝の奥まで入る経路になり、曲がり切れない
        direct, _w = _compute_stop(t, RES, (0.0, 0.0), g, (5.0, yc, math.pi), slot, 1.5, p, vehicle,
                                   None, None)
        self.assertGreater(float(direct.xy[-1, 1]), 3.0)
        self.assertLess(tightest_radius(direct, PATH_STEP)[0], 1.0 / vehicle.kappa_max)
        line, warn = _compute_stop(t, RES, (0.0, 0.0), g, (5.0, yc, math.pi), slot, 1.5, p, vehicle,
                                   None, edges)
        self.assertAlmostEqual(float(line.xy[-1, 1]), yc, delta=0.1)
        self.assertLess(float(line.xy[-1, 0]), 3.5)         # 枠の横を通り過ぎた先（後退で入れる）
        self.assertIn("周回の上で止まって", warn)


class TestOpenPath(unittest.TestCase):
    def _line(self, n=51, closed=False):
        xy = np.column_stack([np.linspace(0, 5, n), np.zeros(n)])
        k = rl_mod.curvature(xy, closed)
        v = rl_mod.speed_profile(xy, k, v_max=2.0, v_min=0.25, a_lat=2.5, a_accel=1.0,
                                 a_brake=1.5, closed=closed, v_start=0.0, v_end=0.25)
        seg = np.hypot(*np.diff(xy, axis=0).T)
        return rl_mod.RaceLine(xy=xy, v=v, kappa=k,
                               length=float(seg.sum()), closed=closed)

    def test_open_speed_profile_brakes_to_end(self):
        p = self._line()
        self.assertAlmostEqual(float(p.v[-1]), 0.25)
        self.assertAlmostEqual(float(p.v[0]), 0.25)          # 静止から加速
        self.assertGreater(float(p.v[len(p) // 2]), 1.0)
        self.assertTrue(np.all(np.diff(p.v[len(p) // 2:]) <= 1e-9))

    def test_open_curvature_ends_are_not_wrapped(self):
        xy = np.column_stack([np.linspace(0, 5, 51), np.zeros(51)])
        self.assertTrue(np.allclose(rl_mod.curvature(xy, closed=False), 0.0))
        # L字: 閉じた扱いにすると終点→始点の区間で端の曲率が立つ（開路版が要る理由）
        lxy = np.vstack([xy, np.column_stack([np.full(20, 5.0), np.linspace(0.1, 2, 20)])])
        self.assertAlmostEqual(float(rl_mod.curvature(lxy, closed=False)[0]), 0.0)
        self.assertGreater(abs(rl_mod.curvature(lxy, closed=True)[0]), 0.1)

    def test_follow_open_path_does_not_wrap(self):
        p = self._line()
        cfg = PursuitConfig(lookahead_k=0.5, lookahead_min=0.4, delay_s=0.0)
        pp = follow(p, (4.9, 0.0, 0.0), 0.5, 0.0, cfg)
        self.assertLess(pp.remaining, 0.2)
        self.assertGreater(pp.target[0], 4.9)                # 終点の先へ延ばした点
        self.assertAlmostEqual(pp.steer, 0.0, places=6)

    def test_open_optimize_keeps_endpoints(self):
        t = oval()
        g = graph_of(t)
        grid = occgrid_from_trinary(t, resolution=RES, origin=(0.0, 0.0), seq=0)
        r = plan_to(g, (1.2, 1.0, 0.0), Waypoint(5.8, 4.0))
        rl, _ = build_raceline(grid, g, r, half_width=HALF_WIDTH, margin=0.05, lam=0.1,
                               passes=2, v_max=2.0, v_min=0.25, a_lat=2.5, a_accel=1.2,
                               a_brake=1.8, v_start=0.0, v_end=0.25)
        self.assertFalse(rl.closed)
        self.assertLess(np.hypot(*(rl.xy[0] - [1.2, 1.0])), 0.05)
        self.assertLess(np.hypot(*(rl.xy[-1] - [5.8, 4.0])), 0.05)


class TestTightTurns(unittest.TestCase):
    """車の曲がれる限界に近いヘアピン（toyota2 の近道）で速度を落とすか。"""

    def _circle_track(self, r_small: float):
        # 直線 → 半径 r_small の半円 → 直線 → 半径 1.0 の半円（閉路、0.1m 刻み）
        pts = []
        for x in np.arange(0.0, 3.0, 0.1):
            pts.append((x, 0.0))
        for a in np.arange(-math.pi / 2, math.pi / 2, 0.1 / r_small):
            pts.append((3.0 + r_small * math.cos(a), r_small + r_small * math.sin(a)))
        for x in np.arange(3.0, 0.0, -0.1):
            pts.append((x, 2 * r_small))
        xy = np.array(pts)
        k = rl_mod.curvature(xy)
        v = np.full(len(xy), 2.0)
        return rl_mod.RaceLine(xy=xy, v=v, kappa=k, length=float(len(xy) * 0.1))

    def test_tightest_radius_measures_over_a_chord(self):
        rl = self._circle_track(0.5)
        r, _ = tightest_radius(rl)
        self.assertAlmostEqual(r, 0.5, delta=0.1)
def _straight(y0: float, y1: float, v=1.0, n=100):
    """x=0..10 の直線。前半は y=y0、後半は y=y1 へ移る。"""
    xs = np.linspace(0, 10, n)
    ys = np.where(xs < 5, y0, y0 + (y1 - y0) * np.clip((xs - 5) / 2, 0, 1))
    xy = np.column_stack([xs, ys])
    seg = np.hypot(*np.diff(xy, axis=0).T)
    return rl_mod.RaceLine(xy=xy, v=np.full(n, v), kappa=np.zeros(n), length=float(seg.sum()),
                           closed=False)



class TestSwitch(unittest.TestCase):
    def test_switch_before_divergence_is_immediate(self):
        a, b = _straight(0, 0), _straight(0, 1.0)
        sw = RouteSwitcher()
        sw.set_active("A", a)
        sw.request("B", b, "gui")
        r = sw.step((2.0, 0.0, 0.0), 1.0, tol=0.15)
        self.assertTrue(r.switched)
        self.assertEqual(sw.active_key, "B")

    def test_switch_after_divergence_waits(self):
        a, b = _straight(0, 0), _straight(0, 1.0)
        sw = RouteSwitcher()
        sw.set_active("A", a)
        sw.request("B", b)
        r = sw.step((8.0, 0.0, 0.0), 1.0, tol=0.15)      # もう分かれた後
        self.assertFalse(r.switched)
        self.assertEqual(sw.active_key, "A")
        self.assertEqual(sw.pending_key, "B")
        self.assertIn("待っている", r.reason)

    def test_switch_waits_when_too_fast(self):
        a = _straight(0, 0, v=2.0)
        b = _straight(0, 0, v=0.3)
        sw = RouteSwitcher()
        sw.set_active("A", a)
        sw.request("B", b)
        self.assertFalse(sw.step((0.5, 0.0, 0.0), 2.0, tol=0.15, a_brake=1.0).switched)
        self.assertTrue(sw.step((0.5, 0.0, 0.0), 0.4, tol=0.15, a_brake=1.0).switched)

    def test_request_current_cancels_pending(self):
        a, b = _straight(0, 0), _straight(0, 1.0)
        sw = RouteSwitcher()
        sw.set_active("A", a)
        sw.request("B", b)
        sw.request("A", a)
        self.assertIsNone(sw.pending)

    def test_mission(self):
        m = Mission.from_dict({"laps": 3, "then": "P1"})
        self.assertFalse(m.due(2, 100.0))
        self.assertTrue(m.due(3, 0.0))
        self.assertFalse(Mission.from_dict({"laps": 3}).active())      # 行き先が無い
        self.assertTrue(Mission.from_dict({"time_s": 10, "then": "P"}).due(0, 10.0))


class TestRouteConfig(unittest.TestCase):
    def test_round_trip(self):
        d = {"groups": {"A": [[1, 2], [3, 4, 0.5]]}, "active": "A",
             "stops": {"P1": {"x": 1, "y": 2, "yaw": 0.0, "mode": "park"}},
             "mission": {"laps": 3, "then": "P1"}, "signal_map": {"left": "A"}}
        c = RouteConfig.from_json(json.dumps(d))
        self.assertEqual(len(c.groups["A"]), 2)
        self.assertIsNone(c.groups["A"][0].yaw)
        c2 = RouteConfig.from_json(c.to_json())
        self.assertTrue(c.same_groups(c2))
        self.assertEqual(c2.stops["P1"].mode, "park")

    def test_rejects_bad(self):
        for bad in ({"groups": {"E": [[0, 0]]}},
                    {"groups": {"A": [[0]]}},
                    {"stops": {"P": {"x": 0, "y": 0, "mode": "park"}}},        # 駐車に向きが無い
                    {"mission": {"laps": 1, "then": "nowhere"}},
                    {"signal_map": {"left": "Z"}},
                    {"groups": {"A": [[float("nan"), 0]]}}):
            with self.assertRaises(ValueError, msg=str(bad)):
                RouteConfig.from_dict(bad)


    def test_avoid_rects_round_trip_and_normalize(self):
        c = RouteConfig.from_dict({"avoid_rects": [[2, 3, 1, 0.5]]})
        self.assertEqual(c.avoid_rects, [(1.0, 0.5, 2.0, 3.0)])     # x0≤x1・y0≤y1 に揃える
        c2 = RouteConfig.from_json(c.to_json())
        self.assertTrue(c.same_groups(c2) and c.same_rects(c2))
        self.assertFalse(c.same_rects(RouteConfig()))
        self.assertFalse(c.same_groups(RouteConfig()))
        for bad in ({"avoid_rects": [[0, 0, 1]]}, {"avoid_rects": [[0, 0, 1, "x"]]},
                    {"avoid_rects": [[0, 0, 1, float("inf")]]}, {"avoid_rects": {"a": 1}}):
            with self.assertRaises(ValueError, msg=str(bad)):
                RouteConfig.from_dict(bad)

    def test_paint_avoid_marks_overlapping_cells_only(self):
        t = np.ones((40, 40), dtype=np.uint8)
        out = paint_avoid(t, 0.1, (-1.0, -1.0), [(0.01, 0.01, 0.02, 0.02)])
        self.assertEqual(int((out == 2).sum()), 1)                   # セルより細くても1セルは塗る
        self.assertEqual(int(out[10, 10]), 2)
        self.assertEqual(int((t == 2).sum()), 0)                    # 元の地図は塗らない
        self.assertIs(paint_avoid(t, 0.1, (0.0, 0.0), []), t)
        out = paint_avoid(t, 0.1, (0.0, 0.0), [(-5.0, -5.0, 0.25, 9.0)])   # はみ出しは切る
        self.assertEqual(int((out == 2).sum()), 3 * 40)

    def test_wrong_types_are_value_errors(self):
        """型の違う設定（手で編集した routes.json 等）も `ValueError` に揃える。

        呼び出し側は `except ValueError` だけなので、`AttributeError`・`TypeError`・
        `OverflowError` で抜けると planning_node まで届いていた。
        """
        for text in ('{"groups": [1]}', '{"stops": [1]}', '{"signal_map": [1]}',
                     '{"mission": {"laps": [1]}}', '{"mission": {"laps": 1e400}}',
                     '{"mission": {"time_s": "x"}}', '{"signal_map": {"a": ["A"]}}',
                     '{"explore_traj": [[1, 2], [3]]}', '[1, 2]'):
            with self.assertRaises(ValueError, msg=text):
                RouteConfig.from_json(text)
        self.assertEqual(RouteConfig.from_json('{"groups": null, "mission": null}').groups, {})


class TestSlam2dRoutePlanner(unittest.TestCase):
    """planner をまとめて: 保存済み地図＋経路の設定を読み、ワーカーで経路を作り、
    GUI 向けの地図に載せ、切替・経由点の編集に応じる。"""

    def setUp(self):
        import tempfile

        from raspi.auto import mapstore
        self._tmp = tempfile.TemporaryDirectory()
        self._old = mapstore.MAPS_DIR
        mapstore.MAPS_DIR = Path(self._tmp.name)
        t = shortcut()
        loop = plan_loop(graph_of(t), [Waypoint(2.0, 1.0, 0.0), Waypoint(6.0, 2.5)]).xy
        mapstore.save_map("m", resolution=RES, origin_x=0.0, origin_y=0.0, trinary=t,
                          centerline_xy=np.zeros((0, 2)), raceline_xy=loop,
                          raceline_v=np.ones(len(loop)))
        cfg = {"groups": {"A": [[2.0, 1.0, 0.0], [6.0, 2.5]],
                          "B": [[2.0, 1.0, 0.0], [3.5, 2.5]]},
               "active": "A", "signal_map": {"left": "B"}}
        mapstore.save_routes("m", json.dumps(cfg))

    def tearDown(self):
        from raspi.auto import mapstore
        mapstore.MAPS_DIR = self._old
        self._tmp.cleanup()

    def _wait(self, pl):
        while pl._job is not None:
            pl._job.result(timeout=30)
            pl._poll()

    def test_load_builds_routes_and_switches(self):
        from raspi.auto.slam2d_route import Slam2dRoute
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self.assertEqual(pl._load_error, "")
            self._wait(pl)
            # 自動経路（auto）はグループがあっても作り、選べる
            self.assertEqual(set(pl._routes), {"auto", "A", "B"}, pl._route_err)
            self.assertLess(pl._routes["B"].length, pl._routes["A"].length)   # B は近道

            m = pl.snapshot()
            self.assertEqual(set(m.routes), {"auto", "A", "B"})
            self.assertGreater(len(m.graph_xy), 0)
            self.assertEqual(len(m.graph_breaks), 3)
            self.assertIn('"A"', m.routes_json)

            # 走り出したことにして、信号で B へ（乗れる地点までは保留）
            pl._switch.set_active("A", pl._routes["A"])
            pl.request_signal("left", "test")
            self.assertEqual(pl._switch.pending_key, "B")
            pl.request_signal("unknown", "test")
            self.assertIn("unknown", pl._switch_note)

            # 経由点を変えると作り直す（版が上がり、今の経路は新しい版へ乗り換え待ち）
            ver = pl._route_ver
            cfg = json.loads(m.routes_json)
            cfg["groups"]["C"] = [[2.0, 1.0, 0.0]]
            pl.request_routes(json.dumps(cfg))
            self._wait(pl)
            self.assertIn("C", pl._routes)
            self.assertGreater(pl._route_ver, ver)
        finally:
            pl.close()

    def test_no_waypoints_means_auto_route_not_written(self):
        # 経由点を置いていない地図: 自動経路（auto）で走るが、設定のグループには何も書かない
        from raspi.auto import mapstore
        from raspi.auto.slam2d_route import Slam2dRoute
        mapstore.save_routes("m", "{}")
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            self.assertEqual(set(pl._routes), {"auto"})
            self.assertEqual(pl._cfg.groups, {})
            self.assertEqual(json.loads(pl.snapshot().routes_json)["groups"], {})

            # 経由点を置いても自動経路は残る（走行中の経路はそのまま）。A も選べ、自動へ戻せる
            pl._switch.set_active("auto", pl._routes["auto"])
            pl.request_routes(json.dumps({"groups": {"A": [[2.0, 1.0, 0.0], [3.5, 2.5]]}}))
            self._wait(pl)
            self.assertEqual(set(pl._routes), {"auto", "A"})
            self.assertEqual(pl._switch.active_key, "auto")
            pl.request_route("A", "test")
            self.assertEqual(pl._switch.pending_key, "A")
            pl.request_route("auto", "test")
            self.assertEqual(pl._switch.pending_key, "auto")

            # 全部消すと自動経路に戻る
            pl.request_routes(json.dumps({"groups": {}}))
            self._wait(pl)
            self.assertEqual(set(pl._routes), {"auto"})
        finally:
            pl.close()

    def test_auto_route_without_explore_traj_still_picks_the_fastest_loop(self):
        # 地図作成の軌跡が無い古い地図（保存した線は遠回りの周回）でも、線の始点から全周回を
        # 比べて最速（近道）を選ぶ。★以前は保存した線に沿った経由点で引き、遠回りに固定された
        from raspi.auto import mapstore
        from raspi.auto.slam2d_route import Slam2dRoute
        mapstore.save_routes("m", "{}")
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            self.assertEqual(set(pl._routes), {"auto"}, pl._route_err)
            self.assertIsNotNone(pl._auto_start)
            passage = int(pl._graph.label[int(2.5 / RES), int(3.5 / RES)])
            self.assertIn(passage, pl._route_paths_edges("auto"))
            self.assertIn("最速", pl._auto_note)
        finally:
            pl.close()

    def test_auto_route_is_fastest_loop_and_respects_avoid(self):
        # 経由点なし＋地図作成の軌跡あり: スタートから全周回を比べて最速（近道）を選ぶ。
        # 近道に避ける点を置くと、近道を通らない周回になる
        from raspi.auto import mapstore
        from raspi.auto.slam2d_route import Slam2dRoute
        xs = np.linspace(1.5, 3.0, 20)
        traj = np.column_stack([xs, np.full_like(xs, 1.0)]).tolist()   # 下の直線を +x 向き
        mapstore.save_routes("m", json.dumps({"explore_traj": traj}))
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            self.assertEqual(set(pl._routes), {"auto"})
            passage = int(pl._graph.label[int(2.5 / RES), int(3.5 / RES)])
            self.assertIn(passage, pl._route_paths_edges("auto"))
            self.assertIn("最速", pl._auto_note)
            self.assertIn("2通り", pl._auto_note)
            short = pl._routes["auto"].length

            pl.request_routes(json.dumps({"avoid": [[3.5, 2.5]]}))
            self._wait(pl)
            self.assertNotIn(passage, pl._route_paths_edges("auto"))
            self.assertGreater(pl._routes["auto"].length, short)
            self.assertEqual(pl._cfg.groups, {})                  # 経由点は書かない
        finally:
            pl.close()

    def test_disengage_keeps_built_routes(self):
        # 自動運転を解くと同じ地図を読み直す（`on_disengage`）。作った経路はメモリから戻し、
        # 一から作り直さない（実機で走り出せるまで十数秒〜数十秒かかった）
        from raspi.auto.slam2d_route import Slam2dRoute
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            before = dict(pl._routes)
            self.assertTrue(before)
            pl.on_disengage()
            self.assertEqual(set(pl._routes), set(before))
            self.assertIs(pl._routes["A"], before["A"])
            self.assertEqual(pl._built_avoid_ver, pl._avoid_ver)      # すぐ出発できる
            # 設定が違えば使わない（避ける範囲を足して保存 → 読み直し）
            pl.request_routes(json.dumps({"groups": {"A": [[2.0, 1.0, 0.0], [6.0, 2.5]]},
                                          "avoid_rects": [[3.0, 2.2, 4.0, 2.8]]}))
            self._wait(pl)
            pl.on_disengage()
            self.assertEqual(pl._built_avoid_ver, pl._avoid_ver)
            self._wait(pl)
        finally:
            pl.close()

    def test_cached_lines_survive_a_change_in_the_learned_grip(self):
        # 仕上げ済みの線はファイルに残し、学習値が違っても起動直後から使う（ラインは同定値で引く。
        # 会場の試走: 写しが当たらず、起動のたびに仕上げ前の線で 2 周走った）
        from raspi.auto.slam2d_route import Slam2dRoute

        pl = Slam2dRoute()
        try:
            pl.grip.learned = lambda: (2.5, 2.4, 2.2)
            pl.request_load("m")
            self._wait(pl)
            self.assertTrue(pl._routes)
        finally:
            pl.close()
        pl = Slam2dRoute()
        try:
            pl.grip.learned = lambda: (2.6, 2.4, 2.2)    # 次の起動では学習値が少し違う
            pl.request_load("m")
            self.assertEqual(pl._note, "仕上げた経路を地図から読んだ")
            self.assertIsNone(pl._job)                  # 仕上げ前の線から作り直さない
            self.assertEqual(pl._built_avoid_ver, pl._avoid_ver)
        finally:
            pl.close()

    def test_start_is_blocked_only_when_no_route_can_be_made(self):
        # 経路が無く作ってもいなければ『走行を開始』を押せなくする（作っている最中は押せる）
        from raspi.auto.slam2d_route import Slam2dRoute
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self.assertIsNotNone(pl._job)
            self.assertEqual(pl._start_blocked(), "")              # 作っている最中
            self._wait(pl)
            self.assertEqual(pl._start_blocked(), "")              # できた
            pl._routes, pl._route_err = {}, {"auto": "スタートから戻ってくる周回ルートが無い"}
            self.assertIn("周回ルートが無い", pl._start_blocked())
        finally:
            pl.close()

    def test_aborted_job_does_not_block_the_next(self):
        # 走っている計算を捨てたら、ワーカーごと止める。残すと次の計算がその後ろに並ぶ
        import time

        from raspi.auto.slam2d_raceline import kill_worker, submit_job
        kill_worker(False)                   # テストの既定（スレッド）のワーカーを捨て、プロセスで作る
        try:
            with mock.patch.dict("os.environ", {"SURGE_LINE_WORKER": "process"}):
                slow = submit_job(time.sleep, 30.0)
                t_end = time.monotonic() + 10.0
                while not slow.running() and time.monotonic() < t_end:
                    time.sleep(0.02)         # ワーカーへ渡るまで待つ（spawn に約1秒）
                self.assertTrue(slow.running())
                kill_worker(False)
                t0 = time.monotonic()
                self.assertEqual(submit_job(abs, -3).result(timeout=20), 3)
                self.assertLess(time.monotonic() - t0, 10.0)
                self.assertTrue(slow.done())
        finally:
            kill_worker(False)

    def test_does_not_start_until_avoid_area_is_reflected(self):
        # 保存した避ける範囲を反映した経路ができるまで走り出さない。前の設定の計算は捨て、
        # 仕上げなしの線を先に出す（実機の記録: 仕上げ込みの約10秒を待つ間に出発し、1周目を
        # 範囲の中を通る古い線で走った）
        from raspi.auto import mapstore
        from raspi.auto.slam2d_raceline import RACE
        from raspi.auto.slam2d_route import Slam2dRoute
        from raspi.msgs import AutoState, Scan, VehicleState
        xs = np.linspace(1.5, 3.0, 20)
        traj = np.column_stack([xs, np.full_like(xs, 1.0)]).tolist()
        mapstore.save_routes("m", json.dumps({"explore_traj": traj}))
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            rect = [3.0, 2.2, 4.0, 2.8]
            pl.request_routes(json.dumps({"avoid_rects": [rect]}))
            self.assertIsNotNone(pl._job)
            self.assertTrue(pl._refine_next)                # 仕上げなしを先に投げた
            x, y = pl._routes["auto"].xy[0]
            pl.slam.set_pose(float(x), float(y), 0.0)
            pl.phase = RACE
            pl._dt = 0.1
            p = pl.merged({})
            scan = Scan(dist=[3.0] * 360, sector_seen=[True] * 12)
            st = pl._race(AutoState(match_score=1.0), scan, VehicleState(speed=0.0), p, False)
            self.assertFalse(pl._race_started)
            self.assertIn("避ける範囲", st.reason)
            pl._job.result(timeout=30)
            pl._poll()                                      # 仕上げなしの線を取り込む
            self.assertEqual(pl._built_avoid_ver, pl._avoid_ver)
            xy = pl._routes["auto"].xy
            inside = ((xy[:, 0] > rect[0]) & (xy[:, 0] < rect[2])
                      & (xy[:, 1] > rect[1]) & (xy[:, 1] < rect[3]))
            self.assertFalse(inside.any())
            pl._race(AutoState(match_score=1.0), scan, VehicleState(speed=0.0), p, False)
            self.assertTrue(pl._race_started)
            self._wait(pl)
        finally:
            pl.close()

    def test_avoid_rect_closes_the_gap_and_keeps_other_loops(self):
        # 近道を範囲で囲むと、地図に壁を塗ってから道路グラフを作り直すので、近道の
        # エッジそのものが消える（点のように「いちばん近い道」を選ばない）。本線は残る
        from raspi.auto import mapstore
        from raspi.auto.slam2d_route import Slam2dRoute
        xs = np.linspace(1.5, 3.0, 20)
        traj = np.column_stack([xs, np.full_like(xs, 1.0)]).tolist()
        mapstore.save_routes("m", json.dumps({"explore_traj": traj}))
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            n_edges = len(pl._graph.edges)
            short = pl._routes["auto"].length
            pl.request_routes(json.dumps({"avoid_rects": [[3.0, 2.2, 4.0, 2.8]]}))
            self._wait(pl)
            self.assertIn("auto", pl._routes, pl._route_err)
            self.assertLess(len(pl._graph.edges), n_edges)
            self.assertGreater(pl._routes["auto"].length, short + 1.0)
            # 経路は範囲に入らない
            xy = pl._routes["auto"].xy
            inside = ((xy[:, 0] > 3.0) & (xy[:, 0] < 4.0) & (xy[:, 1] > 2.2) & (xy[:, 1] < 2.8))
            self.assertFalse(inside.any())
            # 範囲を消すと近道に戻る
            pl.request_routes(json.dumps({"avoid_rects": []}))
            self._wait(pl)
            self.assertAlmostEqual(pl._routes["auto"].length, short, delta=0.05)
        finally:
            pl.close()

    def test_stop_route_is_kept_and_published(self):
        # 停止点へ向かっている間に経路が作り直されても、停止経路から乗り換えない。
        # 停止経路は版を進めて GUI へ配る（凍結地図では map_seq が変わらないため）
        from raspi.auto.slam2d_route import Slam2dRoute
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            pl._switch.set_active("A", pl._routes["A"])
            pl.request_route("B", "gui")                  # 以前に B を押していた
            ver = pl._route_ver
            pl._stopping = "P"
            pl._set_active("stop", pl._routes["A"])
            self.assertGreater(pl._route_ver, ver)
            self.assertIn("stop", pl.snapshot().routes)

            pl._submit(graph=pl._graph)                   # 走行中の作り直し
            self._wait(pl)
            self.assertEqual(pl._switch.active_key, "stop")
            self.assertEqual(pl._switch.pending_key, "")
        finally:
            pl.close()

    def test_edit_during_the_first_build_is_not_lost(self):
        """★ 地図を読んだ直後（最初の計算中）に経由点を保存しても、経路に反映される。"""
        from raspi.auto.slam2d_route import Slam2dRoute
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self.assertIsNotNone(pl._job)
            self.assertIsNone(pl._graph)
            cfg = json.loads(pl._cfg.to_json(with_traj=False))
            cfg["groups"]["C"] = [[2.0, 1.0, 0.0]]
            pl.request_routes(json.dumps(cfg))
            self._wait(pl)
            self.assertIn("C", pl._routes, pl._route_err)
        finally:
            pl.close()

    def test_broken_routes_file_does_not_raise(self):
        from raspi.auto import mapstore
        from raspi.auto.slam2d_route import Slam2dRoute
        mapstore.save_routes("m", '{"groups": [1]}')
        pl = Slam2dRoute()
        try:
            pl.request_load("m")                           # 例外にしない
            self.assertIn("経路の設定を読めない", pl._note)
            self._wait(pl)
            self.assertIn("auto", pl._routes)
        finally:
            pl.close()

    def test_stop_route_is_followed_from_its_start(self):
        """★ 1周回ってから止まる経路は、始めと終わりが同じ場所を通る。始点から追う。"""
        from concurrent.futures import Future

        from raspi.auto.slam2d_route import Slam2dRoute, _remaining
        th = np.linspace(0.0, 2.0 * np.pi * 1.15, 300)        # 1.15 周（終わりが始めに重なる）
        xy = 2.0 * np.column_stack([np.cos(th), np.sin(th)])
        seg = np.hypot(*np.diff(xy, axis=0).T)
        line = rl_mod.RaceLine(xy=xy, v=np.ones(300), kappa=np.full(300, 0.5),
                               length=float(seg.sum()), closed=False)
        # 走り出した直後の車は、終わりの区間の点（ここでは 270 番目）の上にも居る
        pose = (float(xy[270, 0]), float(xy[270, 1]), float(th[270] + np.pi / 2))
        self.assertLess(_remaining(line, pose), 2.0)           # 全体から探すと「残りわずか」
        self.assertGreater(_remaining(line, pose, 0), 12.0)    # 始点から追えば1周強
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            f: Future = Future()
            f.set_result((line, "注意"))
            pl._stopping, pl._stop_job = "P", f
            # 車は終わりの区間（270 番目）の上＝始点の側では 10 番目あたりの上に居る
            with mock.patch.object(pl, "slam", SimpleNamespace(pose=np.array(pose))):
                pl._poll()
            self.assertEqual(pl._switch.active_key, "stop")
            # 乗り換えた周期の位置から合流する（次の周期の `_race_drive` が `_join_back` を引く）
            self.assertFalse(pl._joined)
            self.assertFalse(pl._join_tried)
            # 全体の最寄り（終わり側）ではなく、始点の側の最初の谷から追う
            self.assertLess(abs(pl._hint - 10), 3)
            self.assertEqual(pl._stop_error, "注意")
        finally:
            pl.close()

    def test_stop_route_starts_ahead_on_the_current_line(self):
        """★ 停止経路は今の線を計算の時間ぶん先へ進んだ点から引き、そこまでは今の線を頭に付ける。計算が終わって
        乗り換えた周期の車は今の線の上に居る（今の位置から引くと、別に最適化した線へ途中から乗ってヘアピンや
        すぐ先の枝で壁に当たった。sim.bench real_20261211）。"""
        from raspi.auto import slam2d_route as sr
        from raspi.msgs import VehicleState
        n = 400
        th = np.linspace(0, 2 * np.pi, n, endpoint=False)
        ring = rl_mod.RaceLine(xy=5.0 * np.column_stack([np.cos(th), np.sin(th)]), v=np.full(n, 2.0),
                               kappa=np.full(n, 0.2), length=2 * np.pi * 5.0)
        pl = sr.Slam2dRoute()
        try:
            pl._switch.set_active("A", ring)
            pl._hint = 10
            start, v0, head, here = pl._stop_start((float(ring.xy[10, 0]), float(ring.xy[10, 1]), 0.0),
                                             VehicleState(speed=2.0))
            lead = 2.0 * sr._STOP_PREFIX_S
            self.assertAlmostEqual(head.length, lead, delta=0.15)
            self.assertFalse(head.closed)
            np.testing.assert_allclose(head.xy[0], ring.xy[10])
            # 引き始める点は頭の続き（今の線の上）で、向きは今の線の接線
            self.assertLess(math.hypot(start[0] - head.xy[-1, 0], start[1] - head.xy[-1, 1]), 0.15)
            self.assertAlmostEqual(math.hypot(start[0], start[1]), 5.0, delta=0.01)
            tang = math.atan2(start[1], start[0]) + math.pi / 2
            self.assertAlmostEqual((start[2] - tang + math.pi) % (2 * math.pi) - math.pi, 0.0, delta=0.05)
            self.assertEqual(v0, 2.0)
            np.testing.assert_allclose(here[0][:2], ring.xy[10])          # 分岐を過ぎるときの代わり（今の位置）
            # 頭を付けた経路は今の線の点から始まる
            tail = rl_mod.RaceLine(xy=np.array([[start[0], start[1]], [start[0] + 0.1, start[1]]]),
                                   v=np.ones(2), kappa=np.zeros(2), length=0.1, closed=False)
            joined = sr._prepend(head, tail)
            self.assertEqual(len(joined), len(head) + 2)
            self.assertGreater(joined.length, head.length)
            # 止まっていれば今の位置から引く
            start, _v, head, _here = pl._stop_start((float(ring.xy[10, 0]), float(ring.xy[10, 1]), 0.0),
                                             VehicleState(speed=0.0))
            self.assertIsNone(head)
        finally:
            pl.close()

    def test_stop_route_is_retried_later(self):
        """停止経路を作れなくても、少し進んだらもう一度試す（毎周期は投げない）。"""
        from concurrent.futures import Future

        from raspi.auto.route_config import Stop
        from raspi.auto.slam2d_route import Slam2dRoute
        from raspi.msgs import VehicleState
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            pl._switch.set_active("A", pl._routes["A"])
            pl._hint = 0
            pl._cfg.mission = {"laps": 1, "then": "P"}
            pl._cfg.stops = {"P": Stop(6.0, 2.5)}
            pl.laps = 1
            pl._race_t = 10.0
            f: Future = Future()
            f.set_exception(RuntimeError("boom"))
            pl._stopping, pl._stop_job = "P", f
            pl._poll()
            p = pl.merged({})
            pose = tuple(pl._routes["A"].xy[0]) + (0.0,)
            pl._maybe_finish(pose, VehicleState(speed=1.0), p)
            self.assertIsNone(pl._stop_job)
            pl._race_t = 11.5
            pl._maybe_finish(pose, VehicleState(speed=1.0), p)
            self.assertIsNotNone(pl._stop_job)
            line, _warn = pl._stop_job.result(timeout=30)
            self.assertFalse(line.closed)
        finally:
            pl.close()

    def test_build_without_any_route_still_saves_the_map(self):
        """★ 経路が1本も作れなくても、地図は保存して DONE へ進む（BUILD で固まらない）。"""
        from raspi.auto import mapstore
        from raspi.auto.slam2d_raceline import BUILD, DONE
        from raspi.auto.slam2d_route import Slam2dRoute
        from raspi.msgs import AutoState
        pl = Slam2dRoute()
        try:
            pl.phase = BUILD
            pl._graph = graph_of(oval())
            pl._route_err = {"auto": "スタートから戻ってくる周回ルートが無い"}
            p = pl.merged({})
            st = pl._build(AutoState(), p)
            self.assertEqual(pl.phase, DONE)
            self.assertIn("周回ルートが無い", st.reason)
            self.assertTrue(pl._saved_map_name)
            saved = mapstore.load_map(pl._saved_map_name)
            self.assertIsNotNone(saved)
            self.assertEqual(len(saved.raceline_xy), 0)
            self.assertIn("経路が無い", pl._done(AutoState()).reason)
            # ラインの無い地図も、経路を自前で作るこの planner なら読める
            pl.request_load(pl._saved_map_name)
            self.assertEqual(pl._load_error, "")
            self.assertIsNone(pl.path)
        finally:
            pl.close()

    def test_race_start_is_initialised_even_if_a_route_was_chosen_in_locate(self):
        """★ LOCATE の間に切替ボタン・信号が来ても、走り出しの初期化を飛ばさない。"""
        from raspi.auto.slam2d_raceline import RACE
        from raspi.auto.slam2d_route import Slam2dRoute
        from raspi.msgs import AutoState, Scan, VehicleState
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            pl.request_route("B", "gui")                   # まだ走り出していない
            self.assertEqual(pl._switch.active_key, "B")
            pl._race_t, pl._lap_s, pl._prev_idx, pl.laps = 123.0, 7.0, 80, 3   # 前回の残り
            ver = pl._route_ver
            x, y = pl._routes["B"].xy[0]
            pl.slam.set_pose(float(x), float(y), 0.0)
            pl.phase = RACE
            pl._dt = 0.1
            st = AutoState(match_score=1.0)
            p = pl.merged({})
            pl._race(st, Scan(dist=[3.0] * 360, sector_seen=[True] * 12),
                     VehicleState(speed=0.0), p, False)
            self.assertTrue(pl._race_started)
            self.assertEqual(pl._switch.active_key, "B")
            self.assertLess(pl._race_t, 1.0)
            self.assertEqual(pl.laps, 0)
            self.assertLess(abs(pl._lap_s), 1.0)
            self.assertGreater(pl._route_ver, ver)          # GUI へ今の経路を配り直す
        finally:
            pl.close()

    def test_low_battery_stops_route_race(self):
        """駆動電池の電圧低下で止まる判断（`_low_batt`）は GUI で使う `slam2d_route` でも効く。
        ★以前は `_race` が親の写しで、この呼び出しが抜けていた。"""
        from raspi.auto.slam2d_raceline import RACE
        from raspi.auto.slam2d_route import Slam2dRoute
        from raspi.msgs import AutoState, Scan, VehicleState
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            x, y = pl._routes["A"].xy[0]
            pl.slam.set_pose(float(x), float(y), 0.0)
            pl.phase = RACE
            pl._dt = 0.1
            pl._batt_stop = True                           # 警告が batt_low_s 続いた後
            st = pl._race(AutoState(match_score=1.0), Scan(dist=[3.0] * 360, sector_seen=[True] * 12),
                          VehicleState(speed=1.0), pl.merged({}), False)
            self.assertEqual(st.target_speed, 0.0)
            self.assertIn("電圧低下", st.reason)
        finally:
            pl.close()

    def test_line_key_includes_kappa_track(self):
        """`kappa_track` は経路の曲率の上限を決めるので、変えたら経路を作り直す。"""
        from raspi.auto.slam2d_route import Slam2dRoute
        p = Slam2dRoute().merged({})
        q = dict(p, kappa_track=p["kappa_track"] + 0.1)
        self.assertNotEqual(Slam2dRoute._line_key(p), Slam2dRoute._line_key(q))

    def test_race_clock_runs_while_detouring(self):
        """★ ミッションの時間は走行を開始してからの実時間。Hybrid A* の迂回中も進む（駐車の 1 分を逃さない）。"""
        from raspi.auto.slam2d_raceline import DETOUR, RACE
        from raspi.auto.slam2d_route import Slam2dRoute
        from raspi.msgs import AutoState, Scan, VehicleState
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            x, y = pl._routes["A"].xy[0]
            pl.slam.set_pose(float(x), float(y), 0.0)
            pl.phase = RACE
            pl._dt = 0.1
            p = pl.merged({})
            scan = Scan(dist=[3.0] * 360, sector_seen=[True] * 12)
            t0 = 50 * 10**9
            pl._race(AutoState(match_score=1.0), scan, VehicleState(t_capture=t0), p, False)
            self.assertTrue(pl._race_started)
            self.assertLess(pl._race_t, 0.2)
            pl.phase = DETOUR
            with mock.patch.object(pl, "_detour_step", side_effect=lambda st, *a: st):
                pl._race(AutoState(match_score=1.0), scan, VehicleState(t_capture=t0 + 40 * 10**9), p, False)
            self.assertAlmostEqual(pl._race_t, 40.0, places=3)
        finally:
            pl.close()

    def test_race_clock_starts_at_engage(self):
        """★ ミッションの時計は「走行を開始」（engage）を押した時刻から。LOCATE・経路待ちの間も進む。"""
        from raspi.auto.slam2d_raceline import RACE
        from raspi.auto.slam2d_route import Slam2dRoute
        from raspi.msgs import AutoState, Scan, VehicleState
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            pl.set_engaged(False)
            t0 = 50 * 10**9
            pl.on_vehicle_state(VehicleState(t_capture=t0 - 10**9))
            pl.set_engaged(True)
            pl.on_vehicle_state(VehicleState(t_capture=t0))          # ここが起点
            x, y = pl._routes["A"].xy[0]
            pl.slam.set_pose(float(x), float(y), 0.0)
            pl.phase = RACE
            pl._dt = 0.1
            p = pl.merged({})
            scan = Scan(dist=[3.0] * 360, sector_seen=[True] * 12)
            pl._race(AutoState(match_score=1.0), scan, VehicleState(t_capture=t0 + 7 * 10**9), p, False)
            self.assertTrue(pl._race_started)
            self.assertAlmostEqual(pl._race_t, 7.0, places=3)
        finally:
            pl.close()

    def test_relocalization_keeps_lap_progress_and_clock(self):
        """★ 走行の途中の再特定（`_begin_race` の呼び直し）で、周回の数えかけと時計を消さない。"""
        from raspi.auto.slam2d_raceline import RACE
        from raspi.auto.slam2d_route import Slam2dRoute
        from raspi.msgs import AutoState, Scan, VehicleState
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            x, y = pl._routes["A"].xy[0]
            pl.slam.set_pose(float(x), float(y), 0.0)
            pl.phase = RACE
            pl._dt = 0.1
            p = pl.merged({})
            scan = Scan(dist=[3.0] * 360, sector_seen=[True] * 12)
            t0 = 50 * 10**9
            pl._race(AutoState(match_score=1.0), scan, VehicleState(t_capture=t0), p, False)
            gate = pl._lap_gate
            self.assertAlmostEqual(gate[0], float(x), places=6)
            pl._lap_s, pl._lap_frac, pl.laps = 7.0, 0.6, 2
            pl._begin_race(AutoState())
            self.assertEqual((pl._lap_s, pl._lap_frac, pl._lap_gate, pl.laps), (7.0, 0.6, gate, 2))
            pl._race(AutoState(match_score=1.0), scan, VehicleState(t_capture=t0 + 30 * 10**9), p, False)
            self.assertAlmostEqual(pl._race_t, 30.0, places=3)
        finally:
            pl.close()

    def test_stuck_on_the_stop_path_hands_over_or_stops(self):
        """★ 停止経路の途中で進めなくなったら、計画速度のまま壁を押し続けない（`surge_20261124_075042`
        で 7A・12 秒）。駐車の停止点なら今の位置から `ParkToPoint` へ、ただの停止点は止まる。"""
        from raspi.auto.route_config import Stop
        from raspi.auto.slam2d_route import PARK, STOPPED, Slam2dRoute
        from raspi.msgs import AutoState, VehicleState
        for mode, phase in (("park", PARK), ("stop", STOPPED)):
            pl = Slam2dRoute()
            try:
                pl.request_load("m")
                self._wait(pl)
                pl.slam.set_pose(2.0, 0.0, 0.0)
                pl._stopping, pl._stop = "P", Stop(8.0, 0.0, yaw=0.0, mode=mode)
                p = pl.merged({})
                pl._dt = 0.1
                path = _straight(0, 0)
                st = AutoState(target_speed=1.0, ready=True)
                pl._approach_stop(st, path, pl.slam.pose, VehicleState(speed=0.0, armed=True), p)
                self.assertFalse(st.brake)                  # まだ数えていない
                pl._stuck_t = p["stuck_s"] + 0.1
                st = AutoState(target_speed=1.0, ready=True)
                pl._approach_stop(st, path, pl.slam.pose, VehicleState(speed=0.0, armed=True), p)
                self.assertTrue(st.brake)
                self.assertEqual(st.target_speed, 0.0)
                self.assertEqual(pl.phase, phase)
                self.assertEqual(pl._park is not None, mode == "park")
            finally:
                pl.close()

    def test_failed_park_is_retried_from_the_current_pose(self):
        """★ 駐車（`ParkToPoint`）が失敗しても止まったままにしない。上限まで今の自己位置から出し直す。"""
        from raspi.auto.route_config import Stop
        from raspi.auto.slam2d_route import _PARK_RETRIES, PARK, Slam2dRoute
        from raspi.msgs import AutoState, Scan, VehicleState
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            pl.slam.set_pose(5.0, 2.5, 0.0)
            pl._stopping, pl._stop = "P", Stop(5.6, 2.5, yaw=0.0, mode="park")
            pl._start_park()
            self.assertEqual(pl.phase, PARK)
            scan = Scan(dist=[3.0] * 360, sector_seen=[True] * 12)
            p = pl.merged({})
            pl._dt = 0.1
            for i in range(_PARK_RETRIES + 2):
                pl._park._phase = "失敗"
                pl._park._failed_reason = "テスト"
                first = pl._park
                pl._park_step(AutoState(), scan, VehicleState(t_capture=10**9 * (i + 1)), p)
                if i < _PARK_RETRIES:
                    self.assertIsNot(pl._park, first)
                    self.assertFalse(pl._park.failed)
                else:
                    self.assertIs(pl._park, first)
            self.assertEqual(pl._park_tries, _PARK_RETRIES)
        finally:
            pl.close()

    def test_stop_failure_is_not_resubmitted(self):
        from concurrent.futures import Future

        from raspi.auto.route_config import Stop
        from raspi.auto.slam2d_route import Slam2dRoute
        from raspi.msgs import VehicleState
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            pl._cfg.mission = {"laps": 1, "then": "P"}
            pl._cfg.stops = {"P": Stop(6.0, 2.5)}
            pl.laps = 1
            f: Future = Future()
            f.set_exception(RuntimeError("boom"))
            pl._stopping, pl._stop_job = "P", f
            pl._poll()
            self.assertEqual(pl._stopping, "")
            self.assertIn("boom", pl._stop_error)
            p = pl.merged({})
            pl._maybe_finish((2.0, 1.0, 0.0), VehicleState(speed=1.0), p)
            self.assertIsNone(pl._stop_job)                # 毎周期投げ直さない
        finally:
            pl.close()

    def test_snapshot_is_reused_until_routes_change(self):
        from raspi.auto.slam2d_route import Slam2dRoute
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            m1 = pl.snapshot()
            m2 = pl.snapshot()
            self.assertIs(m2, m1)
            self.assertIs(m2.routes, m1.routes)           # 詰め直していない
            seq1 = m1.route_seq
            pl._set_active("A", pl._routes["A"])
            m3 = pl.snapshot()
            self.assertGreater(m3.route_seq, seq1)        # 版が進む（配り直される）
            self.assertEqual(m3.route_active, "A")
        finally:
            pl.close()

    def test_snapshot_before_start_shows_the_rebuilt_route(self):
        # 走り出す前（LOCATED）に避ける範囲を保存したら、太線（raceline）が作り直した経路になる。
        # 地図ファイルのラインのままだと「走行を開始するまで再計算されない」ように見えた
        from raspi.auto.slam2d_route import Slam2dRoute
        pl = Slam2dRoute()
        try:
            pl.request_load("m")
            self._wait(pl)
            m = pl.snapshot()
            self.assertEqual(m.route_active, "A")         # 設定の開始グループ
            np.testing.assert_allclose(m.raceline, pl._routes["A"].xy.reshape(-1), atol=1e-9)
            pl.request_routes(json.dumps({"groups": {"A": [[2.0, 1.0, 0.0], [3.5, 2.5]]},
                                          "active": "A"}))
            self._wait(pl)
            m2 = pl.snapshot()
            self.assertGreater(m2.route_seq, m.route_seq)
            np.testing.assert_allclose(m2.raceline, pl._routes["A"].xy.reshape(-1), atol=1e-9)
            self.assertNotEqual(len(m2.raceline), len(m.raceline))
        finally:
            pl.close()

    def test_bad_routes_are_reported_not_raised(self):
        from raspi.auto.slam2d_route import Slam2dRoute
        pl = Slam2dRoute()
        try:
            pl.request_routes('{"groups": {"Z": []}}')
            self.assertIn("Z", pl._note)
        finally:
            pl.close()


class TestLapCount(unittest.TestCase):
    """`Slam2dRoute._count_lap`: 最寄り点の揺れで周回を数え間違えない。"""

    def setUp(self):
        from raspi.auto.slam2d_route import Slam2dRoute
        self.pl = Slam2dRoute()
        th = np.linspace(0, 2 * np.pi, 100, endpoint=False)
        xy = np.column_stack([np.cos(th), np.sin(th)])
        self.path = rl_mod.RaceLine(xy=xy, v=np.ones(100), kappa=np.ones(100),
                                    length=2 * np.pi)

    def tearDown(self):
        self.pl.close()

    def test_jitter_before_start_line_is_not_a_lap(self):
        # 終端の直前から走り出し、最寄り点が1つ戻ってから先頭へ回る
        for i in (97, 96, 97, 98, 99, 0, 1, 2):
            self.pl._count_lap(self.path, i)
        self.assertEqual(self.pl.laps, 0)

    def test_full_lap_is_counted_once(self):
        for i in list(range(0, 100, 3)) + [1, 4]:
            self.pl._count_lap(self.path, i)
        self.assertEqual(self.pl.laps, 1)

    def test_grip_learning_is_gated_before_stopping_for_lost_localization(self):
        """自己位置が信用できずに止まる周期にも、横グリップの学習のゲートを閉じる。"""
        from raspi.auto.slam2d_raceline import RACE
        from raspi.msgs import AutoState, VehicleState
        pl = self.pl
        pl.phase = RACE
        pl._race_started = True
        pl._routes = {"auto": self.path}
        pl._switch.set_active("auto", self.path)
        pl.grip.gate = ""                                   # 前の周期は学習してよかった
        p = type(pl).merged({"grip_learn": 1})
        st = pl._race(AutoState(match_score=0.0), None, VehicleState(t_capture=5), p, True)
        self.assertFalse(st.ready)
        self.assertEqual(pl.grip.gate, "走行を抑えている")


class TestObstacleFreeMask(unittest.TestCase):
    def test_cached_mask_gives_same_detection(self):
        from raspi.nav import obstacles as obs_mod
        from raspi.nav.deskew import Points
        g = occgrid_from_trinary(oval(), resolution=RES, origin=(0.0, 0.0), seq=0)
        ang = np.radians(np.arange(0, 360, 2.0))
        r = np.full(ang.size, 3.0)
        r[:8] = 0.5                                        # 前方の空きに物がある
        x, y = r * np.cos(ang), r * np.sin(ang)
        pts = Points(x=x, y=y, hit=np.ones(ang.size, dtype=bool), t_ref_ns=0, corrected=False)
        pose = (2.0, 1.0, 0.0)
        a = obs_mod.detect(g, pts, pose, wall_pad=0.1)
        b = obs_mod.detect(g, pts, pose, wall_pad=0.1, free=obs_mod.free_mask(g, 0.1))
        # 点の配列（`Obstacle.pts`）を持つので、タプルの `==` では比べられない
        self.assertEqual([o[:4] for o in a], [o[:4] for o in b])
        self.assertTrue(a)


class TestJoinAndRejoin(unittest.TestCase):
    """走り出しの減速と、外れたときの乗り直し（`slam2d_raceline` と `slam2d_route` 共通）。"""

    def setUp(self):
        from raspi.auto.slam2d_raceline import Slam2dRaceLine
        self.pl = Slam2dRaceLine()
        self.p = {"join_speed": 0.5, "max_cross": 0.5}
        self.path = _straight(0, 0)

    def _pp(self, cross, index=10):
        from types import SimpleNamespace
        return SimpleNamespace(cross_track=cross, index=index)

    def test_caps_speed_until_on_path(self):
        from raspi.msgs import AutoState
        st = AutoState(target_speed=2.0)
        self.pl._join_cap(st, self._pp(0.25), self.path, (1.0, 0.25, 0.0), self.p)
        self.assertEqual(st.target_speed, 0.5)
        st = AutoState(target_speed=2.0)
        self.pl._join_cap(st, self._pp(0.02), self.path, (1.0, 0.02, 0.0), self.p)
        self.assertEqual(st.target_speed, 2.0)              # 乗ったら抑えない
        self.assertTrue(self.pl._joined)

    def test_rejoins_after_stopping(self):
        from raspi.msgs import AutoState, VehicleState
        self.pl._joined = True
        self.pl._dt = 0.125                                # 8回でちょうど1秒（浮動小数の誤差なし）
        still = VehicleState(speed=0.0)
        for _ in range(7):
            self.assertTrue(self.pl._off_route(AutoState(), self._pp(0.6), still, self.p, self.path))
        self.assertTrue(self.pl._joined)                   # まだ1秒たっていない
        self.pl._off_route(AutoState(), self._pp(0.6), still, self.p, self.path)
        self.assertFalse(self.pl._joined)                  # 1秒止まったら乗り直す
        self.assertEqual(self.pl._rejoins, 1)
        # 乗り直し中は上限 1.5 倍（0.6m では止めない）
        self.assertFalse(self.pl._off_route(AutoState(), self._pp(0.6), still, self.p, self.path))

    def test_closed_path_rejoins_with_hybrid_astar(self):
        """閉じた経路で外れすぎたら、止まって少し待ってから Hybrid A* で経路の先へ戻る。

        ★ 追従だけで乗り直すと、壁の側へ切って当たり `join_speed` で壁を押し続けた（sim.bench --hijack）。
        """
        from raspi.msgs import AutoState, VehicleState
        calls = []
        self.pl._start_detour = lambda st, path, index, hit, dist, p, why, extra=0.0: \
            calls.append((index, hit, extra))
        closed = rl_mod.RaceLine(xy=self.path.xy, v=self.path.v, kappa=self.path.kappa,
                                 length=self.path.length, closed=True)
        self.pl._joined = True
        self.pl._dt = 0.1
        moving = VehicleState(speed=0.5, armed=True)
        self.assertTrue(self.pl._off_route(AutoState(), self._pp(0.6), moving, self.p, closed))
        self.assertEqual(calls, [])                        # 止まるまでは入らない
        still = VehicleState(speed=0.0, armed=True)
        for _ in range(5):
            self.assertTrue(self.pl._off_route(AutoState(), self._pp(0.6), still, self.p, closed))
        self.assertEqual(len(calls), 1)
        self.assertEqual(calls[0][0], 10)
        self.assertAlmostEqual(calls[0][2], 0.6)           # 外れたぶん目標を先へ置く
        # Hybrid A* を使い切ったら、従来どおり最寄り点を探し直して乗り直す
        from raspi.auto.slam2d_raceline import DETOUR_TRIES
        self.pl._detour_tries = DETOUR_TRIES
        for _ in range(10):
            self.pl._off_route(AutoState(), self._pp(0.6), still, self.p, closed)
        self.assertEqual(len(calls), 1)
        self.assertFalse(self.pl._joined)


def split_lane() -> np.ndarray:
    """9×7m の周回路で、上の直線をひし形の小島で2本の枝に分けたもの（分岐のあるコース）。"""
    t = _canvas(9.0, 7.0)
    _rect(t, 0.5, 0.5, 8.5, 6.5, 1)
    _box_wall(t, 0.5, 0.5, 8.5, 6.5)
    _rect(t, 1.5, 1.5, 7.5, 3.6, 2)
    yy, xx = np.mgrid[0:t.shape[0], 0:t.shape[1]]
    x, y = (xx + 0.5) * RES, (yy + 0.5) * RES
    t[np.abs(x - 4.5) / 1.2 + np.abs(y - 5.05) / 0.45 <= 1.0] = 2
    return t


class TestGroupIsFullLap(unittest.TestCase):
    """グループの経路は「スタートから出て戻る周回のうち、経由点の枝を通るもの」の最速。

    ★ 経由点を順に結ぶだけ（`plan_loop`）だと、枝に1点置いただけのグループが2本の枝でできた
    島を回る小さな輪になり、スタートへ戻らずに回り続けた（実機 `surge_20261128_065625`）。
    """

    LOWER, UPPER = Waypoint(4.5, 4.05), Waypoint(4.5, 6.05)
    START = Waypoint(3.0, 1.0, 0.0)

    def setUp(self):
        from raspi.auto import slam2d_route as R
        self.R = R
        self.t = split_lane()
        xs = np.linspace(1.5, 7.0, 30)
        self.traj = np.column_stack([xs, np.full_like(xs, 1.0)])   # 下の直線を +x 向き
        s = R.Slam2dRoute()
        self.p = {q.key: q.default for q in s.params}
        self.vehicle = s.vehicle

    def _build(self, groups, auto_start=START):
        return self.R._compute_routes(self.t, RES, (0.0, 0.0), (3.5, 1.0), self.traj, groups,
                                      self.p, self.vehicle, None, auto_start=auto_start,
                                      refine=False)

    @staticmethod
    def _dist(rl, w) -> float:
        return float(np.hypot(*(rl.xy - [w.x, w.y]).T).min())

    def test_plan_loop_alone_circles_the_island(self):
        # 前提の確認（この地図で問題が起きること）: 経由点1点を順に結ぶと上の分岐だけの輪になる
        g = graph_of(self.t, self.traj)
        rp = plan_loop(g, [self.LOWER], turn_max_deg=self.p["turn_max_deg"])
        self.assertGreater(rp.xy[:, 1].min(), 3.6)

    def test_branch_waypoint_picks_the_lap_through_that_branch(self):
        out = self._build({"A": [self.LOWER], "B": [self.UPPER]})
        self.assertEqual(set(out.routes), {"auto", "A", "B"}, out.errors)
        for key in ("A", "B"):
            rl = out.routes[key]
            self.assertLess(self._dist(rl, self.START), 0.3, key)       # スタートを通る
            self.assertLess(rl.xy[:, 1].min(), 1.5, key)                # 下の直線まで回る
        # それぞれ指定した枝だけを通る
        self.assertLess(self._dist(out.routes["A"], self.LOWER), 0.45)
        self.assertGreater(self._dist(out.routes["A"], self.UPPER), 1.0)
        self.assertLess(self._dist(out.routes["B"], self.UPPER), 0.45)
        self.assertGreater(self._dist(out.routes["B"], self.LOWER), 1.0)
        # 同じ周回を選んでも線は別の物（切替の「同じ経路」の判定は `is` で見る）
        self.assertIsNot(out.routes["A"], out.routes["auto"])

    def test_no_lap_covers_falls_back_through_the_start(self):
        # 周回の向きと逆に枝を通れという経由点: 1周で通る周回は無い。スタートを先頭に足して
        # 順に結ぶ（スタートへ戻らない輪にはしない）。理由は GUI に出す
        out = self._build({"C": [Waypoint(4.5, 4.05, 0.0)]})
        self.assertIn("C", out.routes, out.errors)
        self.assertLess(self._dist(out.routes["C"], self.START), 0.3)
        self.assertIn("スタートと経由点を順に結んだ", out.warnings["C"])

    def test_without_start_keeps_plan_loop(self):
        # スタートの分からない地図（軌跡も保存した線も無い）は従来どおり経由点を順に結ぶ
        out = self._build({"A": [self.LOWER]}, auto_start=None)
        self.assertIn("A", out.routes, out.errors)
        self.assertGreater(out.routes["A"].xy[:, 1].min(), 3.6)


class TestAutoStartAtCorner(unittest.TestCase):
    """通路の角にあるスタートは、細線化の中心線から通常の吸着半径（0.6m）を超えて離れる。
    自動経路はその場合だけ半径を広げて作る（magp_a2 で「0.6m以内に道が無い」になった）。"""

    def test_corner_start_still_builds_auto_route(self):
        from raspi.auto import slam2d_route as R
        s = R.Slam2dRoute()
        p = {q.key: q.default for q in s.params}
        t = oval()
        start = Waypoint(0.52, 0.52, 0.0)      # 外周の角（中心線から約0.67m）
        g = graph_of(t)
        with self.assertRaises(RouteError):
            snap(g, start.x, start.y, 0.6)
        out = R._compute_routes(t, RES, (0.0, 0.0), (3.5, 1.0), None, {}, p, s.vehicle,
                                None, auto_start=start, refine=False)
        self.assertIn("auto", out.routes, out.errors)


class TestRouteSelectBus(unittest.TestCase):
    """信号認識の受け口（`route/select`）が `signal` から planning_node まで通るか。"""

    def setUp(self):
        import os
        import tempfile
        self._tmp = tempfile.TemporaryDirectory()
        self._old = os.environ.get("SURGE_BUS_DIR")
        os.environ["SURGE_BUS_DIR"] = self._tmp.name

    def tearDown(self):
        import os
        if self._old is None:
            os.environ.pop("SURGE_BUS_DIR", None)
        else:
            os.environ["SURGE_BUS_DIR"] = self._old
        self._tmp.cleanup()

    def test_owner_and_round_trip(self):
        import time

        from raspi.bus import LATEST, Publisher, Subscriber
        from raspi.bus.zbus import endpoint_for_node, endpoints_for_topic
        from raspi.msgs.types import TOPIC_ROUTE_SELECT, RouteSelect

        self.assertEqual(endpoints_for_topic(TOPIC_ROUTE_SELECT), [endpoint_for_node("signal")])
        pub = Publisher("signal")
        sub = Subscriber({TOPIC_ROUTE_SELECT: LATEST})
        try:
            got = []
            end = time.monotonic() + 2.0
            while not got and time.monotonic() < end:
                pub.send(TOPIC_ROUTE_SELECT, RouteSelect(value="left", event_id=7))
                got = sub.poll(20)
            self.assertTrue(got)
            topic, msg = got[-1]
            self.assertEqual(topic, TOPIC_ROUTE_SELECT)
            self.assertEqual((msg.value, msg.event_id), ("left", 7))
        finally:
            sub.close()
            pub.close()

    def test_planning_node_applies_once_per_event(self):
        from types import SimpleNamespace

        from raspi.msgs.types import RouteSelect
        from raspi.nodes.planning_node import PlanningNode

        calls = []
        node = SimpleNamespace(
            _last_route_select=("", 0), _route_select_seen=True, quiet=True,
            planner=SimpleNamespace(request_signal=lambda v, s: calls.append((v, s))))
        for _ in range(3):                  # 同じ要求を繰り返し流されても1回
            PlanningNode._apply_route_select(node, RouteSelect(value="left", event_id=1))
        PlanningNode._apply_route_select(node, RouteSelect(value="left", event_id=2))
        PlanningNode._apply_route_select(node, RouteSelect(value="right", event_id=2))
        self.assertEqual([v for v, _ in calls], ["left", "left", "right"])


class TestObstacleResponse(unittest.TestCase):
    """障害物への反応（`Slam2dRaceLine._obstacle_response`、`slam2d_route` と共通）。"""

    def setUp(self):
        from raspi.auto.slam2d_raceline import Slam2dRaceLine
        from raspi.nav.obstacles import Obstacle
        self.pl = Slam2dRaceLine()
        self.pl._dt = 0.1
        self.p = {s.key: s.default for s in self.pl.params}
        self.hit = Obstacle(1.3, 0.0, 0.1, 5)
        th = np.linspace(0, 2 * np.pi, 200, endpoint=False)
        ring = 3.0 * np.column_stack([np.cos(th), np.sin(th)])
        self.closed = rl_mod.RaceLine(xy=ring, v=np.full(200, 1.5), kappa=np.full(200, 1 / 3),
                                      length=2 * np.pi * 3.0)

    def tearDown(self):
        self.pl.close()

    def _respond(self, path, hit, dist, *, speed, armed=True, target=1.5, **over):
        from raspi.msgs import AutoState, VehicleState
        st = AutoState(target_speed=target, ready=True)
        vs = VehicleState(speed=speed, armed=armed)
        return self.pl._obstacle_response(st, hit, dist, vs, {**self.p, **over}, path, 10), st

    def test_open_path_slows_for_an_obstacle(self):
        """★ 停止点へ向かう開いた経路でも、「避ける」が有効なら止まれる速度へ落とす。

        以前は開いた経路で減速も制動もしなかった（`obstacle_stop` が 0 のとき素通し）。
        """
        # 1.0m 先（車間 0.7m）なら、校正の制動の上限（約 2.9m/s²）でも 1.5m/s のままでは止まり切れない
        handled, st = self._respond(_straight(0, 0), self.hit, 1.0, speed=1.5, obstacle_avoid=1)
        self.assertTrue(handled)
        self.assertLess(st.target_speed, 1.5)
        self.assertFalse(st.brake)
        # 目の前まで来たら制動する。横へは避けない
        handled, st = self._respond(_straight(0, 0), self.hit, 0.55, speed=0.0, obstacle_avoid=1)
        self.assertTrue(handled)
        self.assertTrue(st.brake)
        self.assertEqual(self.pl.phase, "EXPLORE")
        self.assertIsNone(self.pl._avoid)

    def test_open_path_detours_around_a_still_obstacle(self):
        """★ 停止経路の上の止まった物は、`avoid_wait` 待っても動かなければ Hybrid A* で抜ける（どくまで待たない）。
        2026-12-11 `surge_20261211_070102`: 停止経路の上で止まり続け、駐車できなかった。抜けた後の最寄り点は
        目標の点の周りから探す（1周回ってから止まる経路の終わりの区間へ貼り付かない）。"""
        path = _straight(0, 0)
        for _ in range(int(self.p["avoid_wait"] / self.pl._dt) + 5):
            handled, st = self._respond(path, self.hit, 0.55, speed=0.0, obstacle_avoid=1)
            if self.pl.phase == "DETOUR":
                break
        self.assertTrue(handled)
        self.assertEqual(self.pl.phase, "DETOUR")
        self.assertGreater(self.pl._detour_goal, 10)
        self.assertEqual(self.pl._detour_from, 10)

    def test_closed_path_takes_the_overtake_plan(self):
        """閉じた経路の上の静止物: 追い抜きの計画（`_overtake_step` → `overtake.plan` → `_ot_apply` → `_ot_take`）を
        通して、横へずれた一時経路に乗る。"""
        from raspi.msgs import VehicleState
        from raspi.nav.obstacles import Obstacle
        th = np.linspace(0, 2 * np.pi, 400, endpoint=False)
        ring = rl_mod.RaceLine(xy=5.0 * np.column_stack([np.cos(th), np.sin(th)]), v=np.full(400, 1.5),
                               kappa=np.full(400, 0.2), length=2 * np.pi * 5.0)
        a = 3.0 / 5.0
        self.pl.obstacles.obs = [Obstacle(5.0 * math.cos(a), 5.0 * math.sin(a), 0.08, 5)]
        self.pl._hint = 0
        res = self.pl._overtake_step(ring, (5.0, 0.0, math.pi / 2), VehicleState(speed=1.0, armed=True),
                                     {**self.p, "obstacle_avoid": 1})
        self.assertEqual(res.status, "avoid")
        self.assertEqual(self.pl._avoid_how, "追い抜き")
        self.assertIsNotNone(self.pl._avoid_path)
        self.assertGreater(float(np.abs(self.pl._avoid_path.xy - ring.xy).max()), 0.2)

    def test_overtake_path_speed_starts_at_the_car(self):
        """★ 一時経路の速度は車の位置から先だけで決まる。車より後ろ（接線のためにずらし、その先で元の経路へ段で
        戻る所）の曲率で落ちた速度から、前向きの加速の上限が車の位置まで伝わらない（以前は線で 3.5m/s の所で
        目標が約 2m/s になり、追い抜きの最中に減速していた）。"""
        from raspi.nav import overtake as ot
        n = 600
        xy = np.column_stack([np.arange(n) * 0.1, np.zeros(n)])
        th = np.linspace(0, np.pi, 60)
        # 長い直線を持つ閉じた経路（直線 60m の往復を半円でつなぐ）
        top = np.column_stack([np.arange(n)[::-1] * 0.1, np.full(n, 6.0)])
        arc1 = np.column_stack([60.0 + 3.0 * np.sin(th), 3.0 - 3.0 * np.cos(th)])
        arc2 = np.column_stack([-3.0 * np.sin(th), 3.0 + 3.0 * np.cos(th)])
        loop = np.vstack([xy, arc1[1:-1], top, arc2[1:-1]])
        seg = np.hypot(*np.diff(np.vstack([loop, loop[:1]]), axis=0).T)
        path = rl_mod.RaceLine(xy=loop, v=np.full(len(loop), 3.5), kappa=rl_mod.curvature(loop, True),
                               length=float(seg.sum()))
        s_cum = np.concatenate([[0.0], np.cumsum(seg[:-1])])
        i = 300                                            # 直線の中ほど
        cand = ot.Cand(float(s_cum[i]), 0.35, 0.0, 0.0, 0.35, 0.5, 3.0, 2.0)   # もう 0.35m 横に出て並んでいる
        plan = ot.build(path, i, cand, s_cum, None)
        p = {**self.p, "v_max": 3.5}
        base = self.pl._lock_capped(path, p, None)
        got = self.pl._avoid_timed(plan, p, i)
        self.assertGreater(float(got.v[i]), float(base.v[i]) - 0.05)
        # 閉じた経路のまま付けると、1m 後ろの段の速度から加速して車の位置で大きく下回る（直す前の形の確かめ）
        old = self.pl._lock_capped(plan.path, p, None)
        self.assertLess(float(old.v[i]), float(base.v[i]) - 0.5)

    def test_open_path_is_untouched_when_avoidance_is_off(self):
        handled, st = self._respond(_straight(0, 0), self.hit, 1.3, speed=1.5, obstacle_avoid=0)
        self.assertFalse(handled)
        self.assertEqual(st.target_speed, 1.5)

    def test_join_back_works_on_an_open_path(self):
        """★ 開いた経路（停止経路）へも、今の位置と向きから合流する一時経路を引く。停止経路へ乗り換えた周期に
        横へ 25cm 離れていても、その線を直に追って曲がりの途中で壁へ向かわない。最寄り点は手掛かりの周りから探す。"""
        path = _straight(0, 0, v=1.5)
        self.pl.slam.set_pose(3.0, 0.25, 0.0)
        self.pl._hint = 30
        self.assertTrue(self.pl._join_back(path, self.p))
        self.assertIsNotNone(self.pl._avoid_path)
        self.assertFalse(self.pl._avoid_path.closed)
        w = self.pl._avoid.window
        # 始点で車の位置に一致し、窓の終わりで経路に戻る
        self.assertAlmostEqual(float(self.pl._avoid_path.xy[w[0], 1]), 0.25, delta=0.03)
        self.assertAlmostEqual(float(self.pl._avoid_path.xy[w[-1], 1]), 0.0, delta=0.01)
        self.assertLess(abs(int(w[0]) - 30), 3)

    def test_stuck_on_an_open_path_detours(self):
        """★ 開いた経路（停止経路）でも進めなければ Hybrid A* で経路の先へ抜ける。試し切ったら数え続け、
        `slam2d_route._approach_stop` が止める・駐車に移る（以前は迂回せず、遠くの駐車が失敗して止まったままだった）。"""
        for _ in range(60):
            handled, _ = self._respond(_straight(0, 0), None, np.inf, speed=0.0, armed=True,
                                       obstacle_avoid=1)
            if handled:
                break
        self.assertEqual(self.pl.phase, "DETOUR")
        self.assertEqual(self.pl._detour_tries, 1)
        self.pl.phase = "EXPLORE"
        self.pl._detour_tries = 2                        # 試し切った
        for _ in range(30):
            handled, _ = self._respond(_straight(0, 0), None, np.inf, speed=0.0, armed=True,
                                       obstacle_avoid=1)
            self.assertFalse(handled)
        self.assertGreater(self.pl._stuck_t, self.p["stuck_s"])
        self.assertEqual(self.pl.phase, "EXPLORE")

    def test_standing_still_before_arm_is_not_stuck(self):
        """★ engage 済みで ARM 前の静止を「進めない」と数えない（数えると ARM 前に DETOUR）。"""
        for _ in range(40):
            handled, _ = self._respond(self.closed, None, np.inf, speed=0.0, armed=False,
                                       obstacle_avoid=1)
        self.assertFalse(handled)
        self.assertEqual(self.pl._stuck_t, 0.0)
        self.assertEqual(self.pl._detour_tries, 0)

    def test_standing_still_while_armed_is_stuck(self):
        handled = False
        for _ in range(40):
            if handled:
                break
            handled, st = self._respond(self.closed, None, np.inf, speed=0.0, armed=True,
                                        obstacle_avoid=1)
        self.assertTrue(handled)
        self.assertEqual(self.pl.phase, "DETOUR")
        # numpy のスカラを `AutoState` へ流さない（バスのエンコーダが落ちた実績がある）
        tgt = self.pl._detour._target_in_park
        self.assertTrue(all(type(v) is float for v in tgt), tgt)

    def test_stuck_while_catch_up_command_is_tiny(self):
        """★ 壁に当たって止まると追い付きの指令は 0.05m/s に張り付く。計画速度が高ければスタックとみなす
        （2026-11-06 `surge_20261106_123306` で 19 秒抜けなかった）。"""
        handled = False
        for _ in range(40):
            if handled:
                break
            handled, st = self._respond(self.closed, None, np.inf, speed=0.0, armed=True,
                                        target=0.05, obstacle_avoid=1)
        self.assertTrue(handled)
        self.assertEqual(self.pl.phase, "DETOUR")

    def test_commanded_stop_is_not_stuck(self):
        """止める指令（目標 0）での静止はスタックでない（計画速度が高くても）。"""
        for _ in range(40):
            handled, _ = self._respond(self.closed, None, np.inf, speed=0.0, armed=True,
                                       target=0.0, obstacle_avoid=1)
        self.assertFalse(handled)
        self.assertEqual(self.pl._stuck_t, 0.0)

    def test_stuck_is_escaped_even_when_avoidance_is_off(self):
        """★ 壁に当たって進めないときは「避ける」が 0 でも Hybrid A* で抜ける（以前は壁を押し続けた）。"""
        handled = False
        for _ in range(40):
            if handled:
                break
            handled, st = self._respond(self.closed, None, np.inf, speed=0.0, armed=True,
                                        obstacle_avoid=0)
        self.assertTrue(handled)
        self.assertEqual(self.pl.phase, "DETOUR")


class TestUnknownCells(unittest.TestCase):
    """未知セル（壁の切れ目の先）の扱い。道幅のレイと車体の検査は未知を通れる所として扱うが、
    道路グラフは壁として扱う。線は変えずに `RaceLine.unknown_short` で知らせる
    （実機の地図で揃えると最大15cm動く場合があったので、揃えていない）。"""

    @classmethod
    def setUpClass(cls):
        from raspi.core.vehicle import Vehicle
        cls.veh = Vehicle.load()
        t = oval()
        _rect(t, 2.5, 0.5, 5.0, 0.55, 0)         # 外壁の切れ目（先は未知）
        cls.gapped = t
        cls.whole = oval()
        th = np.linspace(0, 2 * np.pi, 200, endpoint=False)
        cls.mid = np.column_stack([3.5 + 2.5 * np.cos(th), 2.5 + 1.5 * np.sin(th)])

    @staticmethod
    def _grid(t):
        return occgrid_from_trinary(t, resolution=RES, origin=(0.0, 0.0), seq=0)

    def _line(self, grid):
        from raspi.nav import centerline as cl_mod
        cl = cl_mod.build(grid, self.mid, step=0.1, max_width=3.0)
        return rl_mod.optimize(grid, cl, half_width=HALF_WIDTH, margin=0.05, lam=0.1, passes=2,
                               v_max=2.0, v_min=0.3, a_lat=2.5, a_accel=1.2, a_brake=1.8,
                               footprint=self.veh.footprint)

    def test_raycast_passes_through_a_gap_only_when_unknown_is_free(self):
        from raspi.nav.grid import UnknownWallGrid
        g = self._grid(self.gapped)
        down = np.array([-math.pi / 2])
        self.assertGreater(float(g.raycast(3.5, 1.0, down, 3.0)[0]), 0.9)    # 外まで抜ける
        self.assertAlmostEqual(float(UnknownWallGrid(g).raycast(3.5, 1.0, down, 3.0)[0]),
                               0.4625, delta=0.03)                           # 空きの縁で止まる

    def test_small_unknown_holes_in_free_space_stay_free(self):
        from raspi.nav.grid import unknown_wall_mask
        t = self.whole.copy()
        _rect(t, 3.0, 1.0, 3.05, 1.05, 0)        # 空きの真ん中の 2×2 セルの死角
        g = self._grid(t)
        m = unknown_wall_mask(g)
        self.assertFalse(bool(m[int(1.0 / RES):int(1.05 / RES), int(3.0 / RES):int(3.05 / RES)].any()))
        self.assertTrue(bool(m[0, 0]))           # 地図の外側の未知は壁

    def test_line_near_a_gap_is_flagged_but_not_moved(self):
        from raspi.nav.grid import UnknownWallGrid
        g = self._grid(self.gapped)
        plain = self._line(g)
        self.assertFalse(plain.short)
        self.assertTrue(plain.unknown_short)     # 未知を壁とみなすと余裕が足りない
        # 壁を揃えた格子で引くと、同じ設定でも切れ目から離れ、警告は出ない
        wrapped = self._line(UnknownWallGrid(g))
        self.assertFalse(wrapped.short)
        self.assertFalse(wrapped.unknown_short)
        self.assertGreater(float(wrapped.xy[:, 1].min()), float(plain.xy[:, 1].min()) + 0.05)

    def test_closed_course_has_no_unknown_warning(self):
        line = self._line(self._grid(self.whole))
        self.assertFalse(line.short)
        self.assertFalse(line.unknown_short)

    def test_route_line_carries_the_warning_through_the_corridor(self):
        t = self.gapped
        g = build_graph(t, resolution=RES, origin=(0.0, 0.0), keep=KEEP)
        r = plan_loop(g, [Waypoint(2.0, 1.0, 0.0)])
        kw = dict(half_width=HALF_WIDTH, margin=0.05, lam=0.1, passes=2, v_max=2.0, v_min=0.3,
                  a_lat=2.5, a_accel=1.2, a_brake=1.8, footprint=self.veh.footprint)
        line, _ = build_raceline(self._grid(t), g, r, **kw)
        self.assertFalse(line.short)
        self.assertTrue(line.unknown_short)
        from raspi.auto import slam2d_route as srt
        out = srt._BuildOut(graph=g)
        srt._put(out, "k", line, None, r, self.veh)
        self.assertIn("未知", out.warnings.get("k", ""))


if __name__ == "__main__":
    unittest.main()


class TestReleaseStopDecel(unittest.TestCase):
    """走行中に解除されたとき、経路に沿って止める減速度（`planning_node._begin_release` が聞く）。"""

    def test_only_while_racing_on_a_path(self):
        from raspi.auto.slam2d_raceline import RACE, RELEASE_DECEL_USE, Slam2dRaceLine, limits
        pl = Slam2dRaceLine()
        try:
            p = {s.key: s.default for s in pl.params}
            self.assertIsNone(pl.release_stop_decel(p))           # 地図作成中・経路なし
            th = np.linspace(0, 2 * np.pi, 100, endpoint=False)
            pl.path = rl_mod.RaceLine(xy=3.0 * np.column_stack([np.cos(th), np.sin(th)]), v=np.full(100, 2.0),
                                      kappa=np.full(100, 1 / 3), length=2 * np.pi * 3.0)
            pl.phase = RACE
            self.assertAlmostEqual(pl.release_stop_decel(p), RELEASE_DECEL_USE * limits(p, pl.vehicle).a_brake)
            # 学習しないときの減速の上限を手で下げれば、止める減速度も下がる
            self.assertAlmostEqual(pl.release_stop_decel({**p, "brake_max": 2.0}), RELEASE_DECEL_USE * 2.0)
        finally:
            pl.close()
