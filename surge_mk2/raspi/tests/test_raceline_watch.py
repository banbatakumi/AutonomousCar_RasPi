"""`raspi/auto/raceline_watch.py` の `PoseWatch.search` の乗り換えの判定（全域の照合は差し替える）。"""

from __future__ import annotations

import math
import unittest
from types import SimpleNamespace

from raspi.auto.raceline_watch import PoseWatch


def cand(x: float, y: float, yaw: float, score: float):
    return SimpleNamespace(x=x, y=y, yaw=yaw, score=score)


class _Job:
    def __init__(self, cands) -> None:
        self._cands = cands

    def step(self) -> bool:
        return True

    def result(self):
        return list(self._cands)


class _Matcher:
    """全域の照合の代わり。今の姿勢の得点は `cur`、候補は `cands`。"""

    def __init__(self, cur: float, cands) -> None:
        self.cur = cur
        self.cands = cands

    def score_at(self, pts, pose) -> float:
        return self.cur

    def begin(self, pts, k, **kw):
        return _Job(self.cands)


def run_search(cur: float, cands, *, pose=(2.45, 0.05, -2.1), kidnap: bool = False):
    """疑わしい状態（外した点が多い）で照合を始め、次の周期の結果を返す。"""
    w = PoseWatch()
    w.kidnap_suspect = kidnap
    slam = SimpleNamespace(filter_doubt=False, dropped_ratio=0.55, pose=pose,
                           deskew_scan=lambda scan: "pts")
    u = SimpleNamespace(lost=False, score=0.85)
    m = _Matcher(cur, cands)
    assert w.search(slam, None, u, 0.35, 0.1, lambda: m, 12, 0.35) is None   # 照合を始めた周期
    return w, w.search(slam, None, u, 0.35, 0.1, lambda: m, 12, 0.35)


class TestPoseWatchSearch(unittest.TestCase):
    def test_near_fix_is_not_blocked_by_a_far_twin_corridor(self):
        """★ 通路の向きに 0.4m ずれた。全域の最良は近くの正しい姿勢、2.8m 隣に同じ形の通路（実機 070102 の 69.5s の値）。
        以前は隣の通路を「曖昧」として毎回捨て、25 秒直らなかった。"""
        best = cand(4.93, 0.68, 0.61, 0.923)
        twin = cand(4.88, 3.48, 0.61, 0.856)
        w, found = run_search(0.49, [best, twin], pose=(4.52, 0.69, 0.60))
        self.assertIsNotNone(found)
        self.assertIs(found[0], best)
        self.assertTrue(w.is_local(best))

    def test_after_lifting_a_far_twin_still_counts_as_ambiguous(self):
        """持ち上げて置き直された疑いがあるなら、今の姿勢は当てにならない。遠い同じ形の候補と競えば乗り換えない。"""
        best = cand(4.93, 0.68, 0.61, 0.923)
        twin = cand(4.88, 3.48, 0.61, 0.856)
        _, found = run_search(0.49, [best, twin], pose=(4.52, 0.69, 0.60), kidnap=True)
        self.assertIsNone(found)

    def test_near_twin_still_counts_as_ambiguous(self):
        """最良より今の姿勢に近い別の候補（最良から 1m 超）と競っているなら、近くの直しでも乗り換えない。"""
        best = cand(5.12, 0.68, 0.61, 0.923)
        other = cand(4.07, 0.70, 0.61, 0.85)
        _, found = run_search(0.49, [best, other], pose=(4.52, 0.69, 0.60))
        self.assertIsNone(found)

    def test_a_farther_and_lower_rival_does_not_block(self):
        """★ 最良より今の姿勢から遠く、得点も低い候補（1.4m 隣の平行な通路）は比べない（シム real_20261211）。"""
        best = cand(0.55, 3.12, 0.0, 0.98)
        rival = cand(0.95, 4.52, 0.0, 0.85)
        _, found = run_search(0.81, [best, rival], pose=(1.00, 3.13, 0.0))
        self.assertIsNotNone(found)

    def test_a_yaw_jump_is_not_a_near_rival(self):
        """同じ場所で向きだけ大きく違う候補は、ジャイロで追う向きが跳ばない限り起こりえないので比べない。"""
        best = cand(4.93, 0.68, 0.61, 0.923)
        turned = cand(4.60, 0.70, 0.61 + math.radians(90), 0.85)
        _, found = run_search(0.49, [best, turned], pose=(4.52, 0.69, 0.60))
        self.assertIsNotNone(found)

    def test_small_offset_is_fixed_when_the_score_says_so(self):
        """★ 最良が 0.3m 以内でも、今の姿勢の得点がはっきり低ければ直す（以前は 0.3m 以内を「合っている」とした。
        追跡は 0.12m より壁の手前の点を外すので、0.25m のずれは自分では戻らない）。"""
        best = cand(4.77, 0.69, 0.60, 0.92)
        _, found = run_search(0.55, [best], pose=(4.52, 0.69, 0.60))
        self.assertIsNotNone(found)

    def test_near_fix_uses_a_looser_prescreen_than_a_far_one(self):
        """★ 通路の向きのずれは平行な壁が合ったままなので、0.4m ずれても得点は最良の 0.75 倍程度（シム real_20261211）。
        近くの直しは仕上げて比べる段（`pick_locate`）へ回す。離れた所への乗り換えは今までどおり 0.75 倍未満だけ。"""
        near = cand(0.03, 0.70, 0.0, 0.98)
        _, found = run_search(0.74, [near], pose=(-0.39, 0.71, 0.0))
        self.assertIsNotNone(found)
        far = cand(3.0, 3.0, 0.0, 0.98)
        _, found = run_search(0.74, [far], pose=(-0.39, 0.71, 0.0))
        self.assertIsNone(found)

    def test_a_best_within_the_search_step_is_the_same_pose(self):
        """照合の刻み（4cm・1°）ほどしか離れていない最良へは乗り換えない（揺れで姿勢を動かさない）。"""
        same = cand(4.56, 0.69, 0.60, 0.98)
        _, found = run_search(0.70, [same], pose=(4.52, 0.69, 0.60))
        self.assertIsNone(found)

    def test_a_stopped_car_is_searched_without_waiting_for_the_period(self):
        """止まっている車は、外した点が少なく一致度が高くても 5 秒を待たずに照合を始める。"""
        w = PoseWatch()
        slam = SimpleNamespace(filter_doubt=False, dropped_ratio=0.05, pose=(0.0, 0.0, 0.0),
                               deskew_scan=lambda scan: "pts")
        u = SimpleNamespace(lost=False, score=0.99)
        m = _Matcher(0.98, [])
        w.search(slam, None, u, 0.35, 0.1, lambda: m, 12, 0.35)
        self.assertIsNone(w.job)
        w.search(slam, None, u, 0.35, 0.1, lambda: m, 12, 0.35, still=True)
        self.assertIsNotNone(w.job)

    def test_correct_pose_is_kept(self):
        """今の姿勢の得点が最良に近ければ（正しい姿勢）乗り換えない。"""
        best = cand(4.54, 0.69, 0.60, 0.92)
        _, found = run_search(0.90, [best], pose=(4.52, 0.69, 0.60))
        self.assertIsNone(found)

    def test_far_relocation_still_needs_a_unique_best(self):
        """離れた所への乗り換え（置き直し）は今までどおり、2 位と競っていれば乗り換えない。"""
        best = cand(0.0, 3.0, 0.0, 0.90)
        second = cand(0.0, 6.0, 0.0, 0.85)
        _, found = run_search(0.40, [best, second], pose=(4.5, 0.7, 0.6))
        self.assertIsNone(found)
        w, found = run_search(0.40, [best], pose=(4.5, 0.7, 0.6))
        self.assertIsNotNone(found)
        self.assertFalse(w.is_local(best))


if __name__ == "__main__":
    unittest.main()
