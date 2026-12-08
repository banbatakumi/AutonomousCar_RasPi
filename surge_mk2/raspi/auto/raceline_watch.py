"""`Slam2dRaceLine` の走行中の自己位置の見張り（誤った姿勢への貼り付き・車を持ち上げて置き直された疑い）。

## なぜ分けたか

見張りの状態（全域の照合の計算・その点群と姿勢・候補の採点器・持ち上げの疑い）は、以前は `Slam2dRaceLine` の
属性（`_wd_*`・`_kidnap_suspect`・`_tilt_n`）として平坦に並び、LOCATE の状態（`_crawl_left` など）と同じ部品に
混ざっていた（2026-12-08 のコードレビュー VC-1・VC-2）。ここでは見張りの状態と手順をこのクラスに閉じ込め、
持ち主は `self.watch.xxx` で明示的に触る。

## 持ち主との分担

- ここ: 何も見えない点群・車体の傾きの数え上げ（`blank`）・いつ全域を照合するかと、その粗い候補の選別（`search`）
- 持ち主: 候補を LOCATE と同じ尺度（`pick_locate`）で今の姿勢と比べ、乗り換えるなら姿勢を入れ直して `RACE` を
  始め直す（`_watch_pose`）。分枝限定法の前処理（`GlobalMatcher`）は LOCATE と共用なので持ち主が持つ

振る舞いは分ける前と同じ（`sim.bench` の trace がバイト一致することを確かめて分けた）。
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, Callable

import numpy as np

from slam2d.core.locscore import LocateScorer

if TYPE_CHECKING:
    from ..msgs.types import Scan, VehicleState

__all__ = ["PoseWatch"]

#: 疑わしくなくても全域の探索で照らし合わせる間隔 [s]
_WD_PERIOD_S = 5.0
#: 見張りの全域探索を何周期に分けるか（走行中は計画の時間に足されるので LOCATE より細かく。Pi で 1 塊 約 25ms）
_WD_CHUNKS = 12
#: 外した点（地図に無い物・壁の向こう）の割合がこれを超えたら疑わしい（誤った姿勢に貼り付くと増える）
_WD_DROPPED = 0.35
#: 全域の最良に乗り換える条件: 今の姿勢の得点が最良のこの割合未満・最良の得点がこれ以上・2 位（別の場所）が
#: 最良のこの割合未満（曖昧なら乗り換えない）
_WD_SWITCH_RATIO = 0.75
_WD_MIN_SCORE = 0.6
_WD_UNIQUE_RATIO = 0.85
#: 全域の照合のいちばん良い候補が今の姿勢から 0.3m・10° 以内なら「今の姿勢で合っている」（直さない）。
#: 別の候補として数えるのは、いちばん良い候補から 1.0m か 60° 以上離れたもの（同じ姿勢の近傍の候補を除く）
_WD_SAME_M = 0.3
_WD_SAME_RAD = math.radians(10.0)
_WD_OTHER_M = 1.0
_WD_OTHER_RAD = math.radians(60.0)
#: 有効な点がこれ未満の点群は「何も見えていない」（持ち上げられた・覆われた）。その後の見失いは推測航法で続けない
_BLANK_POINTS = 60
#: 車体の傾き（`pitch`・`roll`、重力で補正済み）がこれを超えて `_TILT_CYCLES` 周期続いたら、持ち上げられた疑い。
#: 坂道ショートカット（②）より大きく、でこぼこ道（⑦）の一瞬の傾きは拾わない
_TILT_RAD = math.radians(20.0)
_TILT_CYCLES = 3


class PoseWatch:
    """走行中の自己位置の見張りの状態。`reset()` で初めの状態に戻す。"""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        #: 連れ去り（持ち上げて置き直された）の疑い
        self.kidnap_suspect = False
        #: 車体の傾きが続いた周期数
        self.tilt_n = 0
        #: 全域の照合の計算（`globalmatch.MatchJob`）と、それを始めた前処理（`GlobalMatcher`）・前に始めてからの経過 [s]
        self.job = None
        self.matcher = None
        self.since = 0.0
        #: 照合した点群と、その時刻の姿勢 `(x, y, yaw)`
        self.pts = None
        self.pose0: tuple[float, float, float] = (0.0, 0.0, 0.0)
        #: 全域の照合の候補の採点器と、その地図の版（`scorer_for`）
        self.scorer: LocateScorer | None = None
        self.scorer_seq: int | None = None
        #: 全域の照合で姿勢を直した回数（テストが読む）と、その注記
        self.switches = 0
        self.note = ""

    def blank(self, scan: Scan, vs: VehicleState | None) -> None:
        """何も見えない点群（持ち上げた・覆った）を数える。見えたまま見失ったのと区別する（持ち主の `_localization_ok`）。"""
        n = int(np.count_nonzero(np.asarray(scan.dist, dtype=np.float64) > 0.0))
        if n < _BLANK_POINTS:
            self.kidnap_suspect = True
        # 実機で手に持つと、LiDAR は傾いて床や天井を拾うので空にはならない。車体の傾きで見る
        tilted = vs is not None and max(abs(vs.pitch), abs(vs.roll)) > _TILT_RAD
        self.tilt_n = self.tilt_n + 1 if tilted else 0
        if self.tilt_n >= _TILT_CYCLES:
            self.kidnap_suspect = True

    def search(self, slam, scan: Scan, u, min_score: float, dt: float, matcher: Callable[[], object],
               n_cands: int, floor_min: float):
        """全域の照合を進め、今の姿勢よりはっきり良い別の姿勢が出たら `(最良の候補, 今の姿勢の得点)` を返す（無ければ `None`）。

        疑わしいとき（外した点が多い・一致度が低い・見失い）と `_WD_PERIOD_S` ごとに、点群 1 つを `_WD_CHUNKS`
        周期に分けて全域で探し、その点群の時刻の姿勢（`pose0`）と比べる。

        :param slam: 自己位置（`Slam2dNav`）
        :param u: この周期の追跡の結果（`lost`・`score`）
        :param min_score: 一致度の合格線（`min_score` の設定）
        :param matcher: 今の地図の分枝限定法の前処理を返す関数（照合を始めるときだけ呼ぶ）
        :param n_cands: 全域の照合で残す候補の数・`floor_min`: 候補の得点の下限（LOCATE と同じ値）
        """
        self.since += dt
        job = self.job
        if job is None:
            suspicious = (u.lost or u.score < min_score + 0.1 or slam.filter_doubt
                          or slam.dropped_ratio > _WD_DROPPED)
            if not (suspicious or self.since >= _WD_PERIOD_S):
                return None
            m = matcher()
            pts = slam.deskew_scan(scan)
            self.pts, self.pose0 = pts, tuple(slam.pose)
            # 乗り換えるのは今の姿勢より得点が高い候補だけなので、今の姿勢の得点を下限にする（枝刈りが早く効く）
            floor = max(floor_min, m.score_at(pts, self.pose0))
            self.job = m.begin(pts, n_cands, chunks=_WD_CHUNKS, min_score=floor)
            self.matcher = m
            self.since = 0.0
            return None
        if not job.step():
            return None
        self.job = None
        cands = job.result()
        if not cands:
            return None
        best = cands[0]
        x0, y0, yaw0 = self.pose0
        near = (math.hypot(best.x - x0, best.y - y0) <= _WD_SAME_M
                and abs(math.atan2(math.sin(best.yaw - yaw0), math.cos(best.yaw - yaw0))) <= _WD_SAME_RAD)
        if near or best.score < _WD_MIN_SCORE:
            return None
        cur = self.matcher.score_at(self.pts, self.pose0)
        others = [c for c in cands[1:] if math.hypot(c.x - best.x, c.y - best.y) > _WD_OTHER_M
                  or abs(math.atan2(math.sin(c.yaw - best.yaw), math.cos(c.yaw - best.yaw))) > _WD_OTHER_RAD]
        if cur >= _WD_SWITCH_RATIO * best.score or (others and others[0].score >= _WD_UNIQUE_RATIO * best.score):
            return None
        return best, cur

    def scorer_for(self, grid) -> LocateScorer:
        """候補の採点器（地図の版が変わったら作り直す）。"""
        if self.scorer_seq != grid.seq:
            self.scorer, self.scorer_seq = LocateScorer(grid), grid.seq
        return self.scorer
