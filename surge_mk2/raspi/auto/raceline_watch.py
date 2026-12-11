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
#: 別の候補として数えるのは、いちばん良い候補から 1.0m か 60° 以上離れたもの（同じ姿勢の近傍の候補を除く）
_WD_OTHER_M = 1.0
_WD_OTHER_RAD = math.radians(60.0)
#: いちばん良い候補が今の姿勢からこの範囲なら「近くの直し」。追跡は連続に動くので、持ち上げの疑いが無い限り
#: 今の姿勢から遠い候補（この範囲の外）は曖昧さの比べ相手に入れない（`search`）。向きはジャイロで跳ばないので狭く、
#: 位置は当たり・滑りでずれるので広い（実機 070102 の流し直しで 1.05m、シムの走行中の移動 0.8m・20° で 0.9〜1.2m）
_WD_LOCAL_M = 1.5
_WD_LOCAL_RAD = math.radians(30.0)
#: 近くの直しの粗い選別: 今の姿勢の得点が最良のこの割合未満なら仕上げて比べる（決めるのは持ち主の `pick_locate`）。
#: 通路の向きのずれは平行な壁の点が合ったままなので、0.4m ずれても得点は最良の 0.75〜0.8 倍までしか落ちない
#: （シム real_20261211）。正しい姿勢の追跡では 0.97 倍以上
_WD_SWITCH_RATIO_LOCAL = 0.9
#: これより近い最良は今の姿勢と同じとみなす（照合の刻み 4cm・1° の揺れで乗り換えない）
_WD_SAME_M = 0.10
_WD_SAME_RAD = math.radians(3.0)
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
               n_cands: int, floor_min: float, *, still: bool = False):
        """全域の照合を進め、今の姿勢よりはっきり良い別の姿勢が出たら `(最良の候補, 今の姿勢の得点)` を返す（無ければ `None`）。

        疑わしいとき（外した点が多い・一致度が低い・見失い）と `_WD_PERIOD_S` ごとに、点群 1 つを `_WD_CHUNKS`
        周期に分けて全域で探し、その点群の時刻の姿勢（`pose0`）と比べる。

        :param slam: 自己位置（`Slam2dNav`）
        :param u: この周期の追跡の結果（`lost`・`score`）
        :param min_score: 一致度の合格線（`min_score` の設定）
        :param matcher: 今の地図の分枝限定法の前処理を返す関数（照合を始めるときだけ呼ぶ）
        :param n_cands: 全域の照合で残す候補の数・`floor_min`: 候補の得点の下限（LOCATE と同じ値）
        :param still: 車が止まっている（疑わしいとみなして続けて探す）
        """
        self.since += dt
        job = self.job
        if job is None:
            # ★ 走行中（RACE・DETOUR）に止まっているのは当たった・塞がれたとき。ずれやすく、計画の計算も軽いので続けて探す
            #   （シム real_20261211: 止めた車を通路の向きに 0.45m ずらすと外した点は 0.29 で、5 秒ごとの照合まで直らなかった）
            suspicious = (u.lost or u.score < min_score + 0.1 or slam.filter_doubt
                          or slam.dropped_ratio > _WD_DROPPED or still)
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
        if best.score < _WD_MIN_SCORE:
            return None
        # ★ 「今の姿勢で合っている」は距離ではなく得点で決める（`cur` が最良の `_WD_SWITCH_RATIO` 以上）。以前は最良が
        #   0.3m 以内なら直さなかったが、追跡は合わない点を「地図に無い物」として外す（`front_margin` 0.12m）ので、
        #   通路の向きに 0.2〜0.3m ずれると正しい壁の点が外れたまま戻らない
        local = not self.kidnap_suspect and not _apart(best, self.pose0, _WD_LOCAL_M, _WD_LOCAL_RAD)
        if local and not _apart(best, self.pose0, _WD_SAME_M, _WD_SAME_RAD):
            return None
        cur = self.matcher.score_at(self.pts, self.pose0)
        if cur >= (_WD_SWITCH_RATIO_LOCAL if local else _WD_SWITCH_RATIO) * best.score:
            return None
        others = [c for c in cands[1:] if _apart(c, best, _WD_OTHER_M, _WD_OTHER_RAD)]
        if local:
            # ★ 近くの直しなら、今の姿勢から遠い候補は比べない。2026-12-11 `surge_20261211_070102`: 衝突で通路の向きに
            #   0.4m ずれ、全域の照合は正しい姿勢（得点 0.92・今の姿勢 0.49）を出していたのに、2.8m 隣の同じ形の通路
            #   （0.86）を「曖昧」として毎回捨て、25 秒直らなかった。追跡は連続に動くので、持ち上げの疑いが無ければ
            #   遠い候補は起こりえない。曖昧さの比べは、今の姿勢の近くに並ぶ別の候補で、しかも最良と同じか近いものに限る
            #   （最良より遠く得点も低い候補は、追跡の連続性からも点群の合い方からも最良に劣る。シム real_20261211 で
            #   1.4m 隣の平行な通路（0.85）が 0.45m 先の正しい姿勢（0.98）を毎回止めていた）
            d_best = math.hypot(best.x - self.pose0[0], best.y - self.pose0[1])
            others = [c for c in others if not _apart(c, self.pose0, _WD_LOCAL_M, _WD_LOCAL_RAD)
                      and math.hypot(c.x - self.pose0[0], c.y - self.pose0[1]) <= d_best]
        if others and others[0].score >= _WD_UNIQUE_RATIO * best.score:
            return None
        return best, cur

    def is_local(self, best) -> bool:
        """`search` が返した候補が、照合した点群の時刻の姿勢から近くの直しか（持ち主が走行の状態を保つかに使う）。"""
        return not _apart(best, self.pose0, _WD_LOCAL_M, _WD_LOCAL_RAD)

    def scorer_for(self, grid) -> LocateScorer:
        """候補の採点器（地図の版が変わったら作り直す）。"""
        if self.scorer_seq != grid.seq:
            self.scorer, self.scorer_seq = LocateScorer(grid), grid.seq
        return self.scorer


def _apart(c, ref, dist_m: float, rad: float) -> bool:
    """候補 `c`（`.x`・`.y`・`.yaw`）が `ref`（同じ形か `(x, y, yaw)`）から `dist_m` か `rad` 以上離れているか。"""
    rx, ry, ryaw = (ref.x, ref.y, ref.yaw) if hasattr(ref, "yaw") else ref
    dyaw = math.atan2(math.sin(c.yaw - ryaw), math.cos(c.yaw - ryaw))
    return math.hypot(c.x - rx, c.y - ry) > dist_m or abs(dyaw) > rad
