"""`Slam2dRaceLine` の障害物の検出（地図に無い物を点群から見つけ、2 周期続いた物を確かな障害物にする）。

## なぜ分けたか

検出の状態（障害物の候補にしてよいセルの印・壁からの距離場・速度の追跡・前の周期の検出）は、以前は
`Slam2dRaceLine` の属性（`_obs_*`・`_vel_tracker`・`_prev_obs`・`_obs`）として平坦に並んでいた
（2026-12-08 のコードレビュー VC-1・VC-2）。ここでは検出の状態と手順をこのクラスに閉じ込め、持ち主は
`self.obstacles.obs`（確かな障害物）を読む。

## 持ち主との分担

- ここ: 印・距離場の作り直し・検出・速度の追跡・2 周期の確認・すぐ近くの物の先取り
- 持ち主: 点群の脱スキューと車体の外形の除外（車の諸元を持つ）・「すぐ近く」の距離（今の速度と減速の上限から）・
  障害物で止まる・避ける・抜ける判断（塞がれている時間・スタック・制動の保持は持ち主の `ObstacleState`）

振る舞いは分ける前と同じ（`sim.bench` の trace がバイト一致することを確かめて分けた）。
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, Callable

import numpy as np

from ..nav import obstacles as obs_mod

if TYPE_CHECKING:
    from ..nav.grid import OccGrid

__all__ = ["ObstacleTracker", "OBS_PAD_MIN"]

#: 障害物検出で「壁の近くを無視する幅」を経路に合わせて詰めるときの下限 [m]（`pad_for`。
#: 実機の自己位置のずれは p95 2〜3cm・最大 7cm。壁の点が隣の空きセルへ落ちるぶんは残す）
OBS_PAD_MIN = 0.15


class ObstacleTracker:
    """点群から障害物を検出し、確かな物（`obs`）を持つ。`reset()` で初めの状態に戻す。"""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        #: 障害物の候補にしてよいセル（`obs_mod.free_mask`）・その近くの帯・壁からの距離場と、それを作った (地図の版, 幅)
        self.free: np.ndarray | None = None
        self.near: np.ndarray | None = None
        self.wdist: np.ndarray | None = None
        self.free_key: tuple | None = None
        #: 実際に使っている無視幅（`pad_for`）と、それを決めた経路
        self.pad = 0.0
        self.pad_ref: np.ndarray | None = None
        #: 障害物の速度を出す（動く物の予測に使う）と、その時計 [s]
        self.vel_tracker = obs_mod.VelocityTracker()
        self.t = 0.0
        #: 前の周期の検出（確認前）と、2 周期続いた・すぐ近くの確かな障害物
        self.prev: list[obs_mod.Obstacle] = []
        self.obs: list[obs_mod.Obstacle] = []

    @staticmethod
    def pad_for(grid: OccGrid, path_xy: np.ndarray | None, p: dict[str, float]) -> float:
        """実際に使う「壁の近くを無視する幅」[m]: 設定 `obstacle_pad` を、経路が壁にいちばん寄る所の
        壁までの距離まで詰めたもの（`OBS_PAD_MIN` より下へは詰めない）。

        ★ ラインは頂点で壁から「車体半幅＋`line_margin`」（0.08 なら 17cm）を通る。無視する幅が
        それより大きいと、**経路の真上に置かれた物**の点がすべて無視する帯に落ち、足元の帯へ入る
        まで見つからない。実機（`obstacle_pad` 0.25・経路から壁まで 最小 15cm）で、
        壁から 19cm に立った人の脚が 1.7m 手前から毎周 4〜9 点写っていたのに候補にならず、
        2.3m/s のまま 0.4m 手前まで来た。同じ記録を通し直すと、0.15 なら 1.8m 手前で見つかる
        （障害物の無い 654 周期の誤検出は 0 のまま）。
        """
        pad = float(p["obstacle_pad"])
        if path_xy is None or pad <= OBS_PAD_MIN:
            return pad
        g = grid
        col, row = g.to_cell(path_xy[:, 0], path_xy[:, 1])
        ok = g.inside(col, row)
        if not ok.any():
            return pad
        dist = obs_mod.wall_distance(g)
        return min(pad, max(OBS_PAD_MIN, float(dist[row[ok], col[ok]].min())))

    def refresh(self, grid: OccGrid, path_xy: np.ndarray | None, p: dict[str, float]) -> None:
        """地図の版・無視幅の設定・経路が変わっていたら、候補にしてよいセルの印と距離場を作り直す。

        凍結地図では変わらない。毎周期作ると格子全体の膨張で数msかかる。
        """
        key = (grid.seq, p["obstacle_pad"])
        if key != self.free_key or path_xy is not self.pad_ref:
            self.pad = pad = self.pad_for(grid, path_xy, p)
            self.free = obs_mod.free_mask(grid, pad)
            self.near = obs_mod.free_mask(grid, obs_mod.near_pad(pad))
            self.wdist = obs_mod.wall_distance(grid)
            self.free_key, self.pad_ref = key, path_xy

    def detect(self, grid: OccGrid, pts, pose, behind: Callable, dt: float, near_m: float | None) -> None:
        """点群 `pts`（脱スキュー・車体の除外済み）から検出し、確かな障害物 `obs` を更新する（先に `refresh`）。

        :param pose: 点群の時刻の姿勢（`slam.pose`）
        :param behind: 壁の向こうの点か（`slam.behind_wall`）
        :param near_m: すぐ近くとみなす距離 [m]。`None` = 先取りしない（止まる・避けるの両方が切ってある）
        """
        now = obs_mod.detect(grid, pts, pose,
                             wall_pad=self.pad, free=self.free, near=self.near, wall_dist=self.wdist,
                             behind=behind)
        self.t += dt
        # 確かな物を 1 周期見落としたら、追跡が予測の位置で埋める（`obstacles._COAST_S`。LD06 の継ぎ目を方位が越えた周）
        now = self.vel_tracker.update(self.t, now)
        self.obs = obs_mod.confirm(now, self.prev)
        # ★ すぐ近く（今の速度で止まれる距離＋0.6m 以内）に出た物は、2周期目を待たずに扱う。
        #   見通しの悪いコーナーの先の障害物は、見えた時点でもう 1m も無い。確認を待つ 0.1s の間に
        #   1.8m/s で 18cm 進み、止まり切れずに当たった（sim.bench の toyota）。
        #   近い物は点が多く（`min_points` は距離によらない）、単発のノイズで出ることは少ない
        if near_m is not None:
            px, py = pose.x, pose.y
            for o in now:
                if (math.hypot(o.x - px, o.y - py) - o.r <= near_m
                        and not any(o is c for c in self.obs)):
                    self.obs.append(o)
        self.prev = now
