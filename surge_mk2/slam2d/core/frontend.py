"""1周ぶんの処理 — 脱スキュー → 推測航法の予測 → 距離場への位置合わせ → 地図更新。

**ループ閉じはここに無い。** キーフレーム列（`keyframes`）を外部に公開し、
ループ検出・ポーズグラフ最適化は`backend/`・`pipeline.SlamSystem`に任せる。
最適化の結果は`apply_correction()`で受け取り、地図と局所地図を作り直す。

## 2つの動作モード

| | 地図作成中（`grid.frozen == False`） | 凍結地図での走行（`True`） |
|---|---|---|
| 合わせる相手 | **直近のキーフレームの点群**（`core/localmap.py`） | 凍結した地図全体の距離場 |
| 地図の更新 | キーフレームごとに`grid`へ焼く | しない |
| ドリフト | ゆっくり溜まる（ループ閉じで直す） | 地図に対して溜まらない |

地図作成中に全体の地図へ合わせない理由は`core/localmap.py`のdocstring参照
（周回して戻ったとき古い壁と新しい壁が混ざる・走り出した直後は壁が立たない）。

## 位置合わせ（`core/register.py`）

推測航法の予測を事前分布にした Gauss-Newton。観測できる方向は点群が決め、
観測できない方向（通路の進行方向）は推測航法が残る。相関探索＋情報フィルタの
ブレンドでは推測航法の誤差をほとんど正せない（`sim/slam_bench.py`: 車速の倍率誤差2%だけで
ATE が6cm、MPU6050相当の誤差で複雑コースは見失ったまま戻らない）。

## 見失いの扱い

- 位置合わせの**当たり率**（照合できた点のうち壁から5cm以内の割合）が
  `min_inlier`を切るか、照合できた点が`min_used`未満なら、その周期は
  「合っていない」とみなして推測航法の予測を採る（地図は焼かない）
- `reloc_after`周期続いたら、予測の周りを総当たり（`core/register.search`）で
  探し直す
- 地図作成中に`restart_after`周期続いたら、**局所地図を今の点群から作り直す**
  （ずれを受け入れて走り続ける。「見失い中は地図を更新しない」方式だと
  一度見失うと永久に戻れない）。途切れた区間のキーフレーム間の
  拘束は推測航法だけの弱い重みになり、ループ閉じで直る余地が残る

## 姿勢の基準時刻は「点群の時刻」であって「今」ではない

`update()`が呼ばれる時刻は、点群の最後の点が測られた時刻より遅れる。姿勢は
常に`ScanPoints.t_ref_ns`時点のものとして持ち、推測航法を進める区間も
前回の`t_ref`から今回の`t_ref`までにする（呼び出し側から渡される`dt`は、
点群の時刻が取れないときの予備でしかない）。**最初の周は予測しない**
（原点＝最初の点群の時刻の姿勢）。
"""

from __future__ import annotations

import bisect
import math
from dataclasses import dataclass, field
from typing import NamedTuple

import numpy as np

from .deskew import TwistBuffer, deskew, deskew_traj, truncate
from .surfmap import SurfaceMap
from .grid import OccGrid, dilate
from .localmap import LocalMap, LocalMapConfig
from .motion import MotionModel
from .register import ANCHOR_INFO, RegisterConfig, RegisterResult, register, search
from .types import (Cov3, Pose2D, RawScan, ScanPoints, Twist2D, between, compose,
                    integrate_twist, wrap_angle)

__all__ = ["FrontendConfig", "FrontendUpdate", "Frontend", "Keyframe", "rotate_info",
           "inflate_info"]

NS = 1_000_000_000
#: twist のサンプルの時刻がこれ以上戻ったら、時刻の系が変わったとみて履歴を捨てる（`Frontend.add_twist`）。
#: 届く順の入れ替わり（数十 ms）では捨てない
_TIME_RESET_NS = NS
#: 壁の向こうの判定で、LiDAR からこれより近い壁は無いものとして撃つ [m]（車体の上）
_BEHIND_START = 0.2
#: 壁の向こうの判定で、レイを距離の順に何束に分けて撃つか（`_not_behind_wall`）
_BEHIND_BUCKETS = 4


@dataclass(frozen=True, slots=True)
class FrontendConfig:
    register: RegisterConfig = RegisterConfig()
    local_map: LocalMapConfig = LocalMapConfig()
    mount_x: float = 0.0
    mount_y: float = 0.0
    max_range: float = 12.0
    #: 位置合わせに使う点の距離の上限[m]
    match_range: float = 8.0
    #: 地図に焼く点の距離の上限[m]。遠い点は測距誤差が大きく、壁が太る
    map_range: float = 3.0
    #: 前回のキーフレームからこれだけ動いたら新しいキーフレームにする
    kf_dist: float = 0.10
    kf_yaw: float = math.radians(5.0)
    #: 「合っている」の判定。当たり率だけでなく**残差の大きさ**も見る——
    #: 当たり率が半分くらいでも残差が大きいまま採用すると、誤った姿勢に
    #: 貼り付いたまま「合っている」と言い続ける（実測: course3 のヘアピンで
    #: 当たり率0.5・残差15cmのまま推定がその場に固定され、5m以上ずれた）。
    #:
    #: ★ 残差の判定は**絶対値ではなく、直近の残差に対する比**が主。地図が
    #: 歪んでいる・測距ノイズが大きい環境では「正常でも残差が大きい」のが
    #: 普通で、絶対値で切ると延々と見失い扱いになって推測航法だけで走ることに
    #: なる（実測: harsh 条件で絶対8cmの閾値を入れたら見失いが2.9%→87%に増え、
    #: 自己位置の誤差が5m→11mへ悪化した）
    min_used: int = 30
    min_inlier: float = 0.4
    max_rms: float = 0.15
    #: 直近の残差（移動平均）の何倍までを「合っている」とみなすか
    rms_factor: float = 3.0
    #: 残差の移動平均の追従の速さ（1周期あたり）
    rms_alpha: float = 0.05
    #: 見失いからの復帰
    reloc_after: int = 2
    reloc_trans: float = 0.4
    reloc_rot: float = math.radians(15.0)
    reloc_trans_step: float = 0.04
    reloc_rot_step: float = math.radians(1.5)
    #: 探し直しの結果を採る条件: 離れた候補の得点がこの割合未満であること
    reloc_ambiguity: float = 0.85
    #: 地図作成中にこれだけ続けて合わなければ局所地図を作り直す
    restart_after: int = 15
    #: 凍結地図で対応を付ける距離の上限[m]
    frozen_max_dist: float = 0.5
    #: 凍結地図で「壁の向こう」の点を位置合わせから外す余裕[m]。0で無効。
    #: 低い壁越し・壁の切れ目越しに別の部屋を見た点は、予測姿勢から地図の壁まで
    #: 撃ったレイの距離（期待距離）より**必ず遠い**。障害物は近くなるだけなので
    #: 巻き込まない。★ `associate()`は既知の壁から`frozen_max_dist`以内に落ちた
    #: 越境点を素通しする（壁に「よく合ってしまう」）ので、その前段で落とす
    behind_margin: float = 0.3
    #: 予測の向きのずれで正しい点を消さないよう、両隣にもレイを撃って最大を採る
    behind_spread: float = math.radians(1.5)
    #: 凍結地図で「地図に無い物」（置かれた障害物・人・他車）の点を位置合わせから外す、壁からの距離[m]。
    #: 0で無効。地図が**空きと確定した**セル（`known_free_mask`）のうち、壁からこれ以上離れた所に落ちた点を外す。
    #: ★ `associate()` は `frozen_max_dist`（0.5m）以内の壁へ対応を付けるので、壁の近くに置かれた物の点は
    #: 数十 cm の残差のまま位置合わせに入り、姿勢を通路の向きへ引っ張り、残差が `max_rms` を超えて見失いに
    #: なった（2026-11-06 `surge_20261106_024246`: 通路の障害物の横で当たり率 0.52〜0.76・残差 0.15〜0.19m で
    #: 4周期見失い → 推測航法）。点の測距の誤差（数 cm）と1周期の予測のずれより十分大きく、`max_rms` 以下に
    #: する（これより壁に近い物の点は残っても残差が `max_rms` を超えない）。未知のセル・まばらにしか見ていない
    #: 壁（ヒットが `min_hits` 未満）の上の点は空きと確定していないので外さない
    front_margin: float = 0.12
    #: 外れた割合（壁の向こう＋手前）がこれを超えたら、予測の方がずれている（壁の点まで外れた）のか、
    #: 本当に地図に無い物で大きく遮られた（他車に挟まれた・人が近くに来た）のかを確かめる: 外した残りと全点の
    #: 両方で合わせ、**全点のうち壁に乗る点が多い方**を採る（`update`）。★無条件に全点へ戻すと、
    #: 停車中に何かが近くに来て外れた点が 41% → 52% に増えた周期に、一致度が 1.00 → 0.65 → 0.23 と落ちて
    #: 見失う（`surge_20261108_023048`）。両側を他車に挟まれても届く割合
    behind_max_ratio: float = 0.5
    #: キーフレーム間の拘束に足す「モデル化していない誤差」（`inflate_info`）
    edge_sigma_xy: float = 0.02
    edge_sigma_yaw: float = math.radians(0.3)


def _wall_hits(smap: SurfaceMap, px: np.ndarray, py: np.ndarray, pose: Pose2D, inlier_dist: float) -> int:
    """車体座標の点 `(px, py)` を `pose` に置いたとき、壁から `inlier_dist` 以内に来る点の数。

    地図に無い物（他車・人）の点は壁に乗らないので、遮られていても正しい姿勢ほど多い（`slam2d/core/locscore.py` と同じ考え）。
    """
    if px.size == 0:
        return 0
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    a = smap.associate(pose.x + c * px - s * py, pose.y + s * px + c * py)
    return int((a.valid & (a.dist <= inlier_dist)).sum())


class FrontendUpdate(NamedTuple):
    pose: Pose2D
    score: float                           #: 位置合わせの当たり率 0〜1
    lost: bool                             #: 合っていない（予測を採った）
    matched: bool                          #: 位置合わせを試みたか（地図が空なら False）


class Keyframe(NamedTuple):
    pose: Pose2D
    #: 地図に焼く点（`map_range`で切り詰め済み、車体座標）
    points: ScanPoints
    #: 位置合わせ・ループ閉じに使う壁の点（`match_range`以内、車体座標）
    hx: np.ndarray
    hy: np.ndarray
    #: 直前のキーフレームとの相対姿勢の情報行列（**このキーフレームの向きの座標系**。g2o の `EdgeSE2` が誤差を読む向き）。
    #: 最初のキーフレームはゼロ行列
    info: Cov3
    #: 累積走行距離 [m]
    path: float
    stamp_ns: int


def rotate_info(info_world: Cov3, yaw: float) -> Cov3:
    """世界座標の情報行列を、向き`yaw`の座標系の情報行列へ直す。"""
    c, s = math.cos(yaw), math.sin(yaw)
    t = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return t.T @ info_world @ t


def inflate_info(info: Cov3, *, sigma_xy: float, sigma_yaw: float) -> Cov3:
    """情報行列に「モデル化していない誤差」を足して過信を落とす。

    点群の位置合わせのヘッセ行列は「その点群が地図に対してどれだけ鋭く
    決まるか」しか表さない。実際には**地図そのものの誤差**（焼くときの姿勢の
    ずれ・格子の量子化・測距の系統誤差で1〜2cm）が乗るので、そのぶんを共分散に
    足してから情報行列へ戻す。

    これを省くと、ポーズグラフのエッジが桁違いに過信になり、
    **ロバストカーネル（DCS）が正しいループ拘束まで外れ値として無効化する**
    （実測: toyota でループ拘束78本を入れても最適化後の姿勢が0.1cmしか動かなかった）。
    """
    cov = np.linalg.pinv(np.asarray(info, dtype=np.float64))
    cov = cov + np.diag([sigma_xy ** 2, sigma_xy ** 2, sigma_yaw ** 2])
    return np.linalg.inv(cov)


def _world_cov(cov_body: Cov3, yaw: float) -> Cov3:
    c, s = math.cos(yaw), math.sin(yaw)
    t = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return t @ cov_body @ t.T


@dataclass
class Frontend:
    """1周ぶんの点群を取り込んで姿勢を更新する。ループ閉じは持たない。"""

    grid: OccGrid
    motion: MotionModel
    config: FrontendConfig = field(default_factory=FrontendConfig)

    def __post_init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.pose = Pose2D(0.0, 0.0, 0.0)
        #: キーフレームの姿勢の列（`keyframes[i].pose`と同じ）
        self.trajectory: list[Pose2D] = []
        self.keyframes: list[Keyframe] = []
        self.local = LocalMap(self.config.local_map)
        #: 時刻つきの生の twist（ジャイロ+車速）。あれば点ごとの脱スキューと
        #: 推測航法の予測の両方をこの履歴から作る（`core/deskew.py`）
        self.twists = TwistBuffer()
        self._t_ref = 0
        self._path = 0.0
        #: 直前のキーフレームから積んだ推測航法の共分散（世界座標）
        self._cov_since_kf = np.zeros((3, 3))
        #: 直前のキーフレーム以降に「合っていない」周期があったか
        self._gap_since_kf = False
        self._frozen_field: SurfaceMap | None = None
        self._frozen_seq = -1
        self.lost_streak = 0
        self.updates = 0
        #: 探し直しで復帰した回数。増え続けるなら地図か点群を疑う
        self.relocs = 0
        #: 局所地図を作り直した回数（地図作成中に見失い続けた回数）
        self.restarts = 0
        #: 直近の位置合わせの診断
        self.last: RegisterResult | None = None
        #: 受け入れた位置合わせの残差の移動平均[m]（見失い判定の基準線）
        self.rms_ref = self.config.register.sigma
        self._behind_mask: np.ndarray | None = None
        self._behind_seq = -1
        #: 地図が空きと確定し、壁から `front_margin` 以上離れたセル（`_not_behind_wall`）
        self._open_mask: np.ndarray | None = None
        self._open_seq = -1
        #: 直近の周期に壁の向こうとして外した点の割合（診断）
        self.behind_ratio = 0.0
        #: 直近の周期に地図の壁より手前（地図に無い物）として外した点の割合（診断。`front_margin`）
        self.front_ratio = 0.0
        #: 外した割合が `behind_max_ratio` を超え、外した残りと全点の両方で合わせた回数・全点の方を採った回数（診断）
        self.filter_doubts = 0
        self.filter_reverts = 0
        #: 直近の位置合わせで、全点（外す前）のうち壁から `inlier_dist` 以内に来た点の数（信頼度の目安。
        #: 一致度 `inlier` は外した残りの中の割合なので、大きく遮られても 1 に近いまま）
        self.wall_hits = 0
        self._filter_doubt = False
        #: 直近`update()`で脱スキューした点群と、その基準時刻。
        #: 呼び出し側（`raspi/auto/_slam2d_nav.py`の`deskew_scan()`）が
        #: **同じ点群**を障害物検出・LOCATE用にもう一度脱スキューしたい
        #: だけのときに使い回せるようにする（Issue #19、二重計算の回避）
        self.last_points: ScanPoints | None = None

    # ── 1周期 ──

    def add_twist(self, t_ns: int, twist: Twist2D) -> None:
        """ジャイロ+車速のサンプルを**届くたびに**入れる（実機は100Hz）。

        入れておくと`update()`が点ごとの脱スキュー（`deskew_traj`）と、
        サンプル列を積んだ推測航法の予測を使う。入れなければ
        「1周期のあいだ twist は一定」の近似になる。
        """
        if not (math.isfinite(twist.vx) and math.isfinite(twist.vy)
                and math.isfinite(twist.yaw_rate)):
            return
        if self.twists.t and int(t_ns) < self.twists.t[-1] - _TIME_RESET_NS:
            # 時刻が大きく戻った（記録の再生のやり直し・時計の付け直し）。履歴は時刻が戻るサンプルを
            # 捨てるので、そのままだと新しい時刻のサンプルが二度と入らない
            self.reset_time()
        self.twists.add(t_ns, twist)

    def reset_time(self) -> None:
        """時刻の履歴（twist の履歴と点群の基準時刻）を捨てる。**姿勢・地図は触らない。**

        時刻の系が変わったとき（再生のやり直し・時計の付け直し）に呼ぶ。次の周期は時刻の差を使わず、
        呼び出し側の `dt` と今の twist で予測する（`update()` の最初の周期と同じ扱い）。
        `add_twist()` は時刻が `_TIME_RESET_NS` 以上戻ったサンプルを見ると自分で呼ぶ。
        """
        self.twists.clear()
        self._t_ref = 0

    def update(self, raw: RawScan, dt: float) -> FrontendUpdate:
        """1周ぶんの点群を取り込んで姿勢を更新する。

        段: 脱スキュー → 時刻を進める → 推測航法の予測 → 合わせる点を選ぶ → 位置合わせ
        → 運動モデルの学習 → 姿勢の確定・見失いの数え・キーフレーム。

        :param dt: 前回の`update()`からの経過[s]。点群の時刻が取れないときの予備
        """
        pts, twist, buf, use_traj = self._deskew(raw)
        first = self.updates == 0
        span, prev_t_ref = self._advance_time(pts, dt)
        pred, cov_world, info_pred, raw_delta = self._predict(
            pts, twist, buf, use_traj, first, span, prev_t_ref)
        hx, hy, all_x, all_y = self._select_hits(pts, pred)

        field_ = self._field(pred)
        matched = field_ is not None and not field_.empty and hx.size > 0
        # ★ 見失いから戻る周期の姿勢の差には、見失っていた間の推測航法のずれが全部入っている。
        #   それを1周期ぶんの回頭・前進として学習させない（15°の探し直しでジャイロのゼロ点が
        #   1.5°/s 動いた。時定数は約10秒なので、直後の推測航法での続行がそのぶん曲がる）
        recovering = self.lost_streak > 0
        lost = False
        score = 0.0
        new_pose = pred
        res: RegisterResult | None = None
        if matched:
            res, hx, hy, good, recovering = self._match(
                field_, hx, hy, all_x, all_y, pred, info_pred, recovering)
            score = res.inlier
            if good:
                new_pose = res.pose
            else:
                lost = True
        elif not first and field_ is not None and not field_.empty:
            # 地図はあるのに合わせる点が1つも無い（全点が範囲外・壁の向こう・無効）。**合わせようとして
            # いない**だけで、推測航法の姿勢のままキーフレームにして地図へ焼くと壁が二重になる。
            # 見失いとして数える（連続すれば作り直しが掛かる）
            lost = True
        self.last = res

        if not (lost or first or recovering):
            self._learn_motion(res, new_pose, span, raw_delta)
        lost = self._commit(pts, hx, hy, res, new_pose, cov_world, lost)
        self.updates += 1
        return FrontendUpdate(self.pose, score, lost, matched)

    def _deskew(self, raw: RawScan):
        """点群を脱スキューする。時刻つきの twist の履歴が点群の時間を覆っていれば点ごと、
        無ければ「1周期のあいだ twist は一定」の近似。`(点群, twist, 補正済みの履歴, 点ごとか)`。"""
        cfg = self.config
        twist = self.motion.current_twist()
        if not (math.isfinite(twist.vx) and math.isfinite(twist.vy)
                and math.isfinite(twist.yaw_rate)):
            twist = Twist2D(0.0, 0.0, 0.0)      # NaN/inf が姿勢に入ると戻らない
        buf = self._corrected_twists()
        # ★ 時刻の範囲は**有効で時刻のある点だけ**で取る。欠けたセクタの点は時刻 0 で届く
        #   （`raspi/nav/deskew.point_times_ns`）ので、全点の最小を取ると1セクタ欠けただけで
        #   `t_lo == 0` になり、その周は点ごとの脱スキューを丸ごと諦めていた
        tv = raw.t_point_ns[raw.valid & (raw.t_point_ns > 0)]
        t_lo = int(tv.min()) if tv.size else 0
        t_hi = int(tv.max()) if tv.size else 0
        use_traj = (buf is not None and t_lo > 0
                    and buf.covers(min(t_lo, self._t_ref or t_lo), t_hi))
        if use_traj:
            pts = deskew_traj(raw, buf, mount_x=cfg.mount_x, mount_y=cfg.mount_y,
                              max_range=cfg.max_range)
        else:
            pts = deskew(raw, twist, mount_x=cfg.mount_x, mount_y=cfg.mount_y,
                         max_range=cfg.max_range)
        self.last_points = pts
        return pts, twist, buf, use_traj

    def _advance_time(self, pts: ScanPoints, dt: float) -> tuple[float, int]:
        """点群の基準時刻を進め、前回からの経過 `span`[s] と前回の基準時刻を返す。

        ★ 時刻が前の周より戻った周も、そのまま今回の時刻を基準にする。`_predict` の `buf.delta(前回, 今回)`
          は戻った時間ぶんの動きの逆（後ろへ戻す予測）になるが、**姿勢は点群の時刻のもの**なのでそれで
          整合している。予測を恒等にすると、時刻のゆらぎで戻った周の次の周が戻ったぶんを余計に進めて
          前へ出る（2026-12-08 sim.slam_bench harsh の circuit_chicane_b で RACE の誤差 13→63cm、
          基準時刻を据え置く形でも 13→335cm に悪化した）。時計が付け直されて大きく戻った場合は
          `add_twist` が `reset_time()` で履歴を捨てる。
        """
        span = dt
        if self._t_ref and pts.t_ref_ns:
            span = (pts.t_ref_ns - self._t_ref) / NS
            if not (0.0 < span < 1.0):     # 時刻が跳んだ。呼び出し間隔で代用する
                span = dt
        prev_t_ref = self._t_ref
        if pts.t_ref_ns:
            self._t_ref = pts.t_ref_ns
        return max(1e-3, span), prev_t_ref

    def _predict(self, pts: ScanPoints, twist: Twist2D, buf, use_traj: bool, first: bool,
                 span: float, prev_t_ref: int):
        """推測航法の予測。`(予測の姿勢, 共分散(世界), その情報行列, 補正前の履歴の差 or None)`。"""
        raw_delta: Pose2D | None = None
        if first:
            delta_pred = Pose2D(0.0, 0.0, 0.0)
            cov_body = np.diag([1e-6, 1e-6, 1e-8])
        elif not pts.t_ref_ns and prev_t_ref > 0:
            # 有効な点が無い周は`_t_ref`が進まない。ここで姿勢だけ1周期進めると、
            # 次の周の`buf.delta(prev_t_ref, t_ref)`が2周期ぶんを返して二重に積まれる
            delta_pred = Pose2D(0.0, 0.0, 0.0)
            cov_body = self.motion.prediction_covariance(span)
        else:
            if use_traj and prev_t_ref > 0:
                delta_pred = buf.delta(prev_t_ref, pts.t_ref_ns)
                raw_delta = self.twists.delta(prev_t_ref, pts.t_ref_ns)
            else:
                delta_pred = integrate_twist(twist, span)
            cov_body = self.motion.prediction_covariance(span)
        pred = compose(self.pose, delta_pred)
        cov_world = _world_cov(cov_body, self.pose.yaw)
        info_pred = np.linalg.inv(cov_world + np.eye(3) * 1e-12)
        return pred, cov_world, info_pred, raw_delta

    def _select_hits(self, pts: ScanPoints, pred: Pose2D):
        """合わせる点を選ぶ（範囲内の当たり。凍結地図なら壁の向こう・手前の点を外す）。
        `(外した残り x, y, 外す前 x, y)`。"""
        cfg = self.config
        d = np.hypot(pts.x, pts.y)
        sel = pts.hit & (d <= cfg.match_range)
        hx, hy = pts.x[sel], pts.y[sel]
        self.behind_ratio = 0.0
        self.front_ratio = 0.0
        self._filter_doubt = False
        all_x, all_y = hx, hy
        if self.grid.frozen and (cfg.behind_margin > 0.0 or cfg.front_margin > 0.0) and hx.size > 0:
            keep = self._not_behind_wall(hx, hy, pred)
            hx, hy = hx[keep], hy[keep]
        return hx, hy, all_x, all_y

    def _match(self, field_: SurfaceMap, hx, hy, all_x, all_y, pred: Pose2D, info_pred,
               recovering: bool):
        """位置合わせ（外しすぎなら全点でも、合わなければ探し直しも）。
        `(結果, 採った点 x, y, 合ったか, 見失いから戻る周期か)`。"""
        cfg = self.config
        res = register(field_, hx, hy, pred, prior=pred, prior_info=info_pred,
                       config=cfg.register)
        if self._filter_doubt:
            # 外した点が多すぎる: 全点でも合わせ、全点のうち壁に乗る点が多い姿勢を採る（`behind_max_ratio`）
            self.filter_doubts += 1
            alt = register(field_, all_x, all_y, pred, prior=pred, prior_info=info_pred,
                           config=cfg.register)
            # 差が小さければ外した方のまま（全点の方は地図に無い物の点が残差を膨らませ、見失い判定に掛かりやすい）
            h_alt = _wall_hits(field_, all_x, all_y, alt.pose, cfg.register.inlier_dist)
            h_res = _wall_hits(field_, all_x, all_y, res.pose, cfg.register.inlier_dist)
            if h_alt > 1.1 * h_res + 3:
                res, hx, hy = alt, all_x, all_y
                self.filter_reverts += 1
        good = self._good(res)
        if not good and self.lost_streak + 1 >= cfg.reloc_after:
            alt = self._relocalize(field_, hx, hy, pred)
            if alt is not None and self._good(alt):
                res, good = alt, True
                self.relocs += 1
                recovering = True
        self.wall_hits = _wall_hits(field_, all_x, all_y, res.pose, cfg.register.inlier_dist)
        if good:
            a = cfg.rms_alpha
            self.rms_ref += a * (min(res.rms, cfg.max_rms) - self.rms_ref)
        return res, hx, hy, good, recovering

    def _learn_motion(self, res: RegisterResult | None, new_pose: Pose2D, span: float,
                      raw_delta: Pose2D | None) -> None:
        """位置合わせで決まった姿勢の差から、運動モデル（ジャイロのゼロ点・倍率）を学ぶ。"""
        cfg = self.config
        if res is not None:
            info_body = rotate_info(res.info / max(cfg.register.info_scale, 1e-12), new_pose.yaw)
            self.motion.update(between(self.pose, new_pose), span, info_body, raw_delta,
                               absolute=self.grid.frozen)
        else:
            self.motion.update(between(self.pose, new_pose), span, None, raw_delta,
                               absolute=self.grid.frozen)

    def _commit(self, pts: ScanPoints, hx, hy, res: RegisterResult | None, new_pose: Pose2D,
                cov_world, lost: bool) -> bool:
        """姿勢を確定し、見失いを数え（続けば局所地図を作り直す）、動いていればキーフレームを足す。
        見失いとして返すかを返す（作り直した周期は見失いとして返さない）。"""
        cfg = self.config
        self._path += math.hypot(new_pose.x - self.pose.x, new_pose.y - self.pose.y)
        self.pose = new_pose
        self._cov_since_kf = self._cov_since_kf + cov_world
        restarted = False
        if lost:
            self.lost_streak += 1
            self._gap_since_kf = True
            if (not self.grid.frozen and self.lost_streak >= cfg.restart_after):
                # 見失ったまま走り続けない。今の点群から局所地図を作り直す
                self.local.clear()
                self.restarts += 1
                self.lost_streak = 0
                lost = False                # 下で新しいキーフレームとして採る
                restarted = True
        else:
            self.lost_streak = 0

        if not self.grid.frozen and not lost and (restarted or self._moved_enough()):
            self._add_keyframe(pts, hx, hy, res)
        return lost

    def corrected_delta(self, t0_ns: int, t1_ns: int) -> Pose2D:
        """`t0`の車体から見た`t1`の姿勢を、学習済みのバイアス・倍率で補正した履歴から積む。

        `update()`の推測航法の予測と同じ補正。履歴が2点未満なら恒等。呼び出しごとに
        区間の周りのサンプルだけを補正する（走行中に50Hzで呼ばれる）。
        """
        tw = self.twists
        n = len(tw)
        if n < 2:
            return Pose2D(0.0, 0.0, 0.0)
        i0 = max(0, bisect.bisect_left(tw.t, t0_ns) - 2)
        i1 = min(n, bisect.bisect_right(tw.t, t1_ns) + 2)
        correct = getattr(self.motion, "correct", None)
        buf = TwistBuffer()
        for k in range(i0, i1):
            w = Twist2D(tw.vx[k], tw.vy[k], tw.w[k])
            buf.add(tw.t[k], correct(w) if correct is not None else w)
        if len(buf) < 2:
            return tw.delta(t0_ns, t1_ns)
        return buf.delta(t0_ns, t1_ns)

    def _corrected_twists(self) -> TwistBuffer | None:
        """生のサンプルに、学習済みのバイアス・倍率を適用した履歴を作る。"""
        if len(self.twists) < 2:
            return None
        correct = getattr(self.motion, "correct", None)
        out = TwistBuffer()
        for t, vx, vy, w in zip(self.twists.t, self.twists.vx, self.twists.vy, self.twists.w):
            tw = Twist2D(vx, vy, w)
            out.add(t, correct(tw) if correct is not None else tw)
        return out

    def _good(self, r: RegisterResult) -> bool:
        cfg = self.config
        limit = max(cfg.max_rms, self.rms_ref * cfg.rms_factor)
        return (r.used >= cfg.min_used and r.inlier >= cfg.min_inlier
                and r.rms <= limit)

    def _wall_rays(self, hx: np.ndarray, hy: np.ndarray, pred: Pose2D):
        """点ごとの `(LiDAR からの距離, 同じ向きの地図の壁までの距離, 格子の外か, 列, 行)`。

        壁までの距離は両隣のレイ（`behind_spread`）の**遠い方**（向きのずれで正しい点を消さない）。
        点は脱スキュー済みで`t_ref`時点の車体座標なので、レイも`t_ref`時点の
        LiDAR の位置から撃つ（点との距離もそこから測るので、走行中の移動は相殺される）。
        """
        cfg = self.config
        g = self.grid
        if self._behind_mask is None or self._behind_seq != g.seq:
            # 1セル太らせて角度分解能で壁の隙間を抜けないようにする（厚み3セル以上に
            # なるので、レイは1セル刻みで撃ってよい）
            self._behind_mask = dilate(g.wall_mask(), 1)
            self._behind_seq = g.seq
        c, s = math.cos(pred.yaw), math.sin(pred.yaw)
        ox = pred.x + c * cfg.mount_x - s * cfg.mount_y
        oy = pred.y + s * cfg.mount_x + c * cfg.mount_y
        bx, by = hx - cfg.mount_x, hy - cfg.mount_y
        r = np.hypot(bx, by)
        ang = np.arctan2(by, bx) + pred.yaw
        n = ang.size
        rays = np.concatenate([ang - cfg.behind_spread, ang, ang + cfg.behind_spread])
        # ★ レイは LiDAR から`_BEHIND_START`先から撃つ。車体の上に壁は無いが、地図には
        #   出発前に止まっている間の自車の近くの点が壁として焼かれていることがあり、
        #   起点から撃つと全点が「壁の向こう」になった（sim.slam_bench の course2/3）
        t0 = _BEHIND_START
        # レイは**その点の距離＋余裕**まで進めば足りる（それより先に壁があっても判定は同じ）。
        # 全点をその周の最遠点まで撃つと、点の距離の中央値 0.7m に対して 5.6m 進めていた
        # （`update()` の時間の7割）。距離の順に束ねて、束ごとに束の中の最遠点まで撃つ
        exp = np.empty((3, n))
        for part in np.array_split(np.argsort(r), _BEHIND_BUCKETS):
            if part.size == 0:
                continue
            a = rays.reshape(3, n)[:, part].reshape(-1)
            reach = float(r[part].max()) + cfg.behind_margin + g.resolution
            exp[:, part] = g.raycast(ox + t0 * np.cos(a), oy + t0 * np.sin(a), a, reach,
                                     mask=self._behind_mask, fill=0,
                                     step=g.resolution).reshape(3, part.size)
        # 太らせたぶん（1セル）壁が手前に来ているので戻す
        expected = exp.max(axis=0) + g.resolution + t0
        # `raycast`は格子の外を壁とみなすので、格子の外の点は判定しない
        # （`associate()`が捨てるので無害。数えると除去率の上限を誤って超える）
        col, row = g.to_cell(ox + r * np.cos(ang), oy + r * np.sin(ang))
        outside = ~g.inside(col, row)
        return r, expected, outside, col, row

    def behind_wall(self, hx: np.ndarray, hy: np.ndarray, pose: Pose2D) -> np.ndarray:
        """凍結地図の壁の向こう（壁＋`behind_margin` より遠い）に見えた点か（`True`）。車体座標の点。

        LiDAR の光は壁を通らないので、壁の向こうの点は**低い壁の上を越えて見えた奥**か**壁での反射**。
        障害物の検出（`raspi/nav/obstacles.detect`）が使う。地図が凍結していない・`behind_margin` が 0 なら全部 False。
        """
        n = np.asarray(hx).size
        if not self.grid.frozen or self.config.behind_margin <= 0.0 or n == 0:
            return np.zeros(n, dtype=bool)
        r, expected, outside, _, _ = self._wall_rays(np.asarray(hx, float), np.asarray(hy, float), pose)
        return (r > expected + self.config.behind_margin) & ~outside

    def _not_behind_wall(self, hx: np.ndarray, hy: np.ndarray, pred: Pose2D) -> np.ndarray:
        """地図の壁で説明できる点（`True`）。凍結地図の壁までのレイの距離と比べて壁の向こう
        （`behind_margin`）の点を、地図が空きと確定した所（壁から `front_margin` 以上）に落ちた
        地図に無い物の点を外す（`_wall_rays`）。"""
        cfg = self.config
        g = self.grid
        r, expected, outside, col, row = self._wall_rays(hx, hy, pred)
        n = r.size
        behind = (r > expected + cfg.behind_margin) if cfg.behind_margin > 0.0 \
            else np.zeros(n, dtype=bool)
        front = np.zeros(n, dtype=bool)
        if cfg.front_margin > 0.0:
            if self._open_mask is None or self._open_seq != g.seq:
                # 4近傍の膨張なので斜めは `front_margin/√2` まで寄る（それでも測距の誤差より十分大きい）
                cells = int(math.ceil(cfg.front_margin / g.resolution))
                self._open_mask = g.known_free_mask() & ~dilate(g.wall_mask(), cells)
                self._open_seq = g.seq
            ins = ~outside
            front[ins] = self._open_mask[row[ins], col[ins]]
        keep = ~(behind | front) | outside
        dropped = 1.0 - float(keep.mean())
        self.behind_ratio = float((behind & ~outside).mean())
        self.front_ratio = float((front & ~outside).mean())
        if dropped > cfg.behind_max_ratio:
            if int(keep.sum()) < cfg.min_used:
                return np.ones(n, dtype=bool)        # 残りでは合わせられない。全点で
            self._filter_doubt = True                # 残りと全点の両方で合わせて比べる（`update`）
        return keep

    def _relocalize(self, field_: SurfaceMap, hx, hy, center: Pose2D) -> RegisterResult | None:
        """見失ったときの探し直し。**粗→中→細の3段探索**。

        ±`reloc_trans`(0.4m)・±`reloc_rot`(15°) を一段で総当たりすると
        21×21×21=9261候補×点数の対応付けで59〜65msかかり、その間`plan()`は
        `auto/cmd`の50Hz送信も止まるので`cmd_deadman_ms`(既定150ms)に掛かる。

        `slam2d/backend/loop_detection.py`のループ検出が使っているのと同じ
        パターン（粗い段は刻み・sigmaを広げて「山のふもと」だけ探し、後段で
        絞り込む）を使う。**曖昧さの判定（`reloc_ambiguity`）は
        全域を見る粗い段でやる**——中段・細段は粗い段が見つけた
        峰の周りしか見ないので、そこで曖昧さを判定すると「近くに競合が無い」
        としか言えず、離れた場所にある似た形（平行な車線など）を見落とす。
        """
        cfg = self.config
        coarse_trans_step = max(cfg.reloc_trans_step * 1.5, cfg.reloc_trans / 10.0)
        coarse_rot_step = max(cfg.reloc_rot_step * 1.5, cfg.reloc_rot / 8.0)
        coarse = search(field_, hx, hy, center, trans=cfg.reloc_trans, rot=cfg.reloc_rot,
                        trans_step=coarse_trans_step, rot_step=coarse_rot_step,
                        sigma=max(0.06, coarse_trans_step * 0.8), max_points=64)
        if coarse.score <= 0.0:
            return None
        # 最良が窓の端なら真の解は窓の外かもしれない。中心を移して1度だけ探し直し、
        # それでも端なら信用しない（端の値に飛ばない）
        if coarse.edge:
            coarse = search(field_, hx, hy, coarse.pose, trans=cfg.reloc_trans,
                            rot=cfg.reloc_rot, trans_step=coarse_trans_step,
                            rot_step=coarse_rot_step,
                            sigma=max(0.06, coarse_trans_step * 0.8), max_points=64)
            if coarse.score <= 0.0 or coarse.edge:
                return None
        # ★ 離れた候補が肉薄しているなら飛び移らない（曖昧さの判定は上の docstring 参照）
        if coarse.second >= cfg.reloc_ambiguity * coarse.score:
            return None

        mid = search(field_, hx, hy, coarse.pose,
                    trans=coarse_trans_step * 1.5, rot=coarse_rot_step * 1.5,
                    trans_step=cfg.reloc_trans_step, rot_step=cfg.reloc_rot_step,
                    sigma=0.05, max_points=96)
        fine = search(field_, hx, hy, mid.pose,
                     trans=cfg.reloc_trans_step * 2.0, rot=cfg.reloc_rot_step * 2.0,
                     trans_step=cfg.reloc_trans_step * 0.5, rot_step=cfg.reloc_rot_step * 0.5,
                     sigma=0.03, max_points=160)
        return register(field_, hx, hy, fine.pose, prior=fine.pose, prior_info=ANCHOR_INFO,
                        config=cfg.register)

    def _field(self, around: Pose2D) -> SurfaceMap | None:
        if self.grid.frozen:
            if self._frozen_field is None or self._frozen_seq != self.grid.seq:
                g = self.grid
                mean = g.hit_mean()
                self._frozen_field = SurfaceMap(
                    g.wall_mask(), resolution=g.resolution, origin=g.origin,
                    mean_x=None if mean is None else mean[0],
                    mean_y=None if mean is None else mean[1],
                    known=g.seen > 0, max_dist=self.config.frozen_max_dist)
                self._frozen_seq = g.seq
            return self._frozen_field
        return self.local.field(around)

    def _moved_enough(self) -> bool:
        if not self.keyframes:
            return True
        kf = self.keyframes[-1].pose
        if math.hypot(self.pose.x - kf.x, self.pose.y - kf.y) >= self.config.kf_dist:
            return True
        return abs(wrap_angle(self.pose.yaw - kf.yaw)) >= self.config.kf_yaw

    def _add_keyframe(self, pts: ScanPoints, hx, hy, res: RegisterResult | None) -> None:
        cfg = self.config
        if self.keyframes:
            # 観測できない方向の拘束は推測航法（キーフレーム間で積んだ共分散）、
            # 観測できる方向は位置合わせの情報行列が決める
            info_w = np.linalg.inv(self._cov_since_kf + np.eye(3) * 1e-12)
            if res is not None and not self._gap_since_kf:
                info_w = info_w + res.info
            info_w = inflate_info(info_w, sigma_xy=cfg.edge_sigma_xy,
                                  sigma_yaw=cfg.edge_sigma_yaw)
            # g2o の `EdgeSE2` は誤差を dst（このキーフレーム）の向きで読む
            # （`backend/loop_detection.py` の同じ箇所を参照）
            info = rotate_info(info_w, self.pose.yaw)
        else:
            info = np.zeros((3, 3))
        small = truncate(pts, cfg.map_range)
        self.grid.integrate(small, self.pose, (cfg.mount_x, cfg.mount_y))
        self.local.add(self.pose, hx, hy)
        self.keyframes.append(Keyframe(self.pose, small, hx.astype(np.float32),
                                       hy.astype(np.float32), info, self._path, self._t_ref))
        self.trajectory.append(self.pose)
        self._cov_since_kf = np.zeros((3, 3))
        self._gap_since_kf = False

    # ── 外からの差し替え ──

    def apply_correction(self, poses: list[Pose2D]) -> None:
        """ポーズグラフ最適化の結果（キーフレームごとの姿勢）を反映する。

        地図を**新しい版の格子に焼き直し**（古い版に上書きすると、同じコースを
        角度違いで重ね描きした形に崩れる）、局所地図を作り直し、今の姿勢を
        最後のキーフレームとの相対関係を保ったまま移す。
        """
        for _ in self.apply_correction_steps(poses, chunk=max(1, len(poses))):
            pass

    def apply_correction_steps(self, poses: list[Pose2D], chunk: int = 16):
        """`apply_correction()`を`chunk`キーフレームずつに分けるジェネレータ。

        キーフレーム1個の焼き直しは Pi 5 で約5ms（360個で1.8s）。1度にやると`plan()`が
        その間止まるので、呼び出し側が`next()`ごとに他の仕事を挟めるようにする。
        **最後の`next()`までこのオブジェクトの状態は変わらない**（新しい格子は別に作り、
        最後にまとめて差し替える）。途中で`update()`を呼んではいけない。
        """
        if len(poses) != len(self.keyframes) or not poses:
            raise ValueError("poses must match keyframes")
        old_last = self.keyframes[-1].pose
        rel = between(old_last, self.pose)
        g = self.grid
        new = OccGrid(resolution=g.resolution, size_m=1.0, origin=g.origin,
                      min_hits=g.min_hits, min_seen=g.min_seen, hit_weight=g.hit_weight,
                      grow=g.grow, grow_step_m=g.grow_step_m, max_size_m=g.max_size_m)
        new.hits = np.zeros_like(g.hits)
        new.misses = np.zeros_like(g.misses)
        new.hit_sx = np.zeros_like(g.hit_sx)
        new.hit_sy = np.zeros_like(g.hit_sy)
        new.hit_n = np.zeros_like(g.hit_n)
        new.height, new.width = g.hits.shape
        new.seq = g.seq + 1
        kfs = []
        for n, (p, kf) in enumerate(zip(poses, self.keyframes), 1):
            new.integrate(kf.points, p, (self.config.mount_x, self.config.mount_y))
            kfs.append(kf._replace(pose=p))
            if n % chunk == 0 and n < len(poses):
                yield n / len(poses)
        self.grid = new
        self.keyframes = kfs
        self.trajectory = [k.pose for k in kfs]
        self.local.reset_to([(k.pose, k.hx, k.hy) for k in kfs[-self.config.local_map.max_keyframes:]])
        self.pose = compose(poses[-1], rel)

    def load_map(self, grid: OccGrid) -> None:
        """事前に構築済みの地図（凍結済み想定）に差し替える。

        `reset()`と違い**姿勢は動かさない**——呼び出し側が直後にグローバル
        ローカリゼーション（`core/localize.py`）で`pose`を外部から設定する運用を
        想定している。捨てるのは直近の追跡状態だけ。
        """
        self.grid = grid
        # ★ 地図から作ったキャッシュは**全部**捨てる。どれも `grid.seq` で古さを見ているが、`seq` は
        #   格子ごとの数なので、別の格子が偶然同じ値だと前の地図のマスクを使い続ける（形が違えば添字が外れる）
        self._frozen_field = None
        self._frozen_seq = -1
        self._behind_mask = None
        self._behind_seq = -1
        self._open_mask = None
        self._open_seq = -1
        self.lost_streak = 0

    def refine(self, pts: ScanPoints, guess: Pose2D, *, trans: float | None = None,
               rot: float | None = None) -> RegisterResult | None:
        """凍結地図の上で`guess`の周りを探し直し、Gauss-Newton で仕上げた結果。

        グローバルローカリゼーションの粗い解を仕上げる用途。**姿勢は書き換えない。**
        """
        cfg = self.config
        f = self._field(guess)
        if f is None or f.empty:
            return None
        d = np.hypot(pts.x, pts.y)
        sel = pts.hit & (d <= cfg.match_range)
        hx, hy = pts.x[sel], pts.y[sel]
        if hx.size == 0:
            return None
        sr = search(f, hx, hy, guess, trans=cfg.reloc_trans if trans is None else trans,
                    rot=cfg.reloc_rot if rot is None else rot,
                    trans_step=cfg.reloc_trans_step, rot_step=cfg.reloc_rot_step)
        if sr.edge:
            # 最良が窓の端。真の解が外にあるかもしれないので、中心を移して1度だけ探し直し、
            # それでも端なら信用しない（端の値を黙って返さない）
            sr = search(f, hx, hy, sr.pose, trans=cfg.reloc_trans if trans is None else trans,
                        rot=cfg.reloc_rot if rot is None else rot,
                        trans_step=cfg.reloc_trans_step, rot_step=cfg.reloc_rot_step)
            if sr.edge:
                return None
        return register(f, hx, hy, sr.pose, prior=sr.pose, prior_info=ANCHOR_INFO,
                        config=cfg.register)
