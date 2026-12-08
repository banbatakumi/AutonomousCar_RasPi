"""記録したときの校正値（`max_steer`・`steer_link`・カメラの fx）を記録から読み、学習で揃っているかを確かめる。

## なぜ要るか（2026-12-08 のレビュー B-12）

学習が契約（`train_config.json` → モデル同梱の JSON）に書く `max_steer`・`steer_link` は「手本の舵角の数値の意味」で、
推論側（`raspi/nodes/cam_e2e_node.py` の `steer_relink` など）はそれを使って今の車の舵角へ読み替える。以前は
`ml_e2e`・`ml_cam_e2e` が**学習した時点の** `vehicle.toml` から取っていたので、記録の後にステアを校正し直すと、
古い換算で録った手本に新しい換算が付いて契約に書かれ、ノードが誤った読み替えをする（警告も出ない）。
`ml_stereo_e2e` だけが記録ごとの `calib_values` を使っていた（レビュー M10）。ここでその方式を3系統で共通にする。

## 決まり

- 抽出のとき、記録（mcap）のメタデータ `provenance.vehicle_toml`（記録したときの `vehicle.toml` の全文。
  `raspi/rec/provenance.py`）から `calib_values` を作り、記録ごとに残す（`ml_e2e`・`ml_stereo_e2e` は
  `dataset.json` の `records.<名前>.calib_values`、`ml_cam_e2e` は `frames/calib.json`）
- 学習はそれだけを使い、**今の `vehicle.toml` を見ない**。記録の間で `max_steer`・`steer_link`・画像の幅が
  食い違えば止める（混ぜると舵角の意味が1つに決まらない）
- 記録に校正値が無い（`provenance` の無い古い記録・この仕組みの前に抽出したデータ）なら止める。
  **`--assume-current-calib` を付けたときだけ**今の `vehicle.toml` で補って通す（警告を出す）。
  記録した後に校正を直していないと分かっているときだけ使う
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

__all__ = ["SOURCE_RECORDED", "SOURCE_CURRENT", "ASSUME_FLAG", "CalibError", "ResolvedCalib",
           "recorded_vehicle", "calib_values", "calib_for_recording", "resolve", "add_assume_arg"]

#: `calib_values["source"]`: 記録の `provenance` から作った値
SOURCE_RECORDED = "記録"
#: `calib_values["source"]`: 記録に校正値が無く、今の `vehicle.toml` で作った値（`ml_stereo_e2e` の抽出の代用）
SOURCE_CURRENT = "今の vehicle.toml"
#: 記録に校正値が無いデータを今の toml で通す引数
ASSUME_FLAG = "--assume-current-calib"

_ROOT = Path(__file__).resolve().parents[1]


class CalibError(ValueError):
    """校正値が無い・記録の間で食い違う（学習を止める）。"""


@dataclass
class ResolvedCalib:
    """学習が使う校正値（記録の間で揃っていることを確かめたもの）。"""

    max_steer: float
    steer_link: tuple[float, float]
    #: 保存した画像（幅 `image_w`）の右・左のカメラの水平焦点距離 [px]（記録の中央値）
    fx_px: float
    fx_px_left: float
    image_w: int
    #: 記録の名前 → その記録の `calib_values`（今の toml で補ったものも含む）
    per_record: dict[str, dict] = field(default_factory=dict)
    #: 今の `vehicle.toml` で補った記録（`--assume-current-calib`）
    assumed: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)


def recorded_vehicle(mcap_path: str | Path):
    """記録したときの `Vehicle`（メタデータ `provenance.vehicle_toml`）。無ければ `None`。"""
    if str(_ROOT) not in sys.path:
        sys.path.insert(0, str(_ROOT))
    from raspi.core.vehicle import Vehicle
    from tools.stereo_bench.data import load_run_info

    return Vehicle.from_provenance(load_run_info(mcap_path))


def calib_values(vehicle, image_w: int, *, source: str = SOURCE_RECORDED) -> dict:
    """`vehicle` から学習が使う校正値（`dataset.json` などに記録ごとに残す形）。

    - `fx_px`・`fx_px_left`: 保存した画像（幅 `image_w`）の右・左のカメラの水平焦点距離（画像の向きの拡張）
    - `max_steer`・`steer_link`: 車両状態・手本の舵角の正規化と、その舵角の意味（ステアのリンクの換算）
    """
    from ml_common.yaw_aug import camera_fx_px

    return {"source": source, "image_w": int(image_w),
            "fx_px": camera_fx_px(vehicle, "front", image_w), "fx_px_left": camera_fx_px(vehicle, "left", image_w),
            "max_steer": float(vehicle.max_steer), "steer_link": [float(x) for x in vehicle.steer_link]}


def calib_for_recording(mcap_path: str | Path, image_w: int) -> dict | None:
    """記録の `provenance` からの `calib_values`。記録に校正値が無ければ `None`（今の toml では補わない）。"""
    v = recorded_vehicle(mcap_path)
    return None if v is None else calib_values(v, image_w)


def _is_recorded(c: dict | None) -> bool:
    return bool(c) and c.get("source", SOURCE_RECORDED) == SOURCE_RECORDED


def resolve(per_record: dict[str, dict | None], *, assume_current: bool, image_w: int | None = None,
            current_vehicle=None) -> ResolvedCalib:
    """記録ごとの `calib_values` → 学習が使う値。揃わない・無ければ `CalibError`（理由つき）。

    :param per_record: 記録の名前 → `calib_values`（無ければ `None`。`source` が `SOURCE_CURRENT` のものは
        「記録に校正値が無い」と同じ扱い）
    :param assume_current: `--assume-current-calib`。校正値の無い記録を今の `vehicle.toml` で補う
    :param image_w: 学習に使う画像の幅（補うときの fx の基準・記録の幅との照合）
    :param current_vehicle: 補うときの `Vehicle`（テスト用。省略は `Vehicle.load()`）
    """
    if not per_record:
        raise CalibError("記録が無い")
    missing = sorted(name for name, c in per_record.items() if not _is_recorded(c))
    out: dict[str, dict] = {}
    warnings: list[str] = []
    if missing and not assume_current:
        raise CalibError(
            f"記録したときの校正値が無い記録がある（{'・'.join(missing)}）。記録に校正値（provenance）が無い古い記録か、"
            f"この仕組みの前に抽出したデータ。抽出し直すか、記録の後で校正（ステア・カメラ）を直していないと"
            f"分かっているなら {ASSUME_FLAG} で今の vehicle.toml の値で学習する")
    if missing:
        if current_vehicle is None:
            if str(_ROOT) not in sys.path:
                sys.path.insert(0, str(_ROOT))
            from raspi.core.vehicle import Vehicle
            current_vehicle = Vehicle.load()
        widths = {int(c["image_w"]) for c in per_record.values() if c and c.get("image_w")}
        w = image_w or (widths.pop() if len(widths) == 1 else 0)
        if not w:
            raise CalibError("画像の幅が分からないので今の vehicle.toml の fx を求められない")
        cur = calib_values(current_vehicle, w, source=SOURCE_CURRENT)
        warnings.append(f"記録したときの校正値が無い {len(missing)}本（{'・'.join(missing)}）を今の vehicle.toml の値"
                        f"（max_steer={cur['max_steer']:.4f}・steer_link={cur['steer_link']}）で学習する"
                        f"（{ASSUME_FLAG}）。記録の後で校正を直していれば舵角の意味がずれる")
    for name, c in per_record.items():
        if name in missing:
            # 抽出のときに今の toml で作った値（ステレオの視差の帯の幾何など）は残し、舵・fx は今の toml にそろえる
            out[name] = {**(c or {}), **cur} if c else dict(cur)
        else:
            out[name] = dict(c)

    steer = {(round(float(c["max_steer"]), 6), tuple(round(float(x), 6) for x in c["steer_link"])) for c in out.values()}
    if len(steer) != 1:
        raise CalibError(f"記録によって max_steer・steer_link が違う（{sorted(steer)}）。同じ校正の記録だけで学習する")
    widths = {int(c["image_w"]) for c in out.values()}
    if len(widths) != 1:
        raise CalibError(f"記録によって画像の幅が違う（{sorted(widths)}）")
    w = widths.pop()
    if image_w and int(image_w) != w:
        raise CalibError(f"校正値の画像の幅 {w} と学習に使う画像の幅 {image_w} が違う")
    any_c = next(iter(out.values()))
    return ResolvedCalib(
        max_steer=float(any_c["max_steer"]), steer_link=(float(any_c["steer_link"][0]), float(any_c["steer_link"][1])),
        fx_px=float(np.median([c["fx_px"] for c in out.values()])),
        fx_px_left=float(np.median([c["fx_px_left"] for c in out.values()])),
        image_w=w, per_record=out, assumed=missing, warnings=warnings)


def add_assume_arg(ap) -> None:
    """学習の `argparse` に `--assume-current-calib` を足す。"""
    ap.add_argument(ASSUME_FLAG, dest="assume_current_calib", action="store_true",
                    help="記録したときの校正値が無い記録（古い記録・前に抽出したデータ）を、今の config/vehicle.toml の "
                         "max_steer・steer_link・fx で学習する（警告を出す）。記録の後で校正を直していないときだけ使う")
