"""校正の解析が使う車両の寸法・質量（`config/vehicle.toml` から読む）。

以前は各解析（`steer.py`・`speed.py`・`encoder.py`・`wheel.py`・`slip_gains.py`・`torque_scale.py`・`tyre.py`）が
`WHEEL_RADIUS_M = 0.030`・`WHEELBASE_M = 0.23`・`MASS_KG = 2.0` を直書きしていた（2026-12-08 のレビュー B-13）。
タイヤを替えて toml の半径を直しても校正は古い半径で計算され、`--apply` でその結果が toml に書き戻される。
「車両パラメータは `vehicle.toml` だけを見る」約束に合わせ、ここで1度だけ読んで各解析が import する。

寸法・半径は `raspi.core.vehicle.Vehicle`（全ノードと同じ読み方）、質量は `Vehicle` の外の値なので `read_toml`。
toml が読めないときは `Vehicle` と同じ既定値（`Vehicle.load` は既定値で返す）。
"""

from __future__ import annotations

from raspi.core.vehicle import Vehicle, read_toml

__all__ = ["WHEELBASE_M", "WHEEL_RADIUS_M", "MASS_KG"]

_V = Vehicle.load()

#: ホイールベース L [m]（`wheelbase`）
WHEELBASE_M: float = float(_V.wheelbase)
#: 車輪の半径 [m]（`wheel_radius`。前後同じ）
WHEEL_RADIUS_M: float = float(_V.wheel_radius)


def _mass() -> float:
    try:
        return float(read_toml().get("mass", 2.0))
    except (OSError, ValueError, TypeError):
        return 2.0


#: 体重計の車両質量 [kg]（`mass`）
MASS_KG: float = _mass()
