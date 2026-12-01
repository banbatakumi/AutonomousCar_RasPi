"""走行記録（.mcap）から、前輪エンコーダ（AS5600）の読みが鏡像になった区間を出す。

    python3 -m raspi.tools.encoder_mirror ~/Downloads/surge_20261128_072613.mcap
    python3 -m raspi.tools.encoder_mirror run.mcap --min-ms 30

## 何を見るか

`/vehicle_state` の `front_angle`（**ファームが手を加える前の生の読み**。ADC ÷ フルスケール × 2π）の
角速度の向きを、後輪の周速（`wheel_speed[2:4]` の平均）と比べる。前輪の取付の向き（左右で逆）は、
走行中の大半を占める正常な区間から決める。鏡像の間は、回転量の大きさはそのままで向きだけが逆になる。

## なぜ要るか

実機 `surge_20261128_072613` で、鏡像は**左右の 2 チャンネルが同時に**、左へ大きく切ったときに起きていた
（舵 0.35rad 以上で 28〜37%、右いっぱいでは 0%）。左右の角度の和の変化の向きも反転していたので、
ADC の DMA の取り違えではない。センサ基板（`OtherBoard_V1`）の AS5600 の DIR（8 番ピン）が未接続なので、
ここを GND につないだ後に、この判定で鏡像の区間が 0 になることを確かめる。ファームの補正
（`encoder_direction.c`）は上位へ報告する車輪速度を直すだけで、`front_angle` は直さない。
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

#: 後輪の周速がこれ未満の間は判定しない [m/s]（低速では向きが当てにならない）
MIN_REAR_M_S = 0.5
#: 逆向きとみなす前輪の角速度の下限 = 後輪の周速 [m/s] × これ [rad/m]（車輪半径約 31mm の 1/4。雑音で拾わない）
MIN_RATIO_RAD_PER_M = 8.0
#: これ以内の間隔で続く標本は同じ区間にまとめる [標本]
MERGE_GAP = 5


@dataclass
class Segment:
    wheel: str                   #: "FL" / "FR"
    t0: float                    #: 記録の最初からの秒
    t1: float
    speed: float                 #: 区間の始めの車速 [m/s]
    steer: float                 #: 区間の始めの実舵角 [rad]（左が正）

    @property
    def ms(self) -> float:
        return (self.t1 - self.t0) * 1000.0


def mirrored(t: np.ndarray, front_angle: np.ndarray, rear: np.ndarray) -> np.ndarray:
    """標本ごとに、前輪 [FL, FR] の読みが鏡像（後輪と逆向きに回って見える）か。形は (n, 2)、最初の行は False。

    :param front_angle: (n, 2) の生の角度 [rad]（0〜2π）
    :param rear: 後輪の周速 [m/s]（前進が正）
    """
    out = np.zeros((len(t), 2), dtype=bool)
    if len(t) < 3:
        return out
    dth = (np.diff(front_angle, axis=0) + np.pi) % (2 * np.pi) - np.pi
    w = dth / np.maximum(np.diff(t), 1e-6)[:, None]
    r = rear[1:]
    moving = np.abs(r) >= MIN_REAR_M_S
    for k in range(2):
        m = moving & (np.abs(w[:, k]) > 1e-3)
        if not m.any():
            continue
        # 取付の向き: 正常な区間（大半）の、後輪の周速に対する角速度の符号
        sign = np.sign(np.median(w[m, k] / r[m]))
        if sign == 0:
            continue
        out[1:, k] = moving & (w[:, k] * sign * r < 0) & (np.abs(w[:, k]) > MIN_RATIO_RAD_PER_M * np.abs(r))
    return out


def segments(t: np.ndarray, flags: np.ndarray, speed: np.ndarray, steer: np.ndarray,
             min_samples: int = 3) -> list[Segment]:
    """鏡像の標本を区間にまとめる（`MERGE_GAP` 以内の切れ目はつなぐ。`min_samples` 未満の区間は捨てる）。"""
    out: list[Segment] = []
    for k, name in enumerate(("FL", "FR")):
        idx = np.nonzero(flags[:, k])[0]
        groups: list[list[int]] = []
        for i in idx:
            if groups and i - groups[-1][1] <= MERGE_GAP:
                groups[-1][1] = int(i)
            else:
                groups.append([int(i), int(i)])
        for a, b in groups:
            if b - a + 1 >= min_samples:
                out.append(Segment(name, float(t[a]), float(t[b]), float(speed[a]), float(steer[a])))
    return sorted(out, key=lambda s: s.t0)


def steer_table(flags: np.ndarray, rear: np.ndarray, steer: np.ndarray) -> list[tuple[float, float, int, float]]:
    """舵角の帯ごとの、鏡像だった時間の割合 `(下限, 上限, 標本数, 割合)`（左右どちらかが鏡像）。"""
    bins = (-0.5, -0.35, -0.25, -0.15, -0.05, 0.05, 0.15, 0.25, 0.35, 0.5)
    any_m = flags.any(axis=1)
    moving = np.abs(rear) >= 1.0
    rows = []
    for lo, hi in zip(bins[:-1], bins[1:]):
        m = moving & (steer >= lo) & (steer < hi)
        if m.any():
            rows.append((lo, hi, int(m.sum()), float(any_m[m].mean())))
    return rows


def read(path: Path) -> dict[str, np.ndarray]:
    from mcap.reader import make_reader

    t, fa, ws, v, st = [], [], [], [], []
    t0 = None
    with open(path, "rb") as f:
        reader = make_reader(f)
        for md in reader.iter_metadata():
            if md.name == "surge" and "t0_mono_ns" in md.metadata:
                t0 = int(md.metadata["t0_mono_ns"])
        for _s, _c, msg in reader.iter_messages(topics=["/vehicle_state"]):
            d = json.loads(msg.data)
            if "front_angle" not in d:
                continue
            t.append(d["t_capture"])
            fa.append(d["front_angle"])
            ws.append(d["wheel_speed"])
            v.append(d["speed"])
            st.append(d["steer_actual"])
    ta = np.asarray(t, dtype=float)
    ta = (ta - (t0 if t0 is not None else (ta[0] if len(ta) else 0.0))) / 1e9
    wsa = np.asarray(ws, dtype=float).reshape(-1, 4)
    return {"t": ta, "front_angle": np.asarray(fa, dtype=float).reshape(-1, 2),
            "rear": (wsa[:, 2] + wsa[:, 3]) / 2.0, "speed": np.asarray(v, dtype=float),
            "steer": np.asarray(st, dtype=float)}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mcap", type=Path)
    ap.add_argument("--min-ms", type=float, default=30.0, help="これより短い区間は出さない [ms]（100Hz で 3 標本）")
    args = ap.parse_args()
    d = read(args.mcap)
    if len(d["t"]) < 3:
        print("front_angle を含む /vehicle_state が無い")
        return 1
    flags = mirrored(d["t"], d["front_angle"], d["rear"])
    dt = float(np.median(np.diff(d["t"])))
    segs = segments(d["t"], flags, d["speed"], d["steer"], min_samples=max(1, round(args.min_ms / 1000 / dt)))
    print(f"# 前輪エンコーダの鏡像 {args.mcap.name}")
    print(f"区間 {len(segs)} 本（FL {sum(s.wheel == 'FL' for s in segs)}・FR {sum(s.wheel == 'FR' for s in segs)}）")
    for s in segs:
        print(f"  {s.wheel} {s.t0:7.2f}〜{s.t1:7.2f}s（{s.ms:4.0f}ms）車速 {s.speed:4.2f}m/s 舵 {s.steer:+.3f}rad")
    print("舵角の帯ごとの割合（後輪 1m/s 以上、左右どちらか）:")
    for lo, hi, n, frac in steer_table(flags, d["rear"], d["steer"]):
        print(f"  [{lo:+.2f}, {hi:+.2f}) 標本 {n:5d}  {frac * 100:5.1f}%")
    return 0


if __name__ == "__main__":
    sys.exit(main())
