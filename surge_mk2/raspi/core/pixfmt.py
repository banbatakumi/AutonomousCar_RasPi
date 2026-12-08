"""共有メモリの画素形式の変換を1か所に置く（`ImageRef.fmt`＝メモリ上の実際の並び）。

カメラは `YUV420`（I420: Y 面 H×W、続いて U 面・V 面 各 H/2×W/2）で撮る。色空間は
**sYCC（全範囲の BT.601＝JPEG の YCbCr と同じ）**に固定している（`camera_node`）。

- ステレオは Y 面をそのまま灰色として使う（変換なし）
- GUI・記録の JPEG は Y・U・V 面からそのまま焼く（`core/jpeg.py`。RGB から焼くより速い）
- CNN 系など色が要る側だけ、ここで RGB/BGR に直す

**OpenCV の `COLOR_YUV2BGR_I420` は使わない。** 制限範囲（16〜235）を前提にしており、
sYCC の値を通すと色が平均 4 ずれた（2026-11-17 実機、RGB888 で撮った画との比較）。ここでは
色差を元の大きさに戻してから全範囲の `YCrCb2BGR` を通す（RGB888 の画との差は平均 2.4。
残りは色差を縦横半分にした 4:2:0 の分で、記録の JPEG も同じ 4:2:0）。

`BGR888` などの3〜4バイト形式もそのまま扱える（シム・古い記録・テスト）。並びの判定は従来どおり
「`BGR` で始まるか」（`core/jpeg.py` と同じ規則。変えると4バイト形式の色が入れ替わる）。
"""

from __future__ import annotations

import numpy as np

__all__ = ["YUV420", "is_yuv420", "image_hw", "yuv420_planes", "to_bgr", "to_rgb", "to_gray"]

YUV420 = "YUV420"


def is_yuv420(fmt: str) -> bool:
    return fmt == YUV420


def image_hw(frame: np.ndarray, fmt: str) -> tuple[int, int]:
    """画像としての `(高さ, 幅)`（YUV420 の配列は高さが 1.5 倍あるため）。"""
    if is_yuv420(fmt):
        return frame.shape[0] * 2 // 3, frame.shape[1]
    return frame.shape[0], frame.shape[1]


def yuv420_planes(frame: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """I420 の `(H*3/2, W)` 配列 → `(Y, U, V)` の view。"""
    h, w = frame.shape[0] * 2 // 3, frame.shape[1]
    q = (h // 2) * (w // 2)
    flat = frame.reshape(-1)
    u = flat[h * w: h * w + q].reshape(h // 2, w // 2)
    v = flat[h * w + q: h * w + 2 * q].reshape(h // 2, w // 2)
    return frame[:h], u, v


def _yuv420_to_bgr(frame: np.ndarray, rows: tuple[int, int] | None = None) -> np.ndarray:
    import cv2

    y, u, v = yuv420_planes(frame)
    if rows is not None:
        # 色差は縦が半分なので、偶数行に広げ、さらに上下 4 行（色差 2 行）の余白を付けて切る。
        # 色差の拡大（線形補間）は隣の行を見るので、余白があれば帯の中は全面の変換と同じ値になる。
        # 余白が色差 1 行だと 1 行の帯で色差が 3 行になり、Pi の OpenCV（5.0、ARM）の resize は
        # 元が 3 行以下のとき値が 1 ずれる（4 行以上なら全面と一致。Mac では起きない）
        r0, r1 = rows
        a0, a1 = max(0, (r0 & ~1) - 4), min(y.shape[0], ((r1 + 1) & ~1) + 4)
        if a1 - a0 < 8:  # 画面の端で余白が削れても色差を 4 行以上にする
            a1 = min(y.shape[0], a0 + 8)
            a0 = max(0, a1 - 8)
        y, u, v = y[a0:a1], u[a0 // 2:a1 // 2], v[a0 // 2:a1 // 2]
    h, w = y.shape
    cr = cv2.resize(v, (w, h), interpolation=cv2.INTER_LINEAR)
    cb = cv2.resize(u, (w, h), interpolation=cv2.INTER_LINEAR)
    bgr = cv2.cvtColor(cv2.merge([np.ascontiguousarray(y), cr, cb]), cv2.COLOR_YCrCb2BGR)
    if rows is not None:
        bgr = bgr[r0 - a0:r1 - a0]
    return bgr


def to_bgr(frame: np.ndarray, fmt: str, rows: tuple[int, int] | None = None) -> np.ndarray:
    """共有メモリの生フレーム → BGR の `(H, W, 3)`。

    :param rows: 画像の行 `(上, 下)` だけを返す（`0 <= 上 < 下 <= H`）。YUV420 は**その帯だけ変換する**
        （矢印信号のように画面の一部しか見ない側が、全面の変換を払わないため）。値は全面を変換して
        切り出したものと同じ
    """
    if is_yuv420(fmt):
        return _yuv420_to_bgr(frame, rows)
    if rows is not None:
        frame = frame[rows[0]:rows[1]]
    if fmt.startswith("BGR"):
        return frame[..., :3]
    return np.ascontiguousarray(frame[..., 2::-1])


def to_rgb(frame: np.ndarray, fmt: str) -> np.ndarray:
    """共有メモリの生フレーム → RGB の `(H, W, 3)`。BGR 系は入れ替えた view を返す（コピーしない）。"""
    if is_yuv420(fmt):
        return _yuv420_to_bgr(frame)[..., ::-1]
    if fmt.startswith("BGR"):
        return frame[..., 2::-1]
    return frame[..., :3]


def to_gray(frame: np.ndarray, fmt: str) -> np.ndarray:
    """共有メモリの生フレーム → 灰色の `(H, W)`。YUV420 は Y 面の view（変換なし）。"""
    if is_yuv420(fmt):
        return frame[: frame.shape[0] * 2 // 3]
    if frame.ndim == 2:
        return frame
    import cv2

    img = frame[:, :, :3] if frame.shape[2] == 4 else frame
    code = cv2.COLOR_RGB2GRAY if fmt.startswith("RGB") else cv2.COLOR_BGR2GRAY
    return cv2.cvtColor(np.ascontiguousarray(img), code)
