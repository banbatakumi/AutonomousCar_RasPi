"""C のソース1つを共有ライブラリに組んで ctypes で読む（`slam2d/core/native.py`・`raspi/nav/native.py` が使う）。

初回の読み込みで `cc` で組み、`~/.cache/surge_mk2/` に置く（ファイル名にソースと組み方の指紋・CPU の
種類を入れる。リポジトリの中に置かないのは、`deploy.sh` の rsync で Mac の .so が Pi へ行かないように
するため）。**組めなければ `None`** を返し、呼び出し側は Python 版で回す（結果は同じ。遅いだけ）。
`SURGE_NO_NATIVE=1` なら C を使わない（テストで両方を比べる）。

**組めなかったことは黙らない。** Python 版は数倍遅く（Pi で `plan()` の周期を超えうる）、走りが
変わっても原因に気づけない。初回に `logging` の warning で理由（コンパイラの stderr の末尾）を出し、
`status()` で外から見られるようにする（`/pi/health` などに載せる口）。

★ `-ffp-contract=off`: 積和を1命令に融合させない（aarch64 の gcc は既定で融合し、丸めが Python 版と
  変わる）。`-ffast-math` も使わない。各ソースは Python 版と同じ順の演算で書き、結果をビット一致させる
"""

from __future__ import annotations

import ctypes
import hashlib
import logging
import os
import platform
import subprocess
import tempfile
from pathlib import Path

import numpy as np

__all__ = ["FLAGS", "load", "addr", "f64", "status"]

_log = logging.getLogger(__name__)

#: `load()` の結果。prefix → `"ok"` / `"disabled"`（`SURGE_NO_NATIVE`）/ `"failed: 理由"`
_STATUS: dict[str, str] = {}

#: ★ `-fno-builtin-sin/cos/sincos`: 同じ角の `sin` と `cos` を `sincos` の1回にまとめさせない（clang がまとめ、
#:   Python の `math.sin`・`math.cos` と最後の1ビットが違う値になった。Reeds-Shepp の長さで 6万件中105件）
FLAGS = ("-O2", "-fPIC", "-shared", "-ffp-contract=off", "-fno-fast-math",
         "-fno-builtin-sin", "-fno-builtin-cos", "-fno-builtin-sincos")


def _cache_dir() -> Path:
    base = os.environ.get("XDG_CACHE_HOME") or str(Path.home() / ".cache")
    return Path(base) / "surge_mk2"


def _build(source: Path, prefix: str) -> Path:
    tag = hashlib.sha256(source.read_bytes() + " ".join(FLAGS).encode()).hexdigest()[:16]
    out = _cache_dir() / f"{prefix}-{tag}-{platform.machine()}.so"
    if out.exists():
        return out
    out.parent.mkdir(parents=True, exist_ok=True)
    # 同時に起動した複数のプロセス（経路のワーカー2本など）が作っても壊れないよう、一時名で
    # 作ってから置き換える
    fd, tmp = tempfile.mkstemp(dir=out.parent, suffix=".so")
    os.close(fd)
    try:
        subprocess.run([os.environ.get("CC", "cc"), *FLAGS, "-o", tmp, str(source), "-lm"],
                       check=True, capture_output=True, timeout=60)
        os.replace(tmp, out)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)
    return out


def load(source: Path, prefix: str, sigs: dict):
    """`source` を組んで読み、`sigs`（関数名 → (戻り値の型, 引数の型の列)）を設定したライブラリ。
    組めない・`SURGE_NO_NATIVE` なら `None`。"""
    if os.environ.get("SURGE_NO_NATIVE"):
        _STATUS[prefix] = "disabled"
        return None
    try:
        so = ctypes.CDLL(str(_build(source, prefix)))
        for name, (res, args) in sigs.items():
            f = getattr(so, name)
            f.restype, f.argtypes = res, args
    except Exception as e:                  # noqa: BLE001  コンパイラが無い等。Python 版で回す
        reason = f"{type(e).__name__}: {e}"
        err = getattr(e, "stderr", None)
        if err:
            # コンパイラの言い分の末尾（エラーの本体は最後に出る）
            tail = (err.decode("utf-8", "replace") if isinstance(err, bytes) else str(err)).strip()
            reason += " / " + tail[-400:]
        _STATUS[prefix] = f"failed: {reason}"
        _log.warning("C 版（%s, %s）を使えない。Python 版で回す（結果は同じ・数倍遅い）: %s",
                     prefix, source.name, reason)
        return None
    _STATUS[prefix] = "ok"
    return so


def status() -> dict[str, str]:
    """これまでに `load()` したライブラリの状態（prefix → `"ok"`・`"disabled"`・`"failed: 理由"`）。

    `slam2d/core/native.py` は `"slam2d"`、`raspi/nav/native.py` は自分の prefix で載る。
    `"ok"` 以外なら、その `lib` は `None` で Python 版が回っている。
    """
    return dict(_STATUS)


def f64(a) -> np.ndarray:
    """C へ渡せる連続な float64 の配列（既にそうなら写さない）。"""
    return np.ascontiguousarray(a, dtype=np.float64)


def addr(a: np.ndarray) -> int:
    """配列の先頭のアドレス（`a.ctypes.data_as` より速い）。"""
    return a.__array_interface__["data"][0]
