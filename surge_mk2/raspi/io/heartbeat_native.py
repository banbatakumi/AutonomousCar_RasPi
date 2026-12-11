"""E-Stop ハートビートの C 版（`heartbeat_native.c`）。初回の import 時にその機械でビルドして ctypes で呼ぶ。

    from raspi.io.heartbeat_native import NativeHeartbeat, load
    hb = NativeHeartbeat(PIN_HEARTBEAT)      # 使えなければ OSError
    hb.start(); ...; hb.kick(); ...; hb.stop()

## なぜ C 版が要るか

Python の `raspi/io/gpio.Heartbeat` は専用スレッドでトグルするが、Python のスレッドは
**GIL を取らないと進めない**。io_node のメインスレッドが GC・大きな JSON 化などで GIL を握ると、
その間トグルが止まる。Pi 5 で測ると、メインスレッドの 176ms の GC がそのまま 176ms の
エッジ間隔になり、スレッドを SCHED_FIFO にしても変わらなかった（2026-12-11）。STM32 は 50ms で
E-Stop をラッチするので、大会の試走で止まっている車が何度も E-Stop に入った（`surge_20261211_070411`）。

C のスレッドは GIL を持たないので、Python 側が何をしていてもトグルを続ける。**安全の意味は
Python 版と同じ**: メインループが `kick()` を `kick_timeout_s` 呼ばなければ C 側が意図的に波形を
止める。プロセスが死ねばスレッドも死んでエッジが消える。

## 形は `gpio.Heartbeat` と同じ

io_node・`bus_bridge` は `start/stop/kick/alive/stats/rt/rt_error/rt_ready/hz/kick_timeout_s` だけを使う。
`stats` は呼ぶたびに C の値を写した `HeartbeatStats`。

- ビルド先は `raspi/core/_native_build/`（`stereo_native` と同じ。git にも rsync にも載せない）
- コンパイラが無い・ビルドに失敗した・GPIO を開けない → `OSError`。io_node は Python 版に戻る
  （GIL の影響は受けるが、ハートビートが無いよりよい）
- GPIO は C が uAPI v2 で直接取る。**Python 側（gpiozero）で同じピンを開かないこと**
"""

from __future__ import annotations

import ctypes
import hashlib
import os
import platform
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from .gpio import (
    HB_GAP_ESTOP_MS,
    HB_GAP_WARN_MS,
    HB_RT_PRIORITY,
    HEARTBEAT_HZ,
    KICK_TIMEOUT_S,
    HeartbeatStats,
)

__all__ = ["NativeHeartbeat", "load", "load_error"]

_SRC = Path(__file__).with_name("heartbeat_native.c")
BUILD_DIR = Path(__file__).resolve().parents[1] / "core" / "_native_build"
_CFLAGS = ["-O2", "-shared", "-fPIC", "-std=c11", "-pthread", "-Wall"]

#: `hb_get_stats` が返す順番（C の `hb_get_stats` と揃える）
_FIELDS = ("edges", "skipped", "stalls", "max_late_ns", "max_gap_ns", "gaps_warn", "gaps_estop",
           "write_errors", "write_err_streak",
           "h_lt1", "h_lt2", "h_lt5", "h_lt10", "h_lt50", "h_ge50",
           "running", "stalled", "thread_done", "rt_ready", "rt_result", "rt_errno", "level")
_HIST_KEYS = ("<1ms", "<2ms", "<5ms", "<10ms", "<50ms", ">=50ms")

_lib = None
_tried = False
_error = ""


def _lib_path() -> Path:
    h = hashlib.sha1(_SRC.read_bytes() + " ".join(_CFLAGS).encode()).hexdigest()[:10]
    return BUILD_DIR / f"heartbeat_native-{sys.platform}-{platform.machine()}-{h}.so"


def _build(out: Path) -> None:
    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    cc = os.environ.get("CC", "cc")
    # 同時に2つ起動しても壊れないよう、一時ファイルに作ってから置き換える
    fd, tmp = tempfile.mkstemp(suffix=".so", dir=BUILD_DIR)
    os.close(fd)
    try:
        subprocess.run([cc, *_CFLAGS, str(_SRC), "-o", tmp], check=True,
                       capture_output=True, text=True, timeout=60)
        os.replace(tmp, out)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)
    for old in BUILD_DIR.glob(f"heartbeat_native-{sys.platform}-{platform.machine()}-*.so"):
        if old != out:
            try:
                old.unlink()
            except OSError:
                pass


def load():
    """ビルド済みのライブラリ（無ければビルドする）。使えなければ None（理由は `load_error()`）。"""
    global _lib, _tried, _error
    if _tried:
        return _lib
    _tried = True
    try:
        path = _lib_path()
        if not path.exists():
            _build(path)
        lib = ctypes.CDLL(str(path))
        P, I64, I = ctypes.c_void_p, ctypes.c_int64, ctypes.c_int
        lib.hb_new.argtypes = [I64, I64, I, I64, I64]
        lib.hb_new.restype = P
        lib.hb_open_line.argtypes = [P, I]
        lib.hb_open_line.restype = I
        lib.hb_start.argtypes = [P]
        lib.hb_start.restype = I
        for name in ("hb_kick", "hb_stop", "hb_free"):
            getattr(lib, name).argtypes = [P]
            getattr(lib, name).restype = None
        lib.hb_nstat.restype = I
        lib.hb_get_stats.argtypes = [P, ctypes.POINTER(I64)]
        lib.hb_get_stats.restype = None
        if lib.hb_nstat() != len(_FIELDS):
            raise OSError(f"統計の数が合わない（C {lib.hb_nstat()}・Python {len(_FIELDS)}）")
        _lib = lib
    except (OSError, subprocess.SubprocessError, AttributeError) as e:
        _error = (getattr(e, "stderr", "") or str(e)).strip()[:300]
        _lib = None
    return _lib


def load_error() -> str:
    return _error


class _Ready:
    """`threading.Event.wait` と同じ形で、C のスレッドが SCHED_FIFO を試し終えたかを待つ。"""

    def __init__(self, hb: "NativeHeartbeat") -> None:
        self._hb = hb

    def is_set(self) -> bool:
        return bool(self._hb._raw()["rt_ready"])

    def wait(self, timeout: float | None = None) -> bool:
        end = None if timeout is None else time.monotonic() + timeout
        while not self.is_set():
            if end is not None and time.monotonic() >= end:
                return False
            time.sleep(0.001)
        return True


class NativeHeartbeat:
    """C のスレッドで GPIO を叩くハートビート。形は `raspi.io.gpio.Heartbeat` と同じ。

    :param gpio: ピン番号。`None` なら GPIO を開かない（テスト用。内部の電位だけ切り替える）
    :param rt_priority: SCHED_FIFO の優先度。`None` なら試さない
    :raises OSError: ライブラリを使えない・GPIO を開けない
    """

    def __init__(self, gpio: int | None, *, hz: int = HEARTBEAT_HZ,
                 kick_timeout_s: float | None = KICK_TIMEOUT_S,
                 rt_priority: int | None = HB_RT_PRIORITY, lib=None) -> None:
        self._lib = lib or load()
        if self._lib is None:
            raise OSError(f"heartbeat_native を使えない: {load_error()}")
        self.hz = hz
        self.kick_timeout_s = kick_timeout_s
        self.rt_priority = rt_priority
        self.gpio = gpio
        half_ns = int(1e9 / (2 * hz))
        kick_ns = 0 if kick_timeout_s is None else int(kick_timeout_s * 1e9)
        self._last: dict[str, int] = {}
        self._h = self._lib.hb_new(half_ns, kick_ns, int(rt_priority or 0),
                                   HB_GAP_WARN_MS * 1_000_000, HB_GAP_ESTOP_MS * 1_000_000)
        if not self._h:
            raise OSError("hb_new に失敗（メモリ）")
        if gpio is not None:
            r = self._lib.hb_open_line(self._h, int(gpio))
            if r != 0:
                self._lib.hb_free(self._h)
                self._h = None
                raise OSError(-r, f"GPIO{gpio} を開けない（{os.strerror(-r)}）。gpio グループ・"
                                  "他のプロセスが同じピンを使っていないかを確認")
        self.rt_ready = _Ready(self)
        self._buf = (ctypes.c_int64 * len(_FIELDS))()

    # ── 状態 ──

    def _raw(self) -> dict[str, int]:
        if not self._h:
            # 止めた後は、止める直前の統計（終了時のログに出す）。走っていない印だけは倒す
            return {**self._last, "running": 0} if self._last else dict.fromkeys(_FIELDS, 0)
        self._lib.hb_get_stats(self._h, self._buf)
        return dict(zip(_FIELDS, self._buf))

    @property
    def stats(self) -> HeartbeatStats:
        r = self._raw()
        s = HeartbeatStats(edges=r["edges"], skipped=r["skipped"], stalls=r["stalls"],
                           max_late_ns=r["max_late_ns"],
                           late_hist={k: r[f] for k, f in zip(_HIST_KEYS, _FIELDS[9:15]) if r[f]},
                           max_gap_ns=r["max_gap_ns"], gaps_over_warn=r["gaps_warn"],
                           gaps_over_estop=r["gaps_estop"])
        return s

    @property
    def write_errors(self) -> int:
        return self._raw()["write_errors"]

    @property
    def alive(self) -> bool:
        """今この瞬間、波形が出ているか（スレッドが回っていて、止めておらず、書き込みも通っている）。"""
        r = self._raw()
        return bool(r["running"] and not r["stalled"] and not r["thread_done"]
                    and r["write_err_streak"] == 0)

    @property
    def rt(self) -> bool | None:
        r = self._raw()
        if not self.rt_priority or not r["rt_ready"] or r["rt_result"] < 0:
            return None
        return r["rt_result"] == 1

    @property
    def rt_error(self) -> str:
        r = self._raw()
        if r["rt_result"] != 0:
            return ""
        return (f"SCHED_FIFO にできない（{os.strerror(r['rt_errno'])}）。surge-io の LimitRTPRIO を確認"
                "（install_services.sh）")

    @property
    def level(self) -> bool:
        return bool(self._raw()["level"])

    # ── 操作 ──

    def kick(self) -> None:
        """メインループが生きていることを知らせる。**毎周呼ぶこと。**"""
        if self._h:
            self._lib.hb_kick(self._h)

    def start(self) -> None:
        if not self._h:
            raise OSError("止めた NativeHeartbeat は使い回せない")
        r = self._lib.hb_start(self._h)
        if r != 0:
            raise OSError(-r, f"ハートビートのスレッドを作れない（{os.strerror(-r)}）")

    def stop(self, join_timeout: float = 1.0) -> None:  # noqa: ARG002 — Heartbeat と同じ形
        """波形を止めてラインを手放す。**これは E-Stop を発動させる操作**。何度呼んでもよい。"""
        if self._h:
            self._lib.hb_stop(self._h)
            self._last = self._raw()
            self._lib.hb_free(self._h)
            self._h = None

    def __enter__(self) -> "NativeHeartbeat":
        self.start()
        return self

    def __exit__(self, *exc) -> None:
        self.stop()

    def __del__(self) -> None:
        try:
            self.stop()
        except Exception:  # noqa: BLE001 — 終了処理中はライブラリが先に消えていることがある
            pass
