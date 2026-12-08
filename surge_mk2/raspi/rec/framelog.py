"""生フレームログ `.sfl`（SURGE Frame Log）の記録と読み出し。

**何を記録するか** — UART を流れたフレームそのもの（送受信の両方）を、Pi の
CLOCK_MONOTONIC タイムスタンプ付きでそのまま並べる。デコードも解釈もしない。

**なぜデコードしないか** — デコード済みのきれいなメッセージには、CRC エラー・
SEQ 逆行・リンク断といった「異常の証拠」が残らない。デバッグで本当に欲しいのは
そこなので、記録は生のまま持ち、解釈は再生時に何度でもやり直せるようにする。
protocol.toml が変わっても、過去のログを新しいパーサで読み直せる。

**なぜ MCAP ではないか** — MCAP は Foxglove で開ける最終形として正しいが、
それはトピック（意味のあるメッセージ）の器であり、バスと msgspec 型が決まってから。
実時間で回る io_node には外部依存を持ち込まず、stdlib だけで書けるこの形式にして、
MCAP へは後段のエクスポータで変換する。

ファイル構造（すべてリトルエンディアン）::

    ┌ ヘッダ 32B ────────────────────────────────────────┐
    │ 0  8  magic  b"SURGEFL1"                            │
    │ 8  2  format_version u16                            │
    │ 10 2  header_size    u16                            │
    │ 12 8  t0_mono_ns     u64  記録開始 CLOCK_MONOTONIC  │
    │ 20 8  t0_unix_ns     u64  記録開始 CLOCK_REALTIME   │
    │ 28 4  reserved                                      │
    └─────────────────────────────────────────────────────┘
    ┌ レコード 14B + payload（以降これの繰り返し）────────┐
    │ 0  1  kind   u8   0=RX 1=TX 2=META 3=EVENT          │
    │ 1  1  ptype  u8   パケット TYPE（META/EVENT は 0）  │
    │ 2  1  seq    u8                                     │
    │ 3  1  flags  u8   予約                              │
    │ 4  8  t_ns   u64  Pi CLOCK_MONOTONIC（絶対値）      │
    │ 12 2  length u16                                    │
    │ 14 .. payload                                       │
    └─────────────────────────────────────────────────────┘

時刻を t0 からの相対ではなく **CLOCK_MONOTONIC の絶対値**で持つのは、
TELEMETRY 内の STM32 時刻や TimeSync の推定と突き合わせるときに変換を挟みたく
ないため。t0 はヘッダにあるので相対時刻はいつでも出せる。

記録中に電源が落ちても、**末尾が途中で切れているだけ**で前半は必ず読める
（追記のみ・インデックス無し）。Reader は尻切れを `truncated` として黙って許す。
電源断ではファイルの長さだけが伸びて中身が 0 のブロックが末尾に付くこともある。Reader は
レコードの頭を値域で検査し、外れたら `corrupt` を立ててそこで止める（0 のレコードの列として読まない）。

**既存のファイルは切り詰めない。** `FrameLogWriter` は排他的に作り（`"xb"`）、同じ名前が既に
あれば `_1`・`_2`… を付けた名前にする。ファイル名は秒単位なので、停止→開始を1秒以内にすると
同じ名前になり、書き終えていない旧スレッドのファイルを新しい記録が切り詰めていた。
"""

from __future__ import annotations

import json
import os
import struct
import threading
import time
from collections import deque
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path
from typing import Any, BinaryIO, NamedTuple

from ..core.cleanup import quiet_close

__all__ = [
    "MAGIC",
    "FORMAT_VERSION",
    "Kind",
    "LogRecord",
    "FileHeader",
    "FrameLogWriter",
    "AsyncFrameLog",
    "FrameLogReader",
    "default_log_path",
    "open_exclusive",
]

MAGIC = b"SURGEFL1"
FORMAT_VERSION = 1
HEADER_SIZE = 32
REC_HEADER_SIZE = 14

_S_HEADER = struct.Struct("<8sHHQQ4x")
_S_REC = struct.Struct("<BBBBQH")

#: 時刻ベースの flush が効かなくても、この件数で必ず書き出す
_FLUSH_MAX_RECORDS = 4096

#: RX/TX の payload の上限 [B]（`raspi/proto/protocol.toml` の `max_payload`。LEN が u8 なので変わらない）
_MAX_FRAME_PAYLOAD = 255

#: 同じ名前が既にあるとき、`_1` から何番まで試すか（使い切ったら `FileExistsError`）
_MAX_NAME_SUFFIX = 999


class Kind:
    RX = 0      #: STM32 → Pi。CRC 検証を通ったフレーム
    TX = 1      #: Pi → STM32
    META = 2    #: JSON。セッション情報（ファイル先頭に1個）
    EVENT = 3   #: JSON。リンク統計スナップショットなど時刻付きの出来事

    NAMES = {RX: "RX", TX: "TX", META: "META", EVENT: "EVENT"}


class FileHeader(NamedTuple):
    format_version: int
    header_size: int
    t0_mono_ns: int
    t0_unix_ns: int


class LogRecord(NamedTuple):
    kind: int
    t_ns: int          #: Pi CLOCK_MONOTONIC [ns]
    type: int          #: パケット TYPE（RX/TX のみ意味を持つ）
    seq: int
    payload: bytes

    @property
    def is_frame(self) -> bool:
        return self.kind in (Kind.RX, Kind.TX)

    def decode(self):
        """パケットの dataclass に変換する。フレームでない/未知の TYPE なら None。"""
        if not self.is_frame:
            return None
        from ..proto import packets
        cls = packets.BY_TYPE.get(self.type)
        return cls.decode(self.payload) if cls is not None else None

    def json(self) -> dict[str, Any]:
        """META/EVENT の中身。フレームなら空 dict。"""
        if self.is_frame or not self.payload:
            return {}
        return json.loads(self.payload.decode("utf-8"))


def default_log_path(directory: str | Path = "logs", prefix: str = "surge") -> Path:
    """`logs/surge_20260807_153012.sfl` のようなパスを作る（ディレクトリも作る）。

    ファイル名は**ローカル壁時計**にする。単調時刻はセッション間で比較できず、
    人間がログを探すときの手がかりにならないため。同じ名前が既にあれば `_1`・`_2`… を付ける
    （秒単位なので、停止→開始を1秒以内にすると重なる）。**ここで選ぶのは表示のための名前で、
    衝突を防ぐのは `FrameLogWriter` の排他的な作成**（ここと開く間に別の記録が作りうる）。
    """
    d = Path(directory)
    d.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime())
    p = d / f"{prefix}_{stamp}.sfl"
    for cand in _name_candidates(p):
        if not cand.exists():
            return cand
    return p


def _name_candidates(path: Path) -> Iterator[Path]:
    """`a.sfl`・`a_1.sfl`・`a_2.sfl`… の順。"""
    yield path
    for i in range(1, _MAX_NAME_SUFFIX + 1):
        yield path.with_name(f"{path.stem}_{i}{path.suffix}")


def open_exclusive(path: str | Path, **open_kwargs: Any) -> tuple[BinaryIO, Path]:
    """`path` を**新しく作って**書き込み用に開く。既にあれば `_1`・`_2`… を付けた名前で作る。

    `open(path, "wb")` は既存のファイルを切り詰める。記録の停止→開始が1秒以内だとファイル名
    （秒単位）が同じになり、まだ書いている旧スレッドのファイルを壊していた。`"xb"`（O_EXCL）なら
    作成と存在の確認が1回のシステムコールで、別のプロセス・スレッドと競っても上書きしない。

    :return: `(開いたファイル, 実際に作ったパス)`
    """
    last: FileExistsError | None = None
    for cand in _name_candidates(Path(path)):
        try:
            return open(cand, "xb", **open_kwargs), cand
        except FileExistsError as e:
            last = e
    assert last is not None
    raise last


# ── 記録 ────────────────────────────────────────────────────────────────

@dataclass(slots=True)
class _WriterStats:
    rx: int = 0
    tx: int = 0
    events: int = 0
    bytes_written: int = 0
    #: `self._f.write()`/`flush()` が OSError（ENOSPC 等）で失敗した回数。
    #: `raspi/core/jpeg.py` の `RingJpeg.errors` と同じ形
    write_errors: int = 0


class FrameLogWriter:
    """`.sfl` への追記。単一スレッドから呼ぶ前提（ロック無し）。

    io_node の実時間ループから叩かれるので、1レコードあたりの仕事は
    「struct.pack 1回 + BufferedWriter への write 2回」に抑えてある。
    書き込みごとの fsync はしない（コストが跳ね上がる）。代わりに一定間隔で flush する。
    **flush は OS のページキャッシュへ渡すだけ**なので、これで守れるのはプロセスが
    落ちた場合（失うのは `flush_interval_s` 秒ぶん）。電源が落ちた場合に備えるには
    `sync()`（flush + fsync）を数秒ごとに呼ぶ。io_node は `AsyncFrameLog` の専用スレッドで呼ぶ
    （fsync は SD 上で数十〜数百 ms 止まりうるので、実時間ループからは呼ばない）。

    ## SD が満杯になったとき（ENOSPC）

    `write_rx`/`write_tx`/`write_event` は**例外を投げない。** `self._f.write()`/
    `flush()` が `OSError`（`ENOSPC` 等）を投げたら `stats.write_errors` を
    数えて `last_write_error` に理由を残し、**以後そのファイルへは一切書かない**
    （`broken` が立つ）。件数と理由を数える形は `raspi/core/jpeg.py` の
    `RingJpeg`（`errors`/`last_error`）と同じ。例外を投げない設計にしたのは、
    `estop_test.py`/`arm_test.py` のように呼び出し側が例外を捕まえていない
    ツールでも、安全マージン試験の途中で落ちないようにするため。
    **途中で書くのをやめる**のは、レコード途中（ヘッダは書けたが payload が
    書けない等）で止まったファイルを、`Reader` が「末尾が切れているだけ」
    （`truncated`）として扱える形に保つため——書き続けると壊れたレコードの
    後に正常なレコードが続いてしまい、その保証が壊れる。

    :param path: 出力先。**既にあれば上書きせず** `_1`・`_2`… を付けた名前で作る
        （実際の名前は `self.path`。`open_exclusive` 参照）
    :param meta: 先頭 META に載せるセッション情報（ポート・ボーレート・fw_id など）
    :param flush_interval_s: OS へ書き出す間隔 [s]。0 で毎レコード flush
    :param buffer_size: BufferedWriter のバッファ [B]
    """

    def __init__(self, path: str | Path, meta: dict[str, Any] | None = None,
                 *, flush_interval_s: float = 1.0, buffer_size: int = 256 * 1024) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.stats = _WriterStats()
        self._flush_interval_ns = int(flush_interval_s * 1e9)
        self._next_flush_ns = 0
        self._since_flush = 0
        self._closed = False
        #: OSError で書き込み不能と判定したら立てる。以後 `_write` は無視する
        self._broken = False
        #: 直近の書き込み失敗の理由（`errors=N` だけでは分からないので文字列で残す）
        self.last_write_error: str = ""

        self.t0_mono_ns = time.monotonic_ns()
        self.t0_unix_ns = time.time_ns()

        self._f: BinaryIO
        self._f, self.path = open_exclusive(self.path, buffering=buffer_size)
        try:
            self._f.write(_S_HEADER.pack(MAGIC, FORMAT_VERSION, HEADER_SIZE,
                                         self.t0_mono_ns, self.t0_unix_ns))
            self.stats.bytes_written = HEADER_SIZE

            base = {
                "t0_unix_ns": self.t0_unix_ns,
                "t0_mono_ns": self.t0_mono_ns,
                "t0_local": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime()),
            }
            base.update(meta or {})
            self._write(Kind.META, self.t0_mono_ns, 0, 0,
                        json.dumps(base, ensure_ascii=False).encode("utf-8"))
            # **`_write` は以後 OSError を握り潰すが、ここ（起動直後）だけは別。**
            # 記録を始められないなら `FrameLogWriter(...)` 自体を失敗させて、
            # 呼び出し側（`io_node._set_log_active` 等）に「開始できない」を
            # 伝えたい。握り潰したままだと、空のファイルだけ残して
            # 「記録中のつもり」の状態が続いてしまう
            if self._broken:
                raise OSError(self.last_write_error)
        except Exception:
            # ここで失敗すると呼び出し側は `self` を持てない（`close()` を
            # 呼べない）ので、開いた fd はここで自分で閉じる
            self._f.close()
            raise

    # ── 書き込み ──

    def write_rx(self, t_ns: int, pkt_type: int, seq: int, payload: bytes) -> None:
        if self._write(Kind.RX, t_ns, pkt_type, seq, payload):
            self.stats.rx += 1

    def write_tx(self, t_ns: int, pkt_type: int, seq: int, payload: bytes) -> None:
        if self._write(Kind.TX, t_ns, pkt_type, seq, payload):
            self.stats.tx += 1

    def write_event(self, t_ns: int, name: str, data: dict[str, Any] | None = None) -> None:
        """時刻付きの出来事を JSON で残す。

        リンク統計・ハンドシェイク結果・モード遷移など、フレームには現れないが
        後で「なぜそうなったか」を辿るのに要る情報を入れる。
        """
        body = {"name": name}
        if data:
            body.update(data)
        if self._write(Kind.EVENT, t_ns, 0, 0,
                       json.dumps(body, ensure_ascii=False, default=str).encode("utf-8")):
            self.stats.events += 1

    def _write(self, kind: int, t_ns: int, ptype: int, seq: int, payload: bytes) -> bool:
        """1レコード書く。**`OSError` は投げない**（クラス docstring 参照）。

        :return: 実際に書けたら True。`ValueError`（クローズ済み・payload超過）は
            投げる——これらは設計上の間違いであって、ディスクの都合
            ではないため
        """
        if self._closed:
            raise ValueError("クローズ済みの FrameLogWriter に書き込もうとしました")
        if self._broken:
            self.stats.write_errors += 1
            return False
        n = len(payload)
        if n > 0xFFFF:
            raise ValueError(f"payload が長すぎます: {n}")
        try:
            self._f.write(_S_REC.pack(kind, ptype & 0xFF, seq & 0xFF, 0, t_ns, n))
            if n:
                self._f.write(payload)
        except OSError as e:
            self._mark_broken(e)
            return False
        self.stats.bytes_written += REC_HEADER_SIZE + n

        # flush の判定は呼び出し側の t_ns に乗る（時刻取得を増やさないため）。
        # ただし t_ns が単調でない・想定外に小さいと永久に flush されなくなるので、
        # レコード数の歯止めを併置する。記録が黙って失われるより安い。
        self._since_flush += 1
        if (self._flush_interval_ns <= 0 or t_ns >= self._next_flush_ns
                or self._since_flush >= _FLUSH_MAX_RECORDS):
            try:
                self._f.flush()
            except OSError as e:
                # レコード本体は（バッファ上は）書けているが、以後この事実を
                # 信用しない。`_broken` にして先へ進ませない
                self._mark_broken(e)
                return True
            self._next_flush_ns = t_ns + self._flush_interval_ns
            self._since_flush = 0
        return True

    def _mark_broken(self, e: OSError) -> None:
        self._broken = True
        self.stats.write_errors += 1
        self.last_write_error = f"{type(e).__name__}: {e}"

    @property
    def broken(self) -> bool:
        """`True` なら以後このファイルには何も書けない（ENOSPC 等で確定済み）。"""
        return self._broken

    # ── 後始末 ──

    def flush(self) -> None:
        if self._closed or self._broken:
            return
        try:
            self._f.flush()
        except OSError as e:
            self._mark_broken(e)

    def sync(self) -> None:
        """flush して fsync する（電源断でも、ここまでは残る）。**ブロックしうる**ので実時間ループからは呼ばない。"""
        if self._closed or self._broken:
            return
        try:
            self._f.flush()
            os.fsync(self._f.fileno())
        except OSError as e:
            self._mark_broken(e)

    def close(self) -> None:
        """終了イベントを書いてから閉じる。

        正常終了したログには必ず `close` イベントが入るので、
        読む側は「途中で電源が落ちたログ」かどうかを判定できる
        （`_broken` 済みなら `write_event`/`flush` は静かに何もしない）。
        """
        if self._closed:
            return
        try:
            self.write_event(time.monotonic_ns(), "close", {
                "rx": self.stats.rx,
                "tx": self.stats.tx,
                "events": self.stats.events,
                "duration_s": round((time.monotonic_ns() - self.t0_mono_ns) / 1e9, 3),
            })
            if not self._broken:
                try:
                    self._f.flush()
                    os.fsync(self._f.fileno())
                except OSError as e:
                    self._mark_broken(e)
        finally:
            self._closed = True
            self._f.close()

    def __enter__(self) -> "FrameLogWriter":
        return self

    def __exit__(self, *exc) -> None:
        self.close()


class AsyncFrameLog:
    """`FrameLogWriter` を専用スレッドへ載せた記録。実時間ループ（io_node）用。

    SD が詰まっても（open・write・flush・fsync・close はどれも数十〜数百 ms 止まりうる）呼び出し側は
    止まらない: `write_*` はキューへ積むだけ。**`FrameLogWriter` に触るのはこの専用スレッドだけ**
    （単一スレッド前提を崩さない）。キューが `queue_max` 件を超えたら**古いものから捨てて**
    `dropped` に数える（記録より走行を優先する）。専用スレッドは `sync_interval_s` ごとに fsync する
    （電源断で失うのを数秒に抑える）。

    ファイルを開くのもスレッドの中。開けなかったら `open_error` に理由が入る（以後の書き込みは捨てる）。
    同じ名前が既にあれば `FrameLogWriter` が `_1` 等を付けた名前で作り、開いた後の `path` はそれを指す。
    `close()` は残りを書き切って終了イベントを書くようスレッドに頼む。`wait_s` までは待つ（既定は待たない）。
    **待たずに次の記録を始めてよい**: 旧スレッドは自分のファイルを書き切ってから閉じ、新しい記録は
    排他的に作った別のファイルに書く（同じファイルを2本のスレッドが書くことは無い）。

    捨てた件数は、専用スレッドが追いついた（キューが空になった）時点で EVENT `dropped`
    （`n`=前回からの件数・`total`=累計）として書く。後から読んだときに「その区間が欠けている」と分かるように。
    """

    def __init__(self, path: str | Path, meta: dict[str, Any] | None = None, *,
                 queue_max: int = 50_000, sync_interval_s: float = 3.0,
                 **writer_kwargs: Any) -> None:
        self.path = Path(path)
        self.dropped = 0
        self.open_error = ""
        self._q: deque = deque()
        self._queue_max = queue_max
        self._sync_interval_s = sync_interval_s
        self._meta = meta
        self._kwargs = writer_kwargs
        self._writer: FrameLogWriter | None = None
        self._stats0 = _WriterStats()
        self._closing = False
        self._wake = threading.Event()
        self._thread = threading.Thread(target=self._run, name="sfl-writer", daemon=True)
        self._thread.start()

    # ── 呼び出し側（任意のスレッドから、ブロックしない）──

    def _push(self, item: tuple) -> None:
        if self._closing:
            raise ValueError("クローズ済みの AsyncFrameLog に書き込もうとしました")
        if len(self._q) >= self._queue_max:
            try:
                self._q.popleft()
                self.dropped += 1
            except IndexError:
                pass
        self._q.append(item)

    def write_rx(self, t_ns: int, pkt_type: int, seq: int, payload: bytes) -> None:
        self._push((Kind.RX, t_ns, pkt_type, seq, payload))

    def write_tx(self, t_ns: int, pkt_type: int, seq: int, payload: bytes) -> None:
        self._push((Kind.TX, t_ns, pkt_type, seq, payload))

    def write_event(self, t_ns: int, name: str, data: dict[str, Any] | None = None) -> None:
        self._push((Kind.EVENT, t_ns, name, data, None))

    @property
    def stats(self) -> _WriterStats:
        w = self._writer
        return w.stats if w is not None else self._stats0

    @property
    def last_write_error(self) -> str:
        w = self._writer
        return self.open_error or (w.last_write_error if w is not None else "")

    @property
    def broken(self) -> bool:
        w = self._writer
        return bool(self.open_error) or (w is not None and w.broken)

    def close(self, wait_s: float = 0.0) -> None:
        """閉じるよう頼む。残りを書き切って終了イベントと fsync を済ませるのはスレッド。"""
        self._closing = True
        self._wake.set()
        if wait_s > 0:
            self._thread.join(wait_s)

    def join(self, timeout: float | None = None) -> None:
        self._thread.join(timeout)

    # ── 専用スレッド ──

    def _run(self) -> None:
        try:
            w = FrameLogWriter(self.path, meta=self._meta, **self._kwargs)
        except Exception as e:
            self.open_error = f"{type(e).__name__}: {e}"
            self._q.clear()
            return
        self._writer = w
        self.path = w.path
        next_sync = time.monotonic() + self._sync_interval_s
        dirty = False
        reported_drops = 0
        try:
            while True:
                closing = self._closing
                n = 0
                while n < 2000:
                    try:
                        kind, t_ns, a, b, c = self._q.popleft()
                    except IndexError:
                        break
                    try:
                        if kind == Kind.RX:
                            w.write_rx(t_ns, a, b, c)
                        elif kind == Kind.TX:
                            w.write_tx(t_ns, a, b, c)
                        else:
                            w.write_event(t_ns, a, b)
                    except Exception:
                        w.stats.write_errors += 1
                    dirty = True
                    n += 1
                if not self._q and self.dropped > reported_drops:
                    # 追いついた。捨てた件数を記録に残す（`dropped` は呼び出し側のスレッドが増やすので、
                    # 読んだ値を1回だけ使う）
                    total = self.dropped
                    try:
                        w.write_event(time.monotonic_ns(), "dropped",
                                      {"n": total - reported_drops, "total": total})
                    except Exception:
                        w.stats.write_errors += 1
                    reported_drops = total
                    dirty = True
                if closing and not self._q:
                    break
                if dirty and time.monotonic() >= next_sync:
                    w.sync()
                    dirty = False
                    next_sync = time.monotonic() + self._sync_interval_s
                if n < 2000:
                    self._wake.wait(0.02)
                    self._wake.clear()
        finally:
            with quiet_close("framelog の書き出し先"):
                w.close()


# ── 読み出し ────────────────────────────────────────────────────────────

def _check_head(kind: int, ptype: int, seq: int, flags: int, t_ns: int, n: int) -> str | None:
    """レコードの頭が `FrameLogWriter` の書く値域に入っているか。外れていれば理由。

    format v1 にはレコード単位の同期マーカも CRC も無いので、書く側が必ず守る値だけを見る。
    電源断で末尾に付く 0 のブロックは `t_ns=0`（CLOCK_MONOTONIC は起動から数え、0 にならない）で
    弾ける。ごみのバイト列は `kind`・`flags`（予約・常に 0）・長さのどれかでほぼ弾ける。
    """
    if kind not in Kind.NAMES:
        return f"kind={kind} が未知"
    if flags != 0:
        return f"flags={flags:#x} が 0 でない（予約）"
    if t_ns <= 0:
        return f"t_ns={t_ns} が正でない"
    if kind in (Kind.RX, Kind.TX):
        if n > _MAX_FRAME_PAYLOAD:
            return f"フレームの長さ {n} が上限 {_MAX_FRAME_PAYLOAD} を超える"
    elif ptype or seq:
        return f"META/EVENT の ptype={ptype}・seq={seq} が 0 でない"
    elif n < 2:
        return f"META/EVENT の長さ {n} が JSON として短すぎる"
    return None


class FrameLogReader:
    """`.sfl` の逐次読み出し。

    全レコードをメモリに載せない（長時間ログは数百 MB になりうる）。
    複数回まわしたいときは `list(reader)` するか、開き直すこと。

    :ivar header: ファイルヘッダ
    :ivar meta: 先頭 META の中身（無ければ空 dict）
    :ivar truncated: 末尾が途中で切れていた場合 True（イテレート後に確定）
    :ivar corrupt: レコードの頭が値域の外だった場合 True（イテレート後に確定）。そこで読むのを
        やめる（それより後はレコードの境界が分からない）。電源断で末尾に付いた 0 のブロックなど
    :ivar corrupt_reason: `corrupt` の理由と位置（人に見せる）
    """

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self._f: BinaryIO = open(self.path, "rb", buffering=256 * 1024)
        self.truncated = False
        self.corrupt = False
        self.corrupt_reason = ""

        raw = self._f.read(HEADER_SIZE)
        if len(raw) < HEADER_SIZE:
            self._f.close()
            raise ValueError(f"{self.path}: ヘッダが読めません（{len(raw)}B）")
        magic, ver, hdr_len, t0_mono, t0_unix = _S_HEADER.unpack(raw)
        if magic != MAGIC:
            self._f.close()
            raise ValueError(f"{self.path}: .sfl ファイルではありません (magic={magic!r})")
        if ver > FORMAT_VERSION:
            self._f.close()
            raise ValueError(f"{self.path}: 未対応のフォーマット版 {ver} > {FORMAT_VERSION}")
        # 将来ヘッダが伸びたときのために宣言長ぶん読み飛ばす（前方互換）
        if hdr_len > HEADER_SIZE:
            self._f.read(hdr_len - HEADER_SIZE)
        self.header = FileHeader(ver, hdr_len, t0_mono, t0_unix)

        self.meta: dict[str, Any] = {}
        self._peeked: LogRecord | None = None
        first = self._read_one()
        if first is None:
            pass
        elif first.kind == Kind.META:
            self.meta = first.json()
        else:
            self._peeked = first   # META 無しのログも読めるようにしておく

    # ── イテレーション ──

    def __iter__(self) -> Iterator[LogRecord]:
        if self._peeked is not None:
            rec, self._peeked = self._peeked, None
            yield rec
        while True:
            rec = self._read_one()
            if rec is None:
                return
            yield rec

    def _read_one(self) -> LogRecord | None:
        if self.corrupt:
            return None
        pos = self._f.tell()
        raw = self._f.read(REC_HEADER_SIZE)
        if len(raw) < REC_HEADER_SIZE:
            self.truncated = len(raw) > 0
            return None
        kind, ptype, seq, flags, t_ns, n = _S_REC.unpack(raw)
        # 見るのはレコードの頭（区切り）だけ。中身の解釈（壊れた JSON・長さの合わないフレーム）は
        # 区切りが保たれているので、読む側がそのレコードだけ飛ばせばよい（`replay_node` の `bad_records`）
        bad = _check_head(kind, ptype, seq, flags, t_ns, n)
        if bad is not None:
            self.corrupt = True
            self.corrupt_reason = f"オフセット {pos}: {bad}"
            return None
        payload = self._f.read(n) if n else b""
        if len(payload) < n:
            self.truncated = True
            return None
        return LogRecord(kind, t_ns, ptype, seq, payload)

    # ── 便利メソッド ──

    def rel_s(self, t_ns: int) -> float:
        """記録開始からの経過秒。"""
        return (t_ns - self.header.t0_mono_ns) / 1e9

    def frames(self, kind: int | None = None) -> Iterator[LogRecord]:
        """RX/TX フレームだけを流す。kind を渡せば片方向だけ。"""
        for rec in self:
            if rec.is_frame and (kind is None or rec.kind == kind):
                yield rec

    def close(self) -> None:
        self._f.close()

    def __enter__(self) -> "FrameLogReader":
        return self

    def __exit__(self, *exc) -> None:
        self.close()
