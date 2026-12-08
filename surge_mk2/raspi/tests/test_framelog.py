"""生フレームログ `.sfl` の単体テスト（ハードウェア不要）。

    python3 -m unittest discover -s raspi/tests -t .
"""

from __future__ import annotations

import json
import struct
import tempfile
import unittest
from pathlib import Path
from unittest import mock


from raspi.proto import packets
from raspi.rec.framelog import (
    HEADER_SIZE,
    MAGIC,
    REC_HEADER_SIZE,
    AsyncFrameLog,
    FrameLogReader,
    FrameLogWriter,
    Kind,
    default_log_path,
)


class TempDirCase(unittest.TestCase):
    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.tmp = Path(self._td.name)

    def tearDown(self):
        self._td.cleanup()


class TestRoundTrip(TempDirCase):
    def test_frames_round_trip(self):
        p = self.tmp / "a.sfl"
        with FrameLogWriter(p) as w:
            w.write_rx(1_000, packets.Telemetry.TYPE, 7, b"\x01\x02")
            w.write_tx(2_000, packets.Ping.TYPE, 8, b"\x03")
            w.write_event(3_000, "hello", {"x": 1})

        with FrameLogReader(p) as r:
            recs = list(r)
            self.assertFalse(r.truncated)

        # META は Reader が吸い上げるのでレコード列には出てこない
        self.assertEqual([rec.kind for rec in recs[:3]],
                         [Kind.RX, Kind.TX, Kind.EVENT])
        self.assertEqual(recs[0][1:], (1_000, packets.Telemetry.TYPE, 7, b"\x01\x02"))
        self.assertEqual(recs[1][1:], (2_000, packets.Ping.TYPE, 8, b"\x03"))
        self.assertEqual(recs[2].json(), {"name": "hello", "x": 1})

    def test_close_event_is_last(self):
        p = self.tmp / "a.sfl"
        with FrameLogWriter(p) as w:
            w.write_rx(1, packets.Telemetry.TYPE, 0, b"")
        with FrameLogReader(p) as r:
            last = list(r)[-1]
        body = last.json()
        self.assertEqual(body["name"], "close")
        self.assertEqual(body["rx"], 1)

    def test_meta_round_trip(self):
        p = self.tmp / "a.sfl"
        with FrameLogWriter(p, meta={"port": "/dev/serial0", "baud": 250_000}) as w:
            w.write_rx(1, packets.Telemetry.TYPE, 0, b"")
        with FrameLogReader(p) as r:
            self.assertEqual(r.meta["port"], "/dev/serial0")
            self.assertEqual(r.meta["baud"], 250_000)
            # 記録開始時刻は Writer が必ず入れる
            self.assertIn("t0_unix_ns", r.meta)
            self.assertEqual(r.header.t0_mono_ns, r.meta["t0_mono_ns"])

    def test_decode_gives_packet(self):
        p = self.tmp / "a.sfl"
        t = packets.Telemetry(t_us=123456, speed=1500, flags=0x04)
        with FrameLogWriter(p) as w:
            w.write_rx(10, t.TYPE, 3, t.encode())
        with FrameLogReader(p) as r:
            rec = next(iter(r))
        got = rec.decode()
        self.assertIsInstance(got, packets.Telemetry)
        self.assertEqual((got.t_us, got.speed, got.flags), (123456, 1500, 0x04))

    def test_unknown_type_decodes_to_none(self):
        p = self.tmp / "a.sfl"
        with FrameLogWriter(p) as w:
            w.write_rx(10, 0x7F, 0, b"\xff")
        with FrameLogReader(p) as r:
            self.assertIsNone(next(iter(r)).decode())

    def test_rel_s(self):
        p = self.tmp / "a.sfl"
        with FrameLogWriter(p) as w:
            t0 = w.t0_mono_ns
            w.write_rx(t0 + 1_500_000_000, packets.Telemetry.TYPE, 0, b"")
        with FrameLogReader(p) as r:
            rec = next(iter(r))
            self.assertAlmostEqual(r.rel_s(rec.t_ns), 1.5, places=6)

    def test_frames_filter_skips_events(self):
        p = self.tmp / "a.sfl"
        with FrameLogWriter(p) as w:
            w.write_rx(1, packets.Telemetry.TYPE, 0, b"")
            w.write_event(2, "noise")
            w.write_tx(3, packets.Ping.TYPE, 1, b"")
        with FrameLogReader(p) as r:
            self.assertEqual([f.kind for f in r.frames()], [Kind.RX, Kind.TX])
        with FrameLogReader(p) as r:
            self.assertEqual([f.seq for f in r.frames(Kind.TX)], [1])

    def test_order_and_count_preserved(self):
        p = self.tmp / "a.sfl"
        n = 5000
        with FrameLogWriter(p, flush_interval_s=0.0) as w:
            for i in range(n):
                w.write_rx(1000 + i, packets.Telemetry.TYPE, i & 0xFF, bytes([i & 0xFF]))
        with FrameLogReader(p) as r:
            frames = list(r.frames(Kind.RX))
        self.assertEqual(len(frames), n)
        self.assertEqual([f.t_ns for f in frames], list(range(1000, 1000 + n)))


class TestRobustness(TempDirCase):
    def _write_sample(self, p: Path, n: int = 20) -> None:
        with FrameLogWriter(p) as w:
            for i in range(n):
                w.write_rx(1000 + i, packets.Telemetry.TYPE, i, bytes([i]) * 4)

    def test_truncated_tail_is_tolerated(self):
        """記録中に電源が落ちたログでも、切れる前までは読めること。"""
        p = self.tmp / "a.sfl"
        self._write_sample(p, 20)
        data = p.read_bytes()
        # 途中のレコードの真ん中で切る
        cut = HEADER_SIZE + 200
        p.write_bytes(data[:cut])

        with FrameLogReader(p) as r:
            recs = list(r)
        self.assertTrue(r.truncated)
        self.assertGreater(len(recs), 0)
        self.assertTrue(all(rec.kind == Kind.RX for rec in recs))

    def test_truncated_mid_payload(self):
        p = self.tmp / "a.sfl"
        with FrameLogWriter(p) as w:
            w.write_rx(1, packets.Telemetry.TYPE, 0, b"\x01\x02\x03\x04")
            w.write_rx(2, packets.Telemetry.TYPE, 1, b"\x05\x06\x07\x08")
            cut = w.stats.bytes_written - 2      # 2件目の payload の途中
        p.write_bytes(p.read_bytes()[:cut])
        with FrameLogReader(p) as r:
            recs = list(r)
        self.assertTrue(r.truncated)
        self.assertEqual(len(recs), 1)

    def test_empty_after_header(self):
        p = self.tmp / "a.sfl"
        self._write_sample(p, 3)
        p.write_bytes(p.read_bytes()[:HEADER_SIZE])
        with FrameLogReader(p) as r:
            self.assertEqual(list(r), [])
            self.assertFalse(r.truncated)   # ちょうどヘッダまでなら欠損ではない
            self.assertEqual(r.meta, {})

    def test_bad_magic_rejected(self):
        p = self.tmp / "bad.sfl"
        p.write_bytes(b"NOTASFL!" + bytes(HEADER_SIZE - 8))
        with self.assertRaises(ValueError):
            FrameLogReader(p)

    def test_short_file_rejected(self):
        p = self.tmp / "short.sfl"
        p.write_bytes(MAGIC)
        with self.assertRaises(ValueError):
            FrameLogReader(p)

    def test_future_version_rejected(self):
        p = self.tmp / "fut.sfl"
        p.write_bytes(struct.pack("<8sHHQQ4x", MAGIC, 99, HEADER_SIZE, 0, 0))
        with self.assertRaisesRegex(ValueError, "未対応"):
            FrameLogReader(p)

    def test_longer_header_is_skipped(self):
        """ヘッダが将来伸びても、宣言長ぶん読み飛ばして本文に入れること。"""
        p = self.tmp / "big.sfl"
        hdr_len = HEADER_SIZE + 8
        body = struct.pack("<BBBBQH", Kind.RX, packets.Telemetry.TYPE, 5, 0, 777, 1) + b"\xab"
        p.write_bytes(struct.pack("<8sHHQQ4x", MAGIC, 1, hdr_len, 0, 0)
                      + bytes(8) + body)
        with FrameLogReader(p) as r:
            rec = next(iter(r))
        self.assertEqual((rec.t_ns, rec.seq, rec.payload), (777, 5, b"\xab"))

    def test_log_without_meta_still_readable(self):
        """先頭が META でないログでも1件目を落とさないこと。"""
        p = self.tmp / "nometa.sfl"
        body = struct.pack("<BBBBQH", Kind.RX, packets.Telemetry.TYPE, 9, 0, 42, 0)
        p.write_bytes(struct.pack("<8sHHQQ4x", MAGIC, 1, HEADER_SIZE, 0, 0) + body)
        with FrameLogReader(p) as r:
            self.assertEqual(r.meta, {})
            recs = list(r)
        self.assertEqual(len(recs), 1)
        self.assertEqual(recs[0].seq, 9)

    def test_write_after_close_raises(self):
        p = self.tmp / "a.sfl"
        w = FrameLogWriter(p)
        w.close()
        with self.assertRaises(ValueError):
            w.write_rx(1, packets.Telemetry.TYPE, 0, b"")

    def test_close_is_idempotent(self):
        p = self.tmp / "a.sfl"
        w = FrameLogWriter(p)
        w.close()
        w.close()
        with FrameLogReader(p) as r:
            names = [rec.json().get("name") for rec in r if rec.kind == Kind.EVENT]
        self.assertEqual(names, ["close"])

    def test_oversized_payload_rejected(self):
        p = self.tmp / "a.sfl"
        with FrameLogWriter(p) as w:
            with self.assertRaises(ValueError):
                w.write_rx(1, packets.Telemetry.TYPE, 0, bytes(0x10000))


class TestWriterDetails(TempDirCase):
    def test_bytes_written_matches_file_size(self):
        p = self.tmp / "a.sfl"
        w = FrameLogWriter(p)
        for i in range(50):
            w.write_rx(i, packets.Telemetry.TYPE, i & 0xFF, bytes(66))
        w.close()
        self.assertEqual(w.stats.bytes_written, p.stat().st_size)

    def test_record_size_is_header_plus_payload(self):
        p = self.tmp / "a.sfl"
        w = FrameLogWriter(p)
        before = w.stats.bytes_written
        w.write_rx(1, packets.Telemetry.TYPE, 0, bytes(66))
        self.assertEqual(w.stats.bytes_written - before, REC_HEADER_SIZE + 66)
        w.close()

    def test_flush_makes_data_readable_while_open(self):
        """記録中のログを別プロセスから覗けること（走行中の確認に使う）。"""
        p = self.tmp / "a.sfl"
        w = FrameLogWriter(p, flush_interval_s=0.0)
        w.write_rx(1, packets.Telemetry.TYPE, 0, b"\x01")
        with FrameLogReader(p) as r:
            recs = list(r)
        self.assertEqual(len(recs), 1)
        w.close()

    def test_event_serializes_unknown_objects(self):
        """JSON にできない値が来てもログ側で落ちないこと。"""
        p = self.tmp / "a.sfl"
        with FrameLogWriter(p) as w:
            w.write_event(1, "odd", {"path": Path("/dev/serial0")})
        with FrameLogReader(p) as r:
            body = next(iter(r)).json()
        self.assertEqual(body["path"], "/dev/serial0")

    def test_default_log_path(self):
        d = self.tmp / "logs"
        p = default_log_path(d)
        self.assertTrue(d.is_dir())
        self.assertEqual(p.suffix, ".sfl")
        self.assertTrue(p.name.startswith("surge_"))

    def test_parent_dir_created(self):
        p = self.tmp / "deep" / "nested" / "a.sfl"
        FrameLogWriter(p).close()
        self.assertTrue(p.exists())

    def test_init_failure_closes_the_fd(self):
        """★ C2: `__init__` 中のヘッダ/META書き込みが例外を投げても、
        開いた fd をリークしないこと（`_write` を失敗させて再現）。"""
        from unittest import mock

        p = self.tmp / "a.sfl"
        real_open = open
        opened: list = []

        def spying_open(*a, **k):
            f = real_open(*a, **k)
            opened.append(f)
            return f

        with mock.patch("builtins.open", side_effect=spying_open), \
             mock.patch.object(FrameLogWriter, "_write",
                               side_effect=RuntimeError("boom")):
            with self.assertRaises(RuntimeError):
                FrameLogWriter(p)
        self.assertEqual(len(opened), 1)
        self.assertTrue(opened[0].closed, "例外後もfdが開いたまま")


class TestEnospc(TempDirCase):
    """`self._f.write()`/`flush()` が OSError（ENOSPC 等）を投げたときの挙動。

    `open()` した実ファイルの `write`/`flush` を直接 monkeypatch して、
    ディスクが満杯になった状況を再現する（ハードウェア・実ディスクは不要）。
    """

    def _writer_with_broken_file(self, p: Path, **kw) -> FrameLogWriter:
        w = FrameLogWriter(p, **kw)
        w._f.write = mock.Mock(side_effect=OSError(28, "No space left on device"))
        return w

    def test_write_rx_does_not_raise_and_counts_the_error(self):
        p = self.tmp / "a.sfl"
        w = self._writer_with_broken_file(p)
        w.write_rx(1, packets.Telemetry.TYPE, 0, b"\x01")   # 例外を投げない
        self.assertEqual(w.stats.write_errors, 1)
        self.assertIn("OSError", w.last_write_error)
        self.assertTrue(w.broken)
        # 失敗した分は rx にカウントしない（実際には書けていないので）
        self.assertEqual(w.stats.rx, 0)
        w._f.write = mock.Mock()   # close() が実ファイルへ触れないように戻す
        w._closed = True           # close() を素通りさせる（後始末はテスト対象外）

    def test_write_tx_and_write_event_also_swallow_oserror(self):
        p = self.tmp / "a.sfl"
        w = self._writer_with_broken_file(p)
        w.write_tx(1, packets.Ping.TYPE, 0, b"")
        w.write_event(2, "x")
        self.assertEqual(w.stats.tx, 0)
        self.assertEqual(w.stats.events, 0)
        self.assertGreaterEqual(w.stats.write_errors, 2)
        w._closed = True

    def test_once_broken_further_writes_are_skipped_without_touching_the_file(self):
        """壊れた後は `self._f.write` をもう呼ばない（無駄な syscall を重ねない）。"""
        p = self.tmp / "a.sfl"
        w = self._writer_with_broken_file(p)
        w.write_rx(1, packets.Telemetry.TYPE, 0, b"\x01")
        calls_after_break = w._f.write.call_count
        for i in range(10):
            w.write_rx(2 + i, packets.Telemetry.TYPE, 0, b"\x01")
        self.assertEqual(w._f.write.call_count, calls_after_break)   # 増えていない
        self.assertEqual(w.stats.write_errors, 11)
        w._closed = True

    def test_flush_failure_marks_broken_without_raising(self):
        p = self.tmp / "a.sfl"
        with FrameLogWriter(p, flush_interval_s=0.0) as w:
            w._f.flush = mock.Mock(side_effect=OSError(28, "No space left on device"))
            w.write_rx(1, packets.Telemetry.TYPE, 0, b"\x01")   # flush が毎回走る設定
            self.assertTrue(w.broken)
            self.assertEqual(w.stats.write_errors, 1)
            w._f.flush = mock.Mock()   # __exit__/close() の後始末を安全にする

    def test_close_does_not_raise_when_broken(self):
        """`close()` は `_broken` 後も例外を投げない（後始末が主目的の場面）。"""
        p = self.tmp / "a.sfl"
        w = self._writer_with_broken_file(p)
        w.write_rx(1, packets.Telemetry.TYPE, 0, b"\x01")
        self.assertTrue(w.broken)
        w._f.write = mock.Mock()
        w._f.flush = mock.Mock()
        w.close()   # 例外を投げないこと自体が検証

    def test_public_flush_after_broken_is_a_noop(self):
        p = self.tmp / "a.sfl"
        w = self._writer_with_broken_file(p)
        w.write_rx(1, packets.Telemetry.TYPE, 0, b"\x01")
        self.assertTrue(w.broken)
        real_flush = w._f.flush
        w._f.flush = mock.Mock()
        w.flush()
        w._f.flush.assert_not_called()
        w._f.flush = real_flush
        w._f.write = mock.Mock()
        w._closed = True

    def test_init_still_raises_when_the_header_write_fails(self):
        """記録開始そのものが失敗する場合は、これまでどおり例外で伝える
        （呼び出し側の `io_node._set_log_active` が『開始できない』を出す前提）。"""
        p = self.tmp / "a.sfl"
        real_open = open

        def spying_open(*a, **k):
            f = real_open(*a, **k)
            f.write = mock.Mock(side_effect=OSError(28, "No space left on device"))
            return f

        with mock.patch("builtins.open", side_effect=spying_open):
            with self.assertRaises(OSError):
                FrameLogWriter(p)

    def test_init_still_raises_when_only_the_meta_write_fails(self):
        """★ ヘッダは書けたが META（`_write` 経由）だけが失敗するケース。

        `_write` は通常 OSError を握り潰すが、**起動時だけは例外に昇格させる**
        （`FrameLogWriter.__init__` の `if self._broken: raise` 参照）。
        これが無いと、META すら書けていないのに『記録開始できた』ことになる。
        """
        p = self.tmp / "a.sfl"
        real_open = open
        call_n = 0

        def flaky_write(data):
            nonlocal call_n
            call_n += 1
            if call_n == 1:      # 1回目＝ヘッダは成功させる
                return len(data)
            raise OSError(28, "No space left on device")   # 2回目＝META で失敗

        def spying_open(*a, **k):
            f = real_open(*a, **k)
            f.write = flaky_write
            return f

        with mock.patch("builtins.open", side_effect=spying_open):
            with self.assertRaises(OSError):
                FrameLogWriter(p)


class TestJsonEncoding(TempDirCase):
    def test_japanese_not_escaped(self):
        p = self.tmp / "a.sfl"
        with FrameLogWriter(p, meta={"note": "ベンチ試験"}):
            pass
        raw = p.read_bytes()
        self.assertIn("ベンチ試験".encode("utf-8"), raw)
        with FrameLogReader(p) as r:
            self.assertEqual(r.meta["note"], "ベンチ試験")

    def test_meta_is_valid_json_record(self):
        p = self.tmp / "a.sfl"
        FrameLogWriter(p, meta={"k": "v"}).close()
        raw = p.read_bytes()
        kind, _, _, _, _, n = struct.unpack("<BBBBQH", raw[HEADER_SIZE:HEADER_SIZE + REC_HEADER_SIZE])
        self.assertEqual(kind, Kind.META)
        body = json.loads(raw[HEADER_SIZE + REC_HEADER_SIZE:
                              HEADER_SIZE + REC_HEADER_SIZE + n])
        self.assertEqual(body["k"], "v")


class TestAsyncFrameLog(TempDirCase):
    """専用スレッドに載せた記録。呼び出し側は SD に触れない。"""

    def test_round_trip_and_close_event(self):
        path = self.tmp / "a.sfl"
        log = AsyncFrameLog(path, meta={"node": "t"})
        log.write_rx(10, 0x01, 1, b"abc")
        log.write_tx(20, 0x02, 2, b"")
        log.write_event(30, "hello", {"k": 1})
        log.close(wait_s=5.0)
        with FrameLogReader(path) as r:
            recs = list(r)
            self.assertEqual(r.meta["node"], "t")
        kinds = [x.kind for x in recs if x.kind != Kind.META]
        self.assertEqual(kinds[:3], [Kind.RX, Kind.TX, Kind.EVENT])
        self.assertEqual(recs[-1].json()["name"], "close")
        self.assertEqual(log.stats.rx, 1)

    def test_write_does_not_block_while_the_file_io_is_stuck(self):
        """open が詰まっても write_* は即返る。キューが溢れたら古い方から捨てて数える。"""
        import threading
        gate = threading.Event()
        orig = FrameLogWriter.__init__

        def slow_init(self_, *a, **kw):
            gate.wait(5.0)
            orig(self_, *a, **kw)

        with mock.patch.object(FrameLogWriter, "__init__", slow_init):
            log = AsyncFrameLog(self.tmp / "b.sfl", queue_max=10)
            for i in range(100):
                log.write_tx(i, 1, i & 0xFF, b"x")
            self.assertEqual(log.dropped, 90)
            gate.set()
            log.close(wait_s=5.0)
        with FrameLogReader(self.tmp / "b.sfl") as r:
            tx = [x for x in r if x.kind == Kind.TX]
        self.assertEqual([x.t_ns for x in tx], list(range(90, 100)))   # 新しい10件が残る

    def test_open_failure_is_reported_not_raised(self):
        # 親がファイルだと開けない
        blocker = self.tmp / "blocker"
        blocker.write_text("x")
        bad = AsyncFrameLog(blocker / "d.sfl")
        bad.join(5.0)
        self.assertTrue(bad.open_error)
        self.assertTrue(bad.broken)
        bad.write_tx(1, 1, 1, b"")      # 例外を投げない

    def test_periodic_fsync_runs_in_the_writer_thread(self):
        import threading
        calls = []
        with mock.patch("raspi.rec.framelog.os.fsync",
                        lambda fd: calls.append(threading.current_thread().name)):
            log = AsyncFrameLog(self.tmp / "e.sfl", sync_interval_s=0.05)
            log.write_tx(1, 1, 1, b"x")
            import time as _t
            _t.sleep(0.4)
            log.close(wait_s=5.0)
        self.assertTrue(calls)
        self.assertTrue(all(n == "sfl-writer" for n in calls))


class TestSameNameRestart(TempDirCase):
    """★ B-10: 停止→開始を1秒以内にすると同じ名前になる。旧スレッドが書き終える前に新しい記録が
    同じファイルを `"wb"` で開くと、切り詰められて「新ヘッダ＋穴＋旧レコード」の壊れたファイルになっていた。"""

    def test_second_writer_on_the_same_path_does_not_truncate_the_first(self):
        p = self.tmp / "a.sfl"
        a = FrameLogWriter(p, flush_interval_s=0.0)
        a.write_rx(1, packets.Telemetry.TYPE, 0, b"old0")
        b = FrameLogWriter(p, flush_interval_s=0.0)          # 旧スレッドがまだ書いている間に開く
        a.write_rx(2, packets.Telemetry.TYPE, 1, b"old1")
        b.write_rx(3, packets.Telemetry.TYPE, 0, b"new0")
        a.close()
        b.close()
        self.assertNotEqual(a.path, b.path)
        self.assertEqual(a.path, p)
        for w, want in ((a, [b"old0", b"old1"]), (b, [b"new0"])):
            with FrameLogReader(w.path) as r:
                recs = list(r)
                self.assertFalse(r.truncated)
                self.assertFalse(r.corrupt)
            self.assertEqual([x.payload for x in recs if x.kind == Kind.RX], want)
            self.assertEqual(recs[-1].json()["name"], "close")

    def test_async_logs_opened_back_to_back_get_distinct_files(self):
        p = default_log_path(self.tmp)
        a = AsyncFrameLog(p)
        a.write_tx(1, 1, 1, b"a")
        b = AsyncFrameLog(default_log_path(self.tmp))       # 同じ秒なら同じ名前を返しうる
        b.write_tx(2, 1, 1, b"b")
        a.close(wait_s=5.0)
        b.close(wait_s=5.0)
        self.assertNotEqual(a.path, b.path)
        for log, want in ((a, b"a"), (b, b"b")):
            with FrameLogReader(log.path) as r:
                self.assertEqual([x.payload for x in r if x.kind == Kind.TX], [want])

    def test_default_log_path_skips_existing_names(self):
        p1 = default_log_path(self.tmp)
        p1.write_bytes(b"")
        with mock.patch("raspi.rec.framelog.time.strftime", return_value=p1.stem.split("_", 1)[1]):
            p2 = default_log_path(self.tmp)
        self.assertNotEqual(p1, p2)
        self.assertFalse(p2.exists())


class TestCorruptTail(TempDirCase):
    """★ B-11: ゼロ埋め・ごみの末尾を正常なレコードとして読まない。"""

    def _sample(self, p: Path) -> int:
        with FrameLogWriter(p) as w:
            w.write_rx(1000, packets.Telemetry.TYPE, 0, b"\x01\x02")
            w.write_event(2000, "x")
        with FrameLogReader(p) as r:
            return len(list(r))

    def test_zero_filled_tail_sets_corrupt_and_stops(self):
        """電源断で、ファイルの長さだけ伸びて中身が 0 のブロックが末尾に付くことがある。"""
        p = self.tmp / "a.sfl"
        n = self._sample(p)
        with open(p, "ab") as f:
            f.write(bytes(4096))
        with FrameLogReader(p) as r:
            recs = list(r)
        self.assertEqual(len(recs), n)
        self.assertTrue(r.corrupt)
        self.assertFalse(r.truncated)
        self.assertIn("t_ns", r.corrupt_reason)

    def test_garbage_kind_and_flags_and_length_are_detected(self):
        cases = {
            "kind": struct.pack("<BBBBQH", 9, 0, 0, 0, 5000, 0),
            "flags": struct.pack("<BBBBQH", Kind.RX, 1, 0, 0x80, 5000, 0),
            "length": struct.pack("<BBBBQH", Kind.RX, 1, 0, 0, 5000, 300) + bytes(300),
            "event_fields": struct.pack("<BBBBQH", Kind.EVENT, 7, 0, 0, 5000, 2) + b"{}",
            "empty_event": struct.pack("<BBBBQH", Kind.EVENT, 0, 0, 0, 5000, 0),
        }
        for what, tail in cases.items():
            with self.subTest(what=what):
                p = self.tmp / f"{what}.sfl"
                n = self._sample(p)
                with open(p, "ab") as f:
                    f.write(tail)
                with FrameLogReader(p) as r:
                    recs = list(r)
                self.assertEqual(len(recs), n)
                self.assertTrue(r.corrupt)

    def test_healthy_log_is_not_corrupt(self):
        p = self.tmp / "a.sfl"
        self._sample(p)
        with FrameLogReader(p) as r:
            list(r)
        self.assertFalse(r.corrupt)
        self.assertEqual(r.corrupt_reason, "")


class TestAsyncDropEvent(TempDirCase):
    def test_drops_are_written_as_an_event_once_caught_up(self):
        """溢れて捨てた件数は、追いついた時点で EVENT `dropped` として残る（黙って欠けない）。"""
        import threading
        gate = threading.Event()
        orig = FrameLogWriter.__init__

        def slow_init(self_, *a, **kw):
            gate.wait(5.0)
            orig(self_, *a, **kw)

        with mock.patch.object(FrameLogWriter, "__init__", slow_init):
            log = AsyncFrameLog(self.tmp / "b.sfl", queue_max=10)
            for i in range(100):
                log.write_tx(1000 + i, 1, i & 0xFF, b"x")
            gate.set()
            log.close(wait_s=5.0)
        with FrameLogReader(self.tmp / "b.sfl") as r:
            ev = [x.json() for x in r if x.kind == Kind.EVENT]
        drops = [e for e in ev if e["name"] == "dropped"]
        self.assertEqual(sum(e["n"] for e in drops), 90)
        self.assertEqual(drops[-1]["total"], 90)


if __name__ == "__main__":
    unittest.main()
