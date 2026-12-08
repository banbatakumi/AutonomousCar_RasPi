"""MCAP 書き出し（`rec/mcap_log.py` / `raspi/tools/sfl2mcap.py` / `nodes/logger_node.py`）のテスト。

実機もカメラも要らない。**書いた MCAP を `mcap` のリーダで読み直して**
中身を確かめる（書けたことではなく、読めることを検査する）。

    python3 -m unittest discover -s raspi/tests -t .
"""

from __future__ import annotations

import base64
import io
import json
import math
import os
import struct
import tempfile
import time
import unittest
from unittest import mock
from pathlib import Path


from raspi.msgs import DriveCmd, Scan, StereoDepth, VehicleState
from raspi.proto import packets
from raspi.rec.framelog import FrameLogWriter
from raspi.rec.mcap_log import (
    HAS_MCAP,
    McapLog,
    json_schema,
    pointcloud_from_scan,
)
from raspi.tests.fakes import fake_disk_usage

MS = 1_000_000

requires_mcap = unittest.skipUnless(HAS_MCAP, "mcap が入っていない（pip install mcap）")


def _has_jpeg() -> bool:
    """simplejpeg / Pillow のどちらかがあるか。**Mac には既定で無い。**"""
    try:
        import numpy  # noqa: F401

        from raspi.core.jpeg import make_encoder
    except ImportError:
        return False
    return make_encoder(70)[0] is not None


def read_back(path: Path) -> dict:
    """MCAP を読み直して `{topic: [(log_time, dict), ...]}` にする。

    スキーマ名も `schemas[topic]` に入れて返す。
    """
    from mcap.reader import make_reader

    out: dict = {"msgs": {}, "schemas": {}, "metadata": {}}
    with open(path, "rb") as f:
        reader = make_reader(f)
        for schema, channel, message in reader.iter_messages():
            out["msgs"].setdefault(channel.topic, []).append(
                (message.log_time, json.loads(message.data)))
            out["schemas"][channel.topic] = schema.name
            assert channel.message_encoding == "json"
            assert schema.encoding == "jsonschema"
        for rec in reader.iter_metadata():
            out["metadata"][rec.name] = rec.metadata
    return out


# ── スキーマ ────────────────────────────────────────────────────────────

class TestJsonSchema(unittest.TestCase):
    def test_ref_is_flattened(self):
        """トップレベルが `$ref` のままだと Foxglove がフィールドを見つけられない。"""
        s = json_schema(VehicleState)
        self.assertNotIn("$ref", s)
        self.assertEqual(s["type"], "object")
        self.assertIn("speed", s["properties"])
        self.assertIn("odom_center", s["properties"])

    def test_every_bus_type_has_a_schema(self):
        from raspi.msgs.types import TOPIC_TYPES

        for cls in set(TOPIC_TYPES.values()):
            with self.subTest(cls=cls.__name__):
                self.assertEqual(json_schema(cls)["type"], "object")


# ── 点群 ────────────────────────────────────────────────────────────────

class TestPointCloud(unittest.TestCase):
    def _points(self, cloud) -> list[tuple[float, float, float]]:
        raw = base64.b64decode(cloud["data"])
        self.assertEqual(len(raw) % 12, 0)
        return [struct.unpack_from("<3f", raw, i) for i in range(0, len(raw), 12)]

    def test_invalid_points_are_dropped(self):
        """`dist=0` は「測れなかった」であって「原点に壁がある」ではない。"""
        scan = Scan(dist=[0.0] * 360)
        scan.dist[0] = 2.0
        scan.dist[90] = 3.0
        pts = self._points(pointcloud_from_scan(scan, 0))
        self.assertEqual(len(pts), 2)

    def test_index_is_the_vehicle_angle_ccw(self):
        """添字がそのまま度。x=前・y=左（反時計回りが正）。"""
        scan = Scan(dist=[0.0] * 360)
        scan.dist[0] = 2.0        # 真正面
        scan.dist[90] = 3.0       # 左
        (x0, y0, z0), (x90, y90, _) = self._points(pointcloud_from_scan(scan, 0))
        self.assertAlmostEqual(x0, 2.0, places=5)
        self.assertAlmostEqual(y0, 0.0, places=5)
        self.assertAlmostEqual(z0, 0.0, places=5)
        self.assertAlmostEqual(x90, 0.0, places=5)
        self.assertAlmostEqual(y90, 3.0, places=5)

    def test_stride_matches_the_fields(self):
        cloud = pointcloud_from_scan(Scan(dist=[1.0] * 360), 0)
        self.assertEqual(cloud["point_stride"], 12)
        self.assertEqual([f["name"] for f in cloud["fields"]], ["x", "y", "z"])
        self.assertEqual(len(base64.b64decode(cloud["data"])), 360 * 12)

    def test_numpy_output_matches_the_per_point_struct_pack(self):
        """★ P-7: numpy で作っても、1点ずつ `struct.pack` していた頃と**バイト単位で同じ**。"""
        import random
        rnd = random.Random(3)
        dist = [0.0 if rnd.random() < 0.2 else rnd.uniform(0.02, 12.0) for _ in range(360)]
        ref = bytearray()
        for deg, d in enumerate(dist):
            if d > 0.0:
                ref += struct.pack("<3f", d * math.cos(math.radians(deg)),
                                   d * math.sin(math.radians(deg)), 0.0)
        got = base64.b64decode(pointcloud_from_scan(Scan(dist=dist), 0)["data"])
        self.assertEqual(got, bytes(ref))

    def test_short_and_empty_scans(self):
        self.assertEqual(pointcloud_from_scan(Scan(dist=[]), 0)["data"], "")
        self.assertEqual(len(self._points(pointcloud_from_scan(Scan(dist=[1.0] * 10), 0))), 10)

    def test_mount_moves_the_points_to_base_link(self):
        """★ VC-7: LiDAR は base_link（後輪車軸中心）より前にある。点は取付位置ぶん足して置く。"""
        scan = Scan(dist=[0.0] * 360)
        scan.dist[0] = 2.0
        scan.dist[90] = 3.0
        (x0, y0, _), (x90, y90, _) = self._points(
            pointcloud_from_scan(scan, 0, mount=(0.07, 0.01, 0.0)))
        self.assertAlmostEqual(x0, 2.07, places=5)
        self.assertAlmostEqual(y0, 0.01, places=5)
        self.assertAlmostEqual(x90, 0.07, places=5)
        self.assertAlmostEqual(y90, 3.01, places=5)
        # 取付の向き: 90° 回すと正面の点は左へ
        (x0, y0, _), _ = self._points(pointcloud_from_scan(scan, 0, mount=(0.0, 0.0, math.pi / 2)))
        self.assertAlmostEqual(x0, 0.0, places=5)
        self.assertAlmostEqual(y0, 2.0, places=5)


@requires_mcap
class TestMcapLidarMount(unittest.TestCase):
    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.path = Path(self._td.name) / "t.mcap"

    def tearDown(self):
        self._td.cleanup()

    def _first_point(self, topic="/viz/scan"):
        (_, cloud), = read_back(self.path)["msgs"][topic]
        return struct.unpack_from("<3f", base64.b64decode(cloud["data"]), 0)

    def _scan(self):
        scan = Scan(dist=[0.0] * 360, t_capture=1)
        scan.dist[0] = 1.0
        return scan

    def test_default_mount_comes_from_vehicle_toml(self):
        from raspi.core.vehicle import Vehicle
        veh = Vehicle.load()
        with McapLog(self.path, t0_mono_ns=0, t0_unix_ns=0) as log:
            log.write_viz_scan(self._scan())
        x, y, _ = self._first_point()
        self.assertAlmostEqual(x, 1.0 + veh.lidar_x, places=5)
        self.assertAlmostEqual(y, veh.lidar_y, places=5)
        meta = read_back(self.path)["metadata"]
        self.assertIn("lidar_mount", meta)

    def test_explicit_mount_wins(self):
        with McapLog(self.path, t0_mono_ns=0, t0_unix_ns=0, lidar_mount=(0.0, 0.0, 0.0)) as log:
            log.write_viz_scan(self._scan())
        self.assertAlmostEqual(self._first_point()[0], 1.0, places=5)


@requires_mcap
class TestMcapFlush(unittest.TestCase):
    """★ B-11: 既定の chunk（1MiB・圧縮前）が溜まるまで、メッセージはメモリにしか無かった。
    電源断や SIGKILL で、低い流量の記録なら数十秒〜分のぶんが消える。"""

    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.path = Path(self._td.name) / "t.mcap"

    def tearDown(self):
        self._td.cleanup()

    def _messages_on_disk(self) -> int:
        """閉じていない（索引の無い）ファイルから、読めるメッセージの数。"""
        from mcap.records import Message
        from mcap.stream_reader import StreamReader
        n = 0
        with open(self.path, "rb") as f:
            try:
                for rec in StreamReader(f).records:      # chunk は展開して流してくれる
                    n += isinstance(rec, Message)
            except Exception:       # noqa: BLE001  末尾が書きかけ（索引が無い）のは当然
                pass
        return n

    def test_messages_reach_the_file_within_the_flush_interval(self):
        t = [100.0]
        with mock.patch("raspi.rec.mcap_log.time.monotonic", lambda: t[0]):
            log = McapLog(self.path, flush_interval_s=1.0)
            for _ in range(5):
                log.write("/vehicle_state", VehicleState(speed=1.0, t_capture=1))
            self.assertEqual(self._messages_on_disk(), 0)    # まだ1秒経っていない
            t[0] += 1.5
            log.write("/vehicle_state", VehicleState(speed=1.0, t_capture=2))
            self.assertEqual(self._messages_on_disk(), 6)
            log.close()
        self.assertEqual(len(read_back(self.path)["msgs"]["/vehicle_state"]), 6)

    def test_explicit_flush(self):
        log = McapLog(self.path, flush_interval_s=None)
        log.write("/vehicle_state", VehicleState(speed=1.0, t_capture=1))
        self.assertEqual(self._messages_on_disk(), 0)
        log.flush()
        self.assertEqual(self._messages_on_disk(), 1)
        log.close()
        self.assertEqual(len(read_back(self.path)["msgs"]["/vehicle_state"]), 1)

    def test_fsync_only_when_asked(self):
        calls = []
        t = [100.0]
        with mock.patch("raspi.rec.mcap_log.time.monotonic", lambda: t[0]), \
             mock.patch("raspi.rec.mcap_log.os.fsync", lambda fd: calls.append(fd)):
            log = McapLog(self.path, flush_interval_s=1.0)
            t[0] += 2
            log.write("/vehicle_state", VehicleState(speed=1.0, t_capture=1))
            self.assertEqual(calls, [])
            log.close()
            log = McapLog(Path(self._td.name) / "u.mcap", flush_interval_s=1.0, fsync_interval_s=1.0)
            t[0] += 2
            log.write("/vehicle_state", VehicleState(speed=1.0, t_capture=1))
            self.assertEqual(len(calls), 1)
            log.close()

    def test_the_private_finalizer_of_the_installed_mcap_exists(self):
        """`mcap.writer.Writer` に chunk を閉じる公開の口が無いので、名前修飾された非公開の
        メソッドを呼んでいる。版を上げて名前が変わったらここで気づく（無ければ chunk_size だけに頼る）。"""
        from mcap.writer import Writer
        self.assertTrue(callable(getattr(Writer, "_Writer__finalize_chunk", None)))


class TestDefaultMcapPath(unittest.TestCase):
    def test_back_to_back_calls_reserve_distinct_files(self):
        """★ B-10: 秒単位の名前でも、続けて呼べば別のファイルになる（作って予約する）。"""
        from raspi.rec.mcap_log import default_mcap_path
        with tempfile.TemporaryDirectory() as d:
            with mock.patch("raspi.rec.mcap_log.time.strftime", return_value="20261208_120000"):
                a = default_mcap_path(d)
                b = default_mcap_path(d)
            self.assertNotEqual(a, b)
            self.assertTrue(a.exists() and b.exists())
            self.assertEqual(b.name, "surge_20261208_120000_1.mcap")


# ── McapLog ─────────────────────────────────────────────────────────────

@requires_mcap
class TestMcapLog(unittest.TestCase):
    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.path = Path(self._td.name) / "t.mcap"

    def tearDown(self):
        self._td.cleanup()

    def test_round_trip(self):
        with McapLog(self.path) as log:
            log.write("/vehicle_state", VehicleState(speed=1.5, t_capture=log.t0_mono_ns))
            log.write("/cmd", DriveCmd(target_speed=0.3, source="gui",
                                       t_capture=log.t0_mono_ns))
        got = read_back(self.path)
        self.assertAlmostEqual(got["msgs"]["/vehicle_state"][0][1]["speed"], 1.5)
        self.assertEqual(got["msgs"]["/cmd"][0][1]["source"], "gui")
        self.assertEqual(got["schemas"]["/vehicle_state"], "VehicleState")

    def test_log_time_is_unix_epoch(self):
        """単調時刻のまま書くと Foxglove が 1970年と表示する。"""
        t0_mono, t0_unix = 5_000_000_000, 1_800_000_000_000_000_000
        with McapLog(self.path, t0_mono_ns=t0_mono, t0_unix_ns=t0_unix) as log:
            log.write("/vehicle_state", VehicleState(), t_mono_ns=t0_mono + 2 * 10**9)
        (log_time, _), = read_back(self.path)["msgs"]["/vehicle_state"]
        self.assertEqual(log_time, t0_unix + 2 * 10**9)

    def test_publish_time_is_the_write_time_only_for_live_recording(self):
        """ライブ記録の `publish_time` は Pi が書いた（受け取った）時刻、`log_time` は観測の時刻。
        オフライン変換は受信時刻を知らないので同じ値。"""
        from mcap.reader import make_reader
        t0_mono = time.monotonic_ns()
        t0_unix = time.time_ns()
        def pub_log(live):
            with McapLog(self.path, t0_mono_ns=t0_mono, t0_unix_ns=t0_unix,
                         publish_at_write=live) as log:
                log.write("/vehicle_state", VehicleState(), t_mono_ns=t0_mono - 5 * 10**6)
            with open(self.path, "rb") as f:
                (_, _, m), = list(make_reader(f).iter_messages())
            return m.log_time, m.publish_time
        lt, pt = pub_log(False)
        self.assertEqual(lt, pt)
        lt, pt = pub_log(True)
        self.assertGreaterEqual(pt - lt, 5 * 10**6)

    def test_message_keeps_the_monotonic_time(self):
        """**中身の `t_capture` は触らない。** `.sfl` と突き合わせられなくなる。"""
        t0_mono, t0_unix = 5_000_000_000, 1_800_000_000_000_000_000
        with McapLog(self.path, t0_mono_ns=t0_mono, t0_unix_ns=t0_unix) as log:
            log.write("/vehicle_state", VehicleState(t_capture=t0_mono + 7))
        (_, body), = read_back(self.path)["msgs"]["/vehicle_state"]
        self.assertEqual(body["t_capture"], t0_mono + 7)

    def test_writer_start_failure_closes_the_fd(self):
        """★ C1: `Writer()`/`start()` が例外を投げても、開いた fd をリークしないこと。"""
        from unittest import mock

        fake_file = mock.MagicMock()
        with mock.patch("builtins.open", return_value=fake_file) as mock_open, \
             mock.patch("raspi.rec.mcap_log.Writer", side_effect=RuntimeError("boom")):
            with self.assertRaises(RuntimeError):
                McapLog(self.path)
        mock_open.assert_called_once()
        fake_file.close.assert_called_once()

    def test_conversion_base_is_recorded(self):
        """後から単調時刻に戻せること。"""
        with McapLog(self.path, t0_mono_ns=11, t0_unix_ns=22) as log:
            log.write("/cmd", DriveCmd())
        meta = read_back(self.path)["metadata"]["surge"]
        self.assertEqual(meta["t0_mono_ns"], "11")
        self.assertEqual(meta["t0_unix_ns"], "22")

    def test_t_capture_is_preferred_over_t_pub(self):
        """センサが測った時刻で並べる（publish 時刻だと UART の往復ぶんずれる）。"""
        with McapLog(self.path, t0_mono_ns=0, t0_unix_ns=0) as log:
            log.write("/vehicle_state", VehicleState(t_capture=100, t_pub=900))
        (log_time, _), = read_back(self.path)["msgs"]["/vehicle_state"]
        self.assertEqual(log_time, 100)

    def test_viz_topics_use_foxglove_schema_names(self):
        """名前が違うと Foxglove が 3D パネルで描いてくれない。"""
        with McapLog(self.path, t0_mono_ns=0, t0_unix_ns=0) as log:
            log.write_viz_scan(Scan(dist=[1.0] * 360, t_capture=1))
            log.write_viz_image(b"\xff\xd8\xff\xd9", "front", 2)
        s = read_back(self.path)["schemas"]
        self.assertEqual(s["/viz/scan"], "foxglove.PointCloud")
        self.assertEqual(s["/viz/image/front"], "foxglove.CompressedImage")

    def test_image_payload_survives(self):
        blob = bytes(range(256)) * 4
        with McapLog(self.path, t0_mono_ns=0, t0_unix_ns=0) as log:
            log.write_viz_image(blob, "left", 0)
        (_, body), = read_back(self.path)["msgs"]["/viz/image/left"]
        self.assertEqual(base64.b64decode(body["data"]), blob)
        self.assertEqual(body["format"], "jpeg")

    def test_counts_are_tracked(self):
        with McapLog(self.path) as log:
            for _ in range(5):
                log.write("/cmd", DriveCmd())
        self.assertEqual(log.counts["/cmd"], 5)
        self.assertEqual(log.written, 5)

    def test_write_after_close_is_refused(self):
        log = McapLog(self.path)
        log.close()
        with self.assertRaises(ValueError):
            log.write("/cmd", DriveCmd())

    def test_close_is_idempotent(self):
        log = McapLog(self.path)
        log.close()
        log.close()

    def test_unknown_compression_is_refused(self):
        with self.assertRaises(ValueError):
            McapLog(self.path, compression="gzip")

    def test_stdout_mode_produces_a_valid_file(self):
        """**SD カードを削らないための経路。** ssh 越しに PC へ流す。"""
        import sys as _sys

        class FakeStdout:
            def __init__(self):
                self.buffer = io.BytesIO()

        real, _sys.stdout = _sys.stdout, FakeStdout()
        try:
            with McapLog("-", t0_mono_ns=0, t0_unix_ns=0) as log:
                self.assertTrue(log.to_stdout)
                self.assertIsNone(log.path)
                for i in range(10):
                    log.write("/vehicle_state", VehicleState(speed=i * 0.1),
                              t_mono_ns=i)
            blob = _sys.stdout.buffer.getvalue()
        finally:
            _sys.stdout = real

        self.assertGreater(len(blob), 0)
        self.assertEqual(log.size_bytes, len(blob))   # パイプでも大きさが分かる
        self.path.write_bytes(blob)
        msgs = read_back(self.path)["msgs"]
        self.assertEqual(len(msgs["/vehicle_state"]), 10)

    def test_stdout_mode_survives_short_writes(self):
        """`python -u` の標準出力は `FileIO` で、シグナルが来ると**途中までしか書かずに戻る**。
        残りを捨てるとチャンクが切れて読めなくなる（実機の記録で発生）。"""
        import sys as _sys

        class ShortRaw:
            """1回に最大 100B しか引き受けない書き込み先。"""

            def __init__(self):
                self.data = bytearray()

            def write(self, b):
                part = bytes(b[:100])
                self.data += part
                return len(part)

            def flush(self):
                pass

        class FakeStdout:
            def __init__(self):
                self.buffer = ShortRaw()

        real, _sys.stdout = _sys.stdout, FakeStdout()
        try:
            with McapLog("-", t0_mono_ns=0, t0_unix_ns=0) as log:
                for i in range(50):
                    log.write("/vehicle_state", VehicleState(speed=i * 0.1),
                              t_mono_ns=i)
            blob = bytes(_sys.stdout.buffer.data)
        finally:
            _sys.stdout = real

        self.assertEqual(log.size_bytes, len(blob))
        self.path.write_bytes(blob)
        self.assertEqual(len(read_back(self.path)["msgs"]["/vehicle_state"]), 50)


@requires_mcap
class TestMcapLogEnospc(unittest.TestCase):
    """`self._w.add_message` が OSError（ENOSPC 等）で失敗したときの挙動。

    `framelog.FrameLogWriter` の ENOSPC 保護（`test_framelog.TestEnospc`）と
    同じ形。`logger_node.py` はこれを1本しか使わないので、`write()` が
    投げっぱなしだと記録スレッドごと落ちる——それを防ぐのが目的。
    """

    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.path = Path(self._td.name) / "t.mcap"

    def tearDown(self):
        self._td.cleanup()

    def test_write_does_not_raise_and_counts_the_error(self):
        from unittest import mock

        log = McapLog(self.path)
        log._w.add_message = mock.Mock(
            side_effect=OSError(28, "No space left on device"))
        log.write("/cmd", DriveCmd())   # 例外を投げない
        self.assertEqual(log.errors, 1)
        self.assertIn("OSError", log.last_error)
        self.assertEqual(log.written, 0)   # 書けていないのでカウントしない
        log._w.add_message = mock.Mock()
        log._w.finish = mock.Mock()
        log._f.flush = mock.Mock()
        log.close()

    def test_once_broken_further_writes_are_skipped(self):
        from unittest import mock

        log = McapLog(self.path)
        log._w.add_message = mock.Mock(
            side_effect=OSError(28, "No space left on device"))
        log.write("/cmd", DriveCmd())
        calls_after_break = log._w.add_message.call_count
        for _ in range(5):
            log.write("/cmd", DriveCmd())
        self.assertEqual(log._w.add_message.call_count, calls_after_break)
        self.assertEqual(log.errors, 6)
        log._w.add_message = mock.Mock()
        log._w.finish = mock.Mock()
        log._f.flush = mock.Mock()
        log.close()

    def test_write_dict_also_swallows_oserror(self):
        from unittest import mock

        log = McapLog(self.path)
        log._w.add_message = mock.Mock(
            side_effect=OSError(28, "No space left on device"))
        log.write_viz_image(b"\xff\xd8\xff\xd9", "front", 0)   # write_dict 経由
        self.assertEqual(log.errors, 1)
        log._w.add_message = mock.Mock()
        log._w.finish = mock.Mock()
        log._f.flush = mock.Mock()
        log.close()

    def test_close_does_not_raise_when_finish_fails(self):
        """索引が書けなくても `close()` はクラッシュしない
        （索引無し MCAP は `raspi/tools/mcap_repair.py` で救える）。"""
        from unittest import mock

        log = McapLog(self.path)
        log.write("/cmd", DriveCmd())
        log._w.finish = mock.Mock(side_effect=OSError(28, "No space left on device"))
        log.close()   # 例外を投げないこと自体が検証
        self.assertGreaterEqual(log.errors, 1)


# ── .sfl → .mcap ────────────────────────────────────────────────────────

@requires_mcap
class TestSflExport(unittest.TestCase):
    """`replay_node` + `BusBridge` を通した変換。**実機と同じ解釈になること。**"""

    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.sfl = Path(self._td.name) / "t.sfl"
        self.mcap = Path(self._td.name) / "t.mcap"

    def tearDown(self):
        self._td.cleanup()

    def _write_log(self, n_telem=10, with_lidar=True) -> None:
        w = FrameLogWriter(self.sfl, meta={"node": "test"}, flush_interval_s=0.0)
        t0, seq = w.t0_mono_ns, 0
        for i in range(n_telem):
            seq += 1
            t = packets.Telemetry(t_us=i * 20_000, speed=i * 10, flags=1)
            w.write_rx(t0 + i * 20 * MS, t.TYPE, seq & 0xFF, t.encode())
        if with_lidar:
            # 12セクタ × 2周ぶん。**最後のセクタ（11）を受けた時点で1周が完成する**ので、
            # 2周ぶん入れて2周ぶん出てくるのが期待どおり
            for rot in range(2):
                for idx in range(12):
                    seq += 1
                    s = packets.LidarSector(sector_idx=idx, rot_speed_dps=3600,
                                            duration_us=8000,
                                            dist=[1000 + idx] * 30)
                    w.write_rx(t0 + (rot * 100 + idx * 8) * MS, s.TYPE,
                               seq & 0xFF, s.encode())
        cmd = packets.Command(mode=1, flags=0, target_speed=500, target_steer=0,
                              accel_limit=0, steer_rate_limit=0)
        w.write_tx(t0 + 5 * MS, cmd.TYPE, 1, cmd.encode())
        w.write_event(t0 + 6 * MS, "health", {"from": "INIT", "to": "OK"})
        w.close()

    def _export(self, **kw):
        from raspi.tools.sfl2mcap import export

        return export(self.sfl, self.mcap, quiet=True, **kw)

    def test_topics_are_produced(self):
        self._write_log()
        self._export()
        msgs = read_back(self.mcap)["msgs"]
        self.assertEqual(len(msgs["/vehicle_state"]), 10)
        self.assertEqual(len(msgs["/scan"]), 2)        # 2周入れて2周とも完成（次の周の 0 を待たない）
        self.assertIn("/uart/tx/command", msgs)
        self.assertIn("/events", msgs)

    def test_values_are_si_converted(self):
        """生値ではなく SI で入っていること（`msgs.convert` を通っている証拠）。"""
        self._write_log()
        self._export()
        msgs = read_back(self.mcap)["msgs"]
        speeds = [b["speed"] for _, b in msgs["/vehicle_state"]]
        self.assertAlmostEqual(speeds[-1], 0.09)       # 90 * 1e-3 m/s
        self.assertTrue(all(b["mode"] == 1 for _, b in msgs["/vehicle_state"]))

    def test_timestamps_are_the_recording_time_not_now(self):
        self._write_log()
        before = time.time_ns()
        self._export()
        (log_time, _) = read_back(self.mcap)["msgs"]["/vehicle_state"][0]
        # 記録は「今」より前に始まっている。変換時刻で押していたら未来になる
        self.assertLessEqual(log_time, before)

    def test_telemetry_is_not_duplicated_into_uart_rx(self):
        """`/vehicle_state` と同じ中身を二重に書かない（ファイルが倍になる）。"""
        self._write_log()
        self._export()
        msgs = read_back(self.mcap)["msgs"]
        self.assertNotIn("/uart/rx/telemetry", msgs)
        self.assertNotIn("/uart/rx/lidar_sector", msgs)

    def test_viz_can_be_turned_off(self):
        self._write_log()
        self._export(viz=False)
        msgs = read_back(self.mcap)["msgs"]
        self.assertIn("/scan", msgs)
        self.assertNotIn("/viz/scan", msgs)

    def test_viz_scan_is_written_by_default(self):
        self._write_log()
        self._export()
        self.assertIn("/viz/scan", read_back(self.mcap)["msgs"])

    def test_seq_is_stamped(self):
        """`Publisher` と同じく通し番号を押すこと（実機の記録と形を合わせる）。"""
        self._write_log()
        self._export()
        seqs = [b["seq"] for _, b in read_back(self.mcap)["msgs"]["/vehicle_state"]]
        self.assertEqual(seqs, list(range(1, 11)))

    def test_source_is_recorded_in_metadata(self):
        self._write_log()
        self._export()
        meta = read_back(self.mcap)["metadata"]["surge"]
        self.assertEqual(meta["source"], "t.sfl")
        self.assertEqual(meta["converter"], "sfl2mcap")

    def test_section_can_be_cut_out(self):
        self._write_log(n_telem=50)
        self._export(start_s=0.2, end_s=0.4)
        n = len(read_back(self.mcap)["msgs"]["/vehicle_state"])
        self.assertLess(n, 50)
        self.assertGreater(n, 0)


    def test_odom_is_written_by_default(self):
        """過去の `.sfl` にも推測航法の軌跡が付くこと。"""
        self._write_log()
        self._export()
        got = read_back(self.mcap)
        self.assertEqual(len(got["msgs"]["/odom"]), 10)
        self.assertEqual(got["schemas"]["/tf"], "foxglove.FrameTransform")
        self.assertIn("/viz/odom/path", got["msgs"])
        # 車速 0〜90mm/s を 20ms 間隔で積分した分だけ前へ進んでいる
        self.assertGreater(got["msgs"]["/odom"][-1][1]["x"], 0.0)

    def test_odom_is_turned_off_with_viz(self):
        self._write_log()
        self._export(viz=False)
        msgs = read_back(self.mcap)["msgs"]
        self.assertNotIn("/odom", msgs)
        self.assertNotIn("/tf", msgs)


# ── 尻切れの復旧 ────────────────────────────────────────────────────────

@requires_mcap
class TestRepair(unittest.TestCase):
    """**電源断で `finish()` を通らなかった `.mcap` は普通のリーダで開けない。**

    `.sfl` と違って索引が要る形式なので、復旧経路が無いと記録を丸ごと失う。
    Pi には原因不明の再起動の実績があるので、ここは落とせない。
    """

    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.path = Path(self._td.name) / "t.mcap"
        self.out = Path(self._td.name) / "fixed.mcap"

    def tearDown(self):
        self._td.cleanup()

    def _write(self, n=200) -> None:
        with McapLog(self.path, t0_mono_ns=0, t0_unix_ns=0) as log:
            for i in range(n):
                log.write("/vehicle_state", VehicleState(speed=i * 0.01),
                          t_mono_ns=i * 20_000_000)
                if i % 10 == 0:
                    log.write("/cmd", DriveCmd(target_speed=0.1),
                              t_mono_ns=i * 20_000_000)

    def test_truncated_file_is_unreadable_without_repair(self):
        """前提の確認。**これが読めるなら復旧ツールは要らない。**"""
        self._write()
        raw = self.path.read_bytes()
        self.path.write_bytes(raw[: len(raw) * 2 // 3])
        with self.assertRaises(Exception):
            read_back(self.path)

    def test_repair_recovers_the_messages(self):
        from raspi.tools.mcap_repair import repair

        self._write()
        raw = self.path.read_bytes()
        self.path.write_bytes(raw[: len(raw) * 2 // 3])

        r = repair(self.path, self.out)
        self.assertTrue(r["truncated"])
        self.assertGreater(r["messages"], 0)
        msgs = read_back(self.out)["msgs"]
        self.assertIn("/vehicle_state", msgs)
        # 救えた範囲が壊れていないこと（先頭から順に並んでいる）
        speeds = [b["speed"] for _, b in msgs["/vehicle_state"]]
        self.assertAlmostEqual(speeds[0], 0.0)
        self.assertEqual(speeds, sorted(speeds))

    def test_repair_of_a_healthy_file_keeps_everything(self):
        from raspi.tools.mcap_repair import repair

        self._write(n=50)
        r = repair(self.path, self.out)
        self.assertFalse(r["truncated"])
        self.assertEqual(r["topics"]["/vehicle_state"], 50)
        self.assertEqual(read_back(self.out)["schemas"]["/vehicle_state"],
                         "VehicleState")


# ── 自己位置・地図の可視化（`rec/viz.py`） ─────────────────────────────

@requires_mcap
class TestVizRecorder(unittest.TestCase):
    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.path = Path(self._td.name) / "t.mcap"

    def tearDown(self):
        self._td.cleanup()

    def _record(self, fn):
        from raspi.rec.viz import VizRecorder

        with McapLog(self.path, t0_mono_ns=0, t0_unix_ns=1_700_000_000 * 10**9) as log:
            rec = VizRecorder(log)
            fn(rec)
            rec.close()
        return read_back(self.path)

    def _drive(self, rec, n=300, v=1.0, w=0.5):
        for i in range(n):
            rec.on_vehicle_state(VehicleState(t_capture=(i + 1) * 10 * MS, speed=v,
                                              yaw_rate=w, stopped=False))

    def test_foxglove_schema_names(self):
        got = self._record(self._drive)
        sch = got["schemas"]
        self.assertEqual(sch["/tf"], "foxglove.FrameTransform")
        self.assertEqual(sch["/viz/odom/pose"], "foxglove.PoseInFrame")
        self.assertEqual(sch["/viz/odom/path"], "foxglove.PosesInFrame")
        self.assertEqual(sch["/odom"], "OdomPose")

    def test_rates_are_thinned(self):
        """100Hz × 3秒 → /odom は全部、/tf は 50Hz、pose は 10Hz、path は 1Hz＋終了時。"""
        msgs = self._record(self._drive)["msgs"]
        self.assertEqual(len(msgs["/odom"]), 300)
        self.assertAlmostEqual(len(msgs["/tf"]), 150, delta=2)
        self.assertAlmostEqual(len(msgs["/viz/odom/pose"]), 30, delta=1)
        self.assertAlmostEqual(len(msgs["/viz/odom/path"]), 4, delta=1)

    def test_tf_matches_odom(self):
        """`/tf` の平行移動・回転が推測航法の姿勢と一致する（odom→base_link）。"""
        msgs = self._record(self._drive)["msgs"]
        _, tf = msgs["/tf"][-1]
        odom = {b["t_capture"]: b for _, b in msgs["/odom"]}
        t_ns = tf["timestamp"]["sec"] * 10**9 + tf["timestamp"]["nsec"] - 1_700_000_000 * 10**9
        o = odom[t_ns]
        self.assertEqual((tf["parent_frame_id"], tf["child_frame_id"]), ("odom", "base_link"))
        self.assertAlmostEqual(tf["translation"]["x"], o["x"])
        self.assertAlmostEqual(tf["translation"]["y"], o["y"])
        q = tf["rotation"]
        self.assertAlmostEqual(2 * math.atan2(q["z"], q["w"]), o["yaw"], delta=1e-5)  # 四元数は6桁に丸めてある

    def test_path_is_bounded(self):
        """長く走っても軌跡の点数に上限がある（メッセージが際限なく育たない）。"""
        from raspi.rec.viz import PATH_MAX_POINTS

        msgs = self._record(lambda r: self._drive(r, n=20000, v=2.0, w=0.3))["msgs"]
        _, path = msgs["/viz/odom/path"][-1]
        self.assertLessEqual(len(path["poses"]), PATH_MAX_POINTS)
        self.assertGreater(len(path["poses"]), PATH_MAX_POINTS // 3)

    def test_slam_pose_only_when_a_map_planner_runs(self):
        from raspi.msgs.types import AutoState

        def fn(rec):
            rec.on_auto_state(AutoState(t_capture=10 * MS, mode="ftg"))
            rec.on_auto_state(AutoState(t_capture=200 * MS, mode="raceline",
                                        phase="EXPLORE", pose_x=1.0, pose_y=2.0,
                                        pose_yaw=0.5))
        msgs = self._record(fn)["msgs"]
        self.assertEqual(len(msgs["/viz/slam/pose"]), 1)
        _, p = msgs["/viz/slam/pose"][0]
        self.assertEqual(p["frame_id"], "map")
        self.assertEqual(p["pose"]["position"]["x"], 1.0)

    def test_map_grid_round_trip_and_thinning(self):
        """`AutoMap` の3値 → RGBA の Grid。短い間隔の更新は保留し、最後の1枚は close で書く。"""
        import numpy as np

        from raspi.msgs.types import AutoMap
        from raspi.nav.grid import pack_trinary

        tri = np.zeros((4, 6), dtype=np.uint8)
        tri[0, 0] = 2                                   # y 最小・x 最小の角が占有
        tri[3, 5] = 1

        def fn(rec):
            for k in range(3):                          # 0.5秒おきに3回 → 1枚目と最後だけ
                rec.on_auto_map(AutoMap(t_capture=(1 + k) * 500 * MS, map_seq=k,
                                        resolution=0.05, origin_x=-1.0, origin_y=-2.0,
                                        width=6, height=4, cells=pack_trinary(tri),
                                        raceline=[0.0, 0.0, 1.0, 0.0]))
        got = self._record(fn)
        grids = got["msgs"]["/viz/map"]
        self.assertEqual(len(grids), 2)
        self.assertEqual(got["schemas"]["/viz/map"], "foxglove.Grid")
        _, g = grids[-1]
        self.assertEqual(g["column_count"], 6)
        self.assertEqual(g["pose"]["position"], {"x": -1.0, "y": -2.0, "z": 0.0})
        data = base64.b64decode(g["data"])
        self.assertEqual(len(data), 6 * 4 * 4)
        self.assertEqual(data[3], 255)                  # 占有は不透明
        self.assertEqual(data[(3 * 6 + 5) * 4 + 3], 120)  # 空きは半透明
        self.assertEqual(data[(1 * 6 + 1) * 4 + 3], 0)    # 未知は透明
        self.assertEqual(got["schemas"]["/viz/map/lines"], "foxglove.SceneUpdate")

    def test_park_path_is_locked_to_the_vehicle(self):
        from raspi.msgs.types import AutoState

        def fn(rec):
            rec.on_auto_state(AutoState(t_capture=10 * MS, park_active=True,
                                        park_path_x=[0.0, 0.5, 1.0, 0.8],
                                        park_path_y=[0.0, 0.1, 0.3, 0.5],
                                        park_path_reverse_from=2))
            rec.on_auto_state(AutoState(t_capture=500 * MS, park_active=False))
        msgs = self._record(fn)["msgs"]["/viz/park"]
        self.assertEqual(len(msgs), 2)
        ent = msgs[0][1]["entities"][0]
        self.assertEqual(ent["frame_id"], "base_link")
        self.assertTrue(ent["frame_locked"])
        self.assertEqual(len(ent["lines"]), 2)          # 前進と後退で色を分ける
        self.assertEqual(msgs[1][1]["deletions"][0]["type"], 1)   # 終わったら消す


# ── logger_node ─────────────────────────────────────────────────────────

@requires_mcap
class TestLoggerNode(unittest.TestCase):
    """バス → MCAP。`ipc://` をテンポラリに閉じ込めるので実機と干渉しない。"""

    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self._bus = tempfile.TemporaryDirectory()
        self._old = os.environ.get("SURGE_BUS_DIR")
        os.environ["SURGE_BUS_DIR"] = self._bus.name
        self.path = Path(self._td.name) / "t.mcap"

    def tearDown(self):
        if self._old is None:
            os.environ.pop("SURGE_BUS_DIR", None)
        else:
            os.environ["SURGE_BUS_DIR"] = self._old
        self._td.cleanup()
        self._bus.cleanup()

    def test_default_topics_resolve_to_publishers(self):
        """既定の購読トピックがすべて publish 元に解決できる（接頭辞の取り違えが無い）。"""
        from raspi.bus.zbus import endpoints_for_topic
        from raspi.nodes.logger_node import DEFAULT_TOPICS

        for t in DEFAULT_TOPICS:
            with self.subTest(topic=t):
                self.assertTrue(endpoints_for_topic(t))
        self.assertNotEqual(endpoints_for_topic("auto/ctrl"),
                            endpoints_for_topic("auto/state"))

    def test_bus_messages_land_in_the_file(self):
        from raspi.bus import Publisher
        from raspi.nodes.logger_node import LoggerNode

        node = LoggerNode(self.path, topics=["vehicle_state", "scan"], image_hz=0)
        pub = Publisher("io")
        time.sleep(0.3)                                   # slow joiner
        for i in range(20):
            pub.send("vehicle_state", VehicleState(speed=i * 0.1))
            time.sleep(0.005)
        pub.send("scan", Scan(dist=[1.0] * 360))
        node.run(duration_s=0.5)
        node.close()
        pub.close()

        msgs = read_back(self.path)["msgs"]
        # RELIABLE 購読なので**取りこぼさない**のが要点
        self.assertEqual(len(msgs["/vehicle_state"]), 20)
        self.assertEqual(len(msgs["/scan"]), 1)
        self.assertIn("/viz/scan", msgs)

    def test_stereo_depth_is_recorded_only_as_viz(self):
        """深度の JPEG は `/viz/image/depth` にだけ書く（生トピックに同じ JPEG を二重に書かない）。"""
        from raspi.bus import Publisher
        from raspi.nodes.logger_node import LoggerNode

        node = LoggerNode(self.path, image_hz=0)
        pub = Publisher("stereo")
        time.sleep(0.3)
        pub.send("stereo/depth", StereoDepth(jpeg=b"\xff\xd8\xff\xd9", near_m=0.25))
        node.run(duration_s=0.2)
        node.close()
        pub.close()

        msgs = read_back(self.path)["msgs"]
        self.assertNotIn("/stereo/depth", msgs)
        self.assertEqual(len(msgs["/viz/image/depth"]), 1)
        self.assertEqual(msgs["/viz/image/depth"][0][1]["format"], "jpeg")

    def test_heartbeats_are_thinned_per_node(self):
        """`hb/<node>` はノードごとに1秒に1件。pid が変わった（再起動した）ら待たずに書く。"""
        from raspi.msgs import Heartbeat
        from raspi.nodes.logger_node import HB_LOG_PERIOD_NS, LoggerNode

        node = LoggerNode(self.path, topics=["vehicle_state"], image_hz=0)
        t0 = 10_000_000_000
        step = HB_LOG_PERIOD_NS // 10                     # 10Hz
        for i in range(25):                               # 2.5 秒ぶん × 2ノード
            node._on_msg("hb/io", Heartbeat(t_pub=t0 + i * step, node="io", pid=1))
            node._on_msg("hb/stereo", Heartbeat(t_pub=t0 + i * step, node="stereo", pid=2))
        node._on_msg("hb/io", Heartbeat(t_pub=t0 + 25 * step, node="io", pid=99))   # 再起動
        node.close()

        msgs = read_back(self.path)["msgs"]
        self.assertEqual(len(msgs["/hb/io"]), 4)          # 0s・1s・2s・再起動
        self.assertEqual(msgs["/hb/io"][-1][1]["pid"], 99)
        self.assertEqual(len(msgs["/hb/stereo"]), 3)
        self.assertEqual(node.hb_skipped, 2 * 25 - 6)

    def test_pi_health_is_written_only_where_readable(self):
        """`/pi/health` は Pi 本体の値が読める機体でだけ書く。"""
        from raspi.io.pihealth import PiHealth
        from raspi.nodes.logger_node import PI_HEALTH_TOPIC, LoggerNode

        node = LoggerNode(self.path, topics=["vehicle_state"], image_hz=0)
        node._pi = mock.Mock(available=False)
        node._write_pi_health()
        node._pi = mock.Mock(available=True)
        node._pi.read.return_value = PiHealth(available=True, cpu_pct=12.5, cpu_khz=2_400_000,
                                              throttled=0, temp_c=55.0)
        node._write_pi_health()
        node.close()

        msgs = read_back(self.path)["msgs"]
        self.assertEqual(len(msgs[PI_HEALTH_TOPIC]), 1)
        body = msgs[PI_HEALTH_TOPIC][0][1]
        self.assertEqual((body["cpu_pct"], body["temp_c"], body["throttled"]), (12.5, 55.0, 0))
        self.assertIsNone(body["load1"])

    def test_stop_ends_the_run(self):
        import threading

        from raspi.nodes.logger_node import LoggerNode

        node = LoggerNode(self.path, topics=["vehicle_state"], image_hz=0)
        threading.Timer(0.2, node.stop).start()
        node.run()                                        # duration 無しでも止まる
        node.close()
        self.assertTrue(self.path.exists())

    @unittest.skipUnless(_has_jpeg(), "JPEG エンコーダが無い（pip install pillow）")
    def test_images_are_recorded_and_thinned(self):
        """**`.mcap` を作った理由そのもの。** カメラ画像は他のどこにも残らない。

        `ImageRef` は全部残し、**画素を焼くのは `--image-hz` に間引く**という
        作り分けが効いていることまで見る。
        """
        import threading

        import numpy as np

        from raspi.bus import FrameRing, Publisher
        from raspi.msgs import ImageRef
        from raspi.nodes.logger_node import LoggerNode

        ring = FrameRing.create("surge_camtest", 64, 48, "RGB888", n_slots=4)
        node = LoggerNode(self.path, topics=["image/"], image_hz=5)
        pub = Publisher("camera")
        time.sleep(0.3)

        def feed():
            for i in range(30):                           # 30Hz を1秒ぶん
                img = np.zeros((48, 64, 3), dtype=np.uint8)
                img[:, :, 0] = 255                        # 赤（RGB のチャネル0）
                d = ring.write(img.tobytes(), t_capture_ns=time.monotonic_ns(),
                               frame_id=i)
                pub.send("image/front", ImageRef(
                    t_capture=d.t_capture_ns, cam="front", shm_name=d.name,
                    slot=d.slot, ring_seq=d.seq, frame_id=d.frame_id,
                    width=d.width, height=d.height, fmt=d.fmt,
                    stride=d.stride, nbytes=d.nbytes))
                time.sleep(1 / 30)

        threading.Thread(target=feed, daemon=True).start()
        try:
            node.run(duration_s=1.2)
        finally:
            node.close()
            pub.close()
            ring.close()
            ring.unlink()

        msgs = read_back(self.path)["msgs"]
        # 参照は全部、画素は 5Hz ぶんだけ
        self.assertGreaterEqual(len(msgs["/image/front"]), 25)
        self.assertGreaterEqual(len(msgs["/viz/image/front"]), 3)
        self.assertLessEqual(len(msgs["/viz/image/front"]), 8)

        body = msgs["/viz/image/front"][0][1]
        self.assertEqual(body["format"], "jpeg")
        jpg = base64.b64decode(body["data"])
        self.assertEqual(jpg[:2], b"\xff\xd8")            # JPEG の SOI

    @unittest.skipUnless(_has_jpeg(), "JPEG エンコーダが無い（pip install pillow）")
    def test_stereo_pair_is_burned_at_the_same_instant(self):
        """ステレオで同期している間は、右と左を**同じ撮影時刻の組**で焼く（`_pump_stereo`）。

        左のリングが右より1コマ先まで進んでいても、最新どうしではなく同じ瞬間のコマを選ぶ。
        """
        import numpy as np

        from raspi.bus import FrameRing
        from raspi.msgs import ImageRef
        from raspi.nodes.logger_node import STEREO_PAIR_TOL_NS, LoggerNode

        rf = FrameRing.create("surge_sttest_f", 32, 16, "RGB888", n_slots=4)
        rl = FrameRing.create("surge_sttest_l", 32, 16, "RGB888", n_slots=4)
        node = LoggerNode(self.path, topics=["image/"], image_hz=5, stereo_jpeg_quality=95)
        period = 33_333_333
        t0 = 10 * period

        def ref(ring, d, cam, synced=True):
            return ImageRef(t_capture=d.t_capture_ns, cam=cam, shm_name=d.name, slot=d.slot,
                            ring_seq=d.seq, frame_id=d.frame_id, width=d.width, height=d.height,
                            fmt=d.fmt, stride=d.stride, nbytes=d.nbytes, synced=synced)
        try:
            img = np.zeros((16, 32, 3), np.uint8)
            for i in range(3):                            # 右は 3 コマ、左は 4 コマ（1 コマ先）
                df = rf.write(img.tobytes(), t_capture_ns=t0 + i * period + 20_000, frame_id=i)
            for i in range(4):
                dl = rl.write(img.tobytes(), t_capture_ns=t0 + i * period, frame_id=i)
            node._last_ref["front"] = ref(rf, df, "front")
            node._last_ref["left"] = ref(rl, dl, "left")
            node._pump_images()
            node._pump_images()                           # 同じ瞬間は2度焼かない
            self.assertEqual(node.stereo_pairs_written, 1)
            # 同期していなければカメラごとに焼く
            node._last_ref["left"] = ref(rl, dl, "left", synced=False)
            node._next_image_ns.clear()
            node._last_image.clear()
            node._pump_images()
            self.assertEqual(node.stereo_pairs_written, 1)
        finally:
            node.close()
            for r in (rf, rl):
                r.close()
                r.unlink()
        msgs = read_back(self.path)["msgs"]
        tf = [t for t, _ in msgs["/viz/image/front"]]
        tl = [t for t, _ in msgs["/viz/image/left"]]
        self.assertEqual((len(tf), len(tl)), (2, 2))
        # 組の1枚目どうしは同じ瞬間（右の最新 = 2コマ目に合わせ、左の最新 3コマ目ではない）
        self.assertLessEqual(abs(tf[0] - tl[0]), STEREO_PAIR_TOL_NS)
        self.assertEqual(read_back(self.path)["metadata"]["surge"]["stereo_jpeg_quality"], "95")

    @unittest.skipUnless(_has_jpeg(), "JPEG エンコーダが無い（pip install pillow）")
    def test_recreated_shm_is_detected(self):
        """**camera_node を再起動すると共有メモリは作り直される。**

        古い方を掴んだままだと、Linux では unlink 後もマッピングが生きるので
        **エラーも出さずに同じ画像を記録し続ける。** 掴み直せること、
        掴み直した後は新しい中身が読めることまで見る。
        """
        import numpy as np
        from PIL import Image

        from raspi.bus import FrameRing
        from raspi.core.jpeg import STALE_GAP, RingJpeg

        def solid(ch: int):
            a = np.zeros((16, 32, 3), dtype=np.uint8)
            a[:, :, ch] = 255
            return a.tobytes()

        jp = RingJpeg(90)
        old = FrameRing.create("surge_stale", 32, 16, "RGB888", n_slots=4)
        try:
            for i in range(STALE_GAP + 10):            # 書き手を十分進めておく
                old.write(solid(0), t_capture_ns=i + 1, frame_id=i)   # 赤
            got = jp.encode_latest("surge_stale", expect_seq=old.write_seq)
            self.assertIsNotNone(got)
            self.assertEqual(jp.reattached, 0)

            old.unlink()                               # camera_node が落ちた
            new = FrameRing.create("surge_stale", 32, 16, "RGB888", n_slots=4)
            new.write(solid(2), t_capture_ns=999, frame_id=0)         # 青
            try:
                got = jp.encode_latest("surge_stale", expect_seq=new.write_seq)
                self.assertIsNotNone(got)
                self.assertEqual(jp.reattached, 1)     # 掴み直した
                r, g, b = Image.open(io.BytesIO(got[0])).convert("RGB").getpixel((0, 0))
                self.assertGreater(b, 200)             # 新しい方（青）が読めている
                self.assertLess(r, 60)
            finally:
                new.close()
                new.unlink()
        finally:
            jp.close()
            old.close()

    @unittest.skipUnless(_has_jpeg(), "JPEG エンコーダが無い（pip install pillow）")
    def test_failure_reason_is_kept(self):
        """**数だけ数えても原因は分からない。** `errors=448` で時間を溶かした反省。"""
        from raspi.core.jpeg import RingJpeg

        jp = RingJpeg(70)
        self.assertIsNone(jp.encode_latest("surge_does_not_exist"))
        self.assertEqual(jp.errors, 1)
        self.assertIn("FileNotFoundError", jp.last_error)

    @unittest.skipUnless(_has_jpeg(), "JPEG エンコーダが無い（pip install pillow）")
    def test_colors_are_not_swapped(self):
        """**BGR/RGB を取り違えると赤と青が入れ替わる。** 記録では気づきにくい。"""
        import numpy as np
        from PIL import Image

        from raspi.bus import FrameRing
        from raspi.core.jpeg import RingJpeg

        ring = FrameRing.create("surge_camtest2", 32, 16, "RGB888", n_slots=2)
        try:
            img = np.zeros((16, 32, 3), dtype=np.uint8)
            img[:, :, 0] = 255                            # メモリ順 R,G,B の R
            ring.write(img.tobytes(), t_capture_ns=1, frame_id=1)
            got = RingJpeg(90).encode_latest("surge_camtest2")
            self.assertIsNotNone(got)
            r, g, b = Image.open(io.BytesIO(got[0])).convert("RGB").getpixel((0, 0))
            self.assertGreater(r, 200)
            self.assertLess(b, 60)
        finally:
            ring.close()
            ring.unlink()


@requires_mcap
class TestLoggerNodeDiskCheck(unittest.TestCase):
    """`LoggerNode._check_disk_space`（`raspi/rec/logclean.py` の呼び出し側）。"""

    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self._bus = tempfile.TemporaryDirectory()
        self._old = os.environ.get("SURGE_BUS_DIR")
        os.environ["SURGE_BUS_DIR"] = self._bus.name
        self.path = Path(self._td.name) / "t.mcap"

    def tearDown(self):
        if self._old is None:
            os.environ.pop("SURGE_BUS_DIR", None)
        else:
            os.environ["SURGE_BUS_DIR"] = self._old
        self._td.cleanup()
        self._bus.cleanup()

    def test_old_mcap_is_deleted_when_critical(self):
        from unittest import mock

        from raspi.nodes.logger_node import LoggerNode

        old = Path(self._td.name) / "old.mcap"
        old.write_bytes(b"x" * 1000)
        t = time.time() - 1000
        os.utime(old, (t, t))

        # 新しい順に数本は残す決まりなので、消える側が「古い方」になるだけの本数を置く
        for i in range(3):
            p = Path(self._td.name) / f"recent{i}.mcap"
            p.write_bytes(b"x")
            t = time.time() - 200 + i
            os.utime(p, (t, t))

        node = LoggerNode(self.path, topics=["vehicle_state"], image_hz=0)
        try:
            usages = iter([fake_disk_usage(100, 2), fake_disk_usage(100, 10)])
            with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                            side_effect=lambda _p: next(usages)):
                node._check_disk_space()
        finally:
            node.close()

        self.assertFalse(old.exists())
        self.assertTrue(self.path.exists())   # 記録中の自分自身は守られる

    def test_broken_log_is_reopened_once_space_is_back(self):
        """書けなくなったら、空きが戻った時点で新しいファイルに切り替えて記録を続けること。"""
        from unittest import mock

        from raspi.msgs import VehicleState
        from raspi.nodes.logger_node import LoggerNode

        node = LoggerNode(self.path, topics=["vehicle_state"], image_hz=0)
        try:
            node.log._mark_broken(OSError(28, "No space left on device"))
            node._on_msg("vehicle_state", VehicleState(t_capture=time.monotonic_ns()))
            self.assertEqual(node.log.written, 0)
            # まだ空きが無い間は開き直さない
            with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                            return_value=fake_disk_usage(100, 1)):
                node._check_disk_space()
            self.assertEqual(node.reopened, 0)
            with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                            return_value=fake_disk_usage(100, 50)), \
                    mock.patch("raspi.nodes.logger_node.default_mcap_path",
                               return_value=Path(self._td.name) / "next.mcap"):
                node._check_disk_space()
            self.assertEqual(node.reopened, 1)
            self.assertFalse(node.log.broken)
            node._on_msg("vehicle_state", VehicleState(t_capture=time.monotonic_ns()))
            self.assertEqual(node.log.counts["/vehicle_state"], 1)
        finally:
            node.close()
        self.assertEqual(len(read_back(Path(self._td.name) / "next.mcap")["msgs"]["/vehicle_state"]), 1)

    def test_same_frame_is_not_encoded_twice(self):
        """カメラが止まって新しいフレームが来ない間、最後の1枚を焼き直し続けないこと。"""
        from types import SimpleNamespace

        from raspi.nodes.logger_node import LoggerNode

        node = LoggerNode(self.path, topics=["image/"], image_hz=5)
        try:
            calls = []

            def _encode(shm_name, expect_seq=None):
                calls.append(expect_seq)
                return b"\xff\xd8jpg", time.monotonic_ns()
            node._jpeg = SimpleNamespace(encode_latest=_encode, close=lambda: None,
                                         encoded=0, torn=0, errors=0, reattached=0)
            node._last_ref["left"] = SimpleNamespace(shm_name="r", ring_seq=7)
            for _ in range(3):
                node._next_image_ns.clear()               # 間引きの時刻は来たことにする
                node._pump_images()
            self.assertEqual(calls, [7])
            node._last_ref["left"] = SimpleNamespace(shm_name="r", ring_seq=8)
            node._next_image_ns.clear()
            node._pump_images()
            self.assertEqual(calls, [7, 8])
            self.assertEqual(node.images_written, 2)
        finally:
            node.close()

    def test_image_hz_equal_to_camera_rate_keeps_every_frame(self):
        """`image_hz` とカメラの周期が同じとき、到着が数 ms 早いだけで1枚おきに落ちないこと。"""
        from types import SimpleNamespace

        from raspi.nodes.logger_node import LoggerNode

        node = LoggerNode(self.path, topics=["image/"], image_hz=30)
        try:
            node._jpeg = SimpleNamespace(
                encode_latest=lambda shm_name, expect_seq=None: (b"\xff\xd8jpg", 0),
                close=lambda: None, encoded=0, torn=0, errors=0, reattached=0)
            period = int(1e9 / 30)
            clock = [10 * period]
            import raspi.nodes.logger_node as ln
            real = ln.time.monotonic_ns
            ln.time.monotonic_ns = lambda: clock[0]
            try:
                for n in range(60):
                    # 30fps のフレームが ±3ms 揺れて届く
                    clock[0] = (10 + n) * period + (3_000_000 if n % 2 else -3_000_000)
                    node._last_ref["front"] = SimpleNamespace(shm_name="f", ring_seq=n)
                    node._pump_images()
            finally:
                ln.time.monotonic_ns = real
            self.assertEqual(node.images_written, 60)
        finally:
            node.close()

    def test_stdout_with_a_dead_reader_ends_the_run_as_failed(self):
        from raspi.nodes.logger_node import LoggerNode

        node = LoggerNode(self.path, topics=["vehicle_state"], image_hz=0)
        try:
            node.log.path = None                          # 標準出力へ流している扱い
            node.log._mark_broken(BrokenPipeError(32, "Broken pipe"))
            t0 = time.monotonic()
            node.run(duration_s=5)
            self.assertLess(time.monotonic() - t0, 1.0)
            self.assertTrue(node.failed)
        finally:
            node.log.path = self.path
            node.close()

    def test_stdout_mode_skips_the_check(self):
        """`-o -` は SD に何も書かないので、空き容量チェック自体をしないこと。"""
        import io as _io
        import sys as _sys
        from unittest import mock

        from raspi.nodes.logger_node import LoggerNode

        class FakeStdout:
            def __init__(self):
                self.buffer = _io.BytesIO()

        real, _sys.stdout = _sys.stdout, FakeStdout()
        try:
            node = LoggerNode("-", topics=["vehicle_state"], image_hz=0)
            try:
                with mock.patch("raspi.rec.logclean.shutil.disk_usage") as m:
                    node._check_disk_space()
                m.assert_not_called()
            finally:
                node.close()
        finally:
            _sys.stdout = real


if __name__ == "__main__":
    unittest.main()


class TestMcapStartFailureRestoresCameras(unittest.IsolatedAsyncioTestCase):
    """logger_node を起動できなかったら、記録のために起こしたカメラを元へ戻す。"""

    async def test_cameras_are_reevaluated_after_a_failed_start(self):
        from unittest import mock

        from raspi.tests.fakes import idle_recorder
        rec = idle_recorder()
        busy_seen = []
        rec._on_cameras_change = lambda: busy_seen.append(rec.mcap_busy)
        with mock.patch("asyncio.create_subprocess_exec", side_effect=OSError("no python")):
            await rec.mcap_start(image_hz=5.0)
        self.assertIn("起動できない", rec.mcap_error)
        self.assertEqual(busy_seen, [True, False])       # 起こした後、止める側で評価し直した
