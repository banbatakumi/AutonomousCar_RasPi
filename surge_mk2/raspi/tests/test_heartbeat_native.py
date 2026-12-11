"""E-Stop ハートビートの C 版（`raspi/io/heartbeat_native`）の試験。GPIO は開かない（`gpio=None`）。

安全機構なので「動くこと」に加えて「止まるべきときに止まること」と、
**Python 版で起きた不具合（GIL を握られるとトグルが止まる）が起きないこと**を見る。
コンパイラが無い環境では飛ばす（io_node は Python 版に戻る）。
"""

from __future__ import annotations

import json
import time
import unittest

from raspi.io.heartbeat_native import NativeHeartbeat, load, load_error


def _kick_for(hb: NativeHeartbeat, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        hb.kick()
        time.sleep(0.005)


@unittest.skipIf(load() is None, f"heartbeat_native をビルドできない: {load_error()}")
class TestNativeHeartbeat(unittest.TestCase):
    def test_toggles_while_kicked(self):
        hb = NativeHeartbeat(None, rt_priority=None)
        hb.start()
        _kick_for(hb, 0.2)
        self.assertTrue(hb.alive)
        hb.stop()
        # 100Hz = 5ms ごと。0.2 秒なら 40 本前後（CI の揺れを見て下限だけ）
        self.assertGreater(hb.stats.edges, 20)

    def test_stops_when_kick_stops_and_counts_the_gap(self):
        """kick が途切れたら C 側が波形を止める（メインループの死の検出）。復帰した間隔は 50ms 以上に数える。"""
        hb = NativeHeartbeat(None, rt_priority=None, kick_timeout_s=0.05)
        hb.start()
        _kick_for(hb, 0.05)
        time.sleep(0.2)                     # kick しない
        self.assertFalse(hb.alive)
        frozen = hb.stats.edges
        time.sleep(0.05)
        self.assertEqual(hb.stats.edges, frozen, "止めている間にエッジが出た")
        self.assertGreaterEqual(hb.stats.stalls, 1)
        _kick_for(hb, 0.05)
        self.assertTrue(hb.alive)
        hb.stop()
        self.assertGreaterEqual(hb.stats.gaps_over_estop, 1)

    def test_keeps_toggling_while_python_holds_the_gil(self):
        """★ Python 版の不具合の再発防止。メインスレッドが GIL を握ったままの重い処理
        （大きな JSON 化）をしても、C のスレッドはトグルを続ける。kick は処理の合間にだけ打つ。"""
        big = {f"k{i}": list(range(60)) for i in range(40000)}
        hb = NativeHeartbeat(None, rt_priority=None, kick_timeout_s=1.0)
        hb.start()
        held = 0.0
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            hb.kick()
            t = time.monotonic()
            json.dumps(big)                 # C の実装で GIL を握ったまま数十 ms
            held = max(held, time.monotonic() - t)
        hb.stop()
        self.assertGreater(held, 0.02, "GIL を握る時間が短すぎて試験になっていない")
        self.assertLess(hb.stats.max_gap_ns / 1e6, held * 1e3 * 0.5,
                        f"GIL を握っている間（最大 {held * 1e3:.0f}ms）にトグルが止まった")

    def test_stats_survive_stop(self):
        """終了時のログ（io_node の heartbeat_stop）は止めた後に統計を読む。"""
        hb = NativeHeartbeat(None, rt_priority=None)
        hb.start()
        _kick_for(hb, 0.05)
        hb.stop()
        self.assertGreater(hb.stats.edges, 0)
        self.assertFalse(hb.alive)
        hb.stop()                           # 何度呼んでもよい

    def test_rt_is_none_when_not_requested(self):
        hb = NativeHeartbeat(None, rt_priority=None)
        hb.start()
        self.assertTrue(hb.rt_ready.wait(1.0))
        self.assertIsNone(hb.rt)
        hb.stop()

    def test_as_dict_has_the_same_keys_as_python_version(self):
        hb = NativeHeartbeat(None, rt_priority=None)
        hb.start()
        _kick_for(hb, 0.03)
        hb.stop()
        d = hb.stats.as_dict()
        for k in ("edges", "skipped", "stalls", "max_late_ms", "late_hist", "max_gap_ms",
                  "gaps_over_20ms", "gaps_over_50ms"):
            self.assertIn(k, d)


if __name__ == "__main__":
    unittest.main()
