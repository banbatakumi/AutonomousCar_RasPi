"""`raspi/rec/logclean.py`（ディスク空き容量監視・世代管理の自動削除）の単体テスト。

`shutil.disk_usage` を差し替えて容量を偽装する（実ディスクの空きに依存しない）。

    python3 -m unittest discover -s raspi/tests -t .
"""

from __future__ import annotations

import os
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock


from raspi.rec import logclean
from raspi.tests.fakes import fake_disk_usage


class TempDirCase(unittest.TestCase):
    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.tmp = Path(self._td.name)

    def tearDown(self):
        self._td.cleanup()

    def _touch(self, name: str, age_s: float = 0.0, size: int = 1000) -> Path:
        """`age_s` 秒前の mtime を持つファイルを作る（大きいほど古い＝先に消える）。"""
        p = self.tmp / name
        p.write_bytes(b"x" * size)
        t = time.time() - age_s
        os.utime(p, (t, t))
        return p


class TestDiskFreePct(TempDirCase):
    def test_matches_shutil_disk_usage(self):
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        return_value=fake_disk_usage(100, 40)):
            self.assertAlmostEqual(logclean.disk_free_pct(self.tmp), 40.0)


class TestCheckDiskNoAction(TempDirCase):
    def test_plenty_of_space_does_nothing(self):
        self._touch("a.sfl")
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        return_value=fake_disk_usage(100, 50)):
            status = logclean.check_disk(self.tmp)
        self.assertFalse(status.warned)
        self.assertEqual(status.deleted, [])
        self.assertAlmostEqual(status.free_pct, 50.0)
        self.assertTrue((self.tmp / "a.sfl").exists())

    def test_disk_usage_failure_reports_error_and_free_pct_100(self):
        """空き容量すら取れない環境（パス不在等）では、削除しない側に倒す。"""
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        side_effect=OSError("no such path")):
            status = logclean.check_disk(self.tmp / "does_not_exist")
        self.assertIsNotNone(status.error)
        self.assertEqual(status.free_pct, 100.0)
        self.assertEqual(status.deleted, [])


class TestCheckDiskWarn(TempDirCase):
    def test_below_warn_but_above_critical_only_warns(self):
        self._touch("a.sfl")
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        return_value=fake_disk_usage(100, 10)):   # 10% free
            status = logclean.check_disk(self.tmp, warn_free_pct=15.0,
                                         critical_free_pct=5.0)
        self.assertTrue(status.warned)
        self.assertEqual(status.deleted, [])
        self.assertTrue((self.tmp / "a.sfl").exists())


class TestCheckDiskGenerationalDelete(TempDirCase):
    def test_deletes_oldest_first_until_back_above_critical(self):
        """世代管理: mtime の古い順に消し、critical を上回った時点で止まること。"""
        old = self._touch("old.sfl", age_s=300)
        mid = self._touch("mid.sfl", age_s=200)
        new = self._touch("new.sfl", age_s=100)

        # 1回目の disk_usage 呼び出しは 3% free（critical=5% を下回る）。
        # 削除のたびに再計算し、2回消した時点で 6% に回復したことにする
        usages = iter([
            fake_disk_usage(100, 3),     # 開始判定
            fake_disk_usage(100, 4),     # old.sfl 削除後もまだ足りない
            fake_disk_usage(100, 6),     # mid.sfl 削除後に critical を上回る
        ])
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        side_effect=lambda _p: next(usages)):
            status = logclean.check_disk(self.tmp, warn_free_pct=15.0,
                                         critical_free_pct=5.0, keep_newest=0)

        self.assertTrue(status.warned)
        self.assertEqual(status.deleted, ["old.sfl", "mid.sfl"])
        self.assertFalse(old.exists())
        self.assertFalse(mid.exists())
        self.assertTrue(new.exists())
        self.assertAlmostEqual(status.free_pct, 6.0)
        self.assertGreater(status.freed_bytes, 0)

    def test_protected_path_is_never_deleted(self):
        """記録中の `.sfl` は世代管理の対象から外れること。"""
        active = self._touch("active.sfl", age_s=500)   # 一番古いが記録中
        self._touch("mid.sfl", age_s=200)

        usages = iter([fake_disk_usage(100, 2), fake_disk_usage(100, 6)])
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        side_effect=lambda _p: next(usages)):
            status = logclean.check_disk(self.tmp, critical_free_pct=5.0, keep_newest=0,
                                         protect={active})

        self.assertEqual(status.deleted, ["mid.sfl"])
        self.assertTrue(active.exists())

    def test_stops_at_max_delete_even_if_still_critical(self):
        """暴走防止: 1回の呼び出しでの削除数に上限があること。"""
        for i in range(5):
            self._touch(f"f{i}.sfl", age_s=100 - i)

        # 消すたびに少しずつ空くが、最後まで critical のまま
        usages = iter(fake_disk_usage(100, 1 + 0.1 * i) for i in range(10))
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        side_effect=lambda _p: next(usages)):
            status = logclean.check_disk(self.tmp, critical_free_pct=5.0, keep_newest=0,
                                         max_delete=2)

        self.assertEqual(len(status.deleted), 2)
        self.assertFalse(status.stalled)

    def test_stops_when_deleting_does_not_free_space(self):
        """消しても空きが増えない（原因がログ以外）のが `STALL_STREAK` 回続いたら打ち切ること。
        30秒ごとに呼ばれるので、打ち切らないと数分で全ログを消し切る。"""
        for i in range(6):
            self._touch(f"f{i}.sfl", age_s=500 - i)
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        return_value=fake_disk_usage(100, 1)):
            status = logclean.check_disk(self.tmp, critical_free_pct=5.0, keep_newest=0)
        self.assertEqual(status.deleted, [f"f{i}.sfl" for i in range(logclean.STALL_STREAK)])
        self.assertTrue(status.stalled)

    def test_a_concurrent_write_does_not_stop_the_cleanup(self):
        """★ 消した直後に、同時に書いている記録が空きを食っても（1回だけ減る）打ち切らない。
        以前は1回で `stalled` になり、空きが戻らないまま次の呼び出しを待っていた。"""
        for i in range(4):
            self._touch(f"f{i}.sfl", age_s=500 - i)
        # 最初の1本の後は書き込みに食われて減り、その後は消すたびに空く
        usages = iter([fake_disk_usage(100, 2.0), fake_disk_usage(100, 1.9),
                       fake_disk_usage(100, 3.0), fake_disk_usage(100, 6.0)])
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        side_effect=lambda _p: next(usages)):
            status = logclean.check_disk(self.tmp, critical_free_pct=5.0, keep_newest=0)
        self.assertFalse(status.stalled)
        self.assertEqual(status.deleted, ["f0.sfl", "f1.sfl", "f2.sfl"])
        self.assertAlmostEqual(status.free_pct, 6.0)

    def test_newest_files_are_kept(self):
        """新しい順に `keep_newest` 本は、空きが戻らなくても消さないこと。"""
        for i in range(5):
            self._touch(f"f{i}.sfl", age_s=500 - i)
        usages = iter(fake_disk_usage(100, 1 + 0.1 * i) for i in range(10))
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        side_effect=lambda _p: next(usages)):
            status = logclean.check_disk(self.tmp, critical_free_pct=5.0, keep_newest=3)
        self.assertEqual(status.deleted, ["f0.sfl", "f1.sfl"])
        self.assertEqual(sorted(p.name for p in self.tmp.iterdir()),
                         ["f2.sfl", "f3.sfl", "f4.sfl"])

    def test_recently_written_file_is_not_deleted(self):
        """他のプロセスが記録中のファイル（mtime が新しい）は、`protect` に無くても消さないこと。"""
        self._touch("old.sfl", age_s=500)
        self._touch("being_written.mcap", age_s=2)
        usages = iter(fake_disk_usage(100, 1 + 0.1 * i) for i in range(10))
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        side_effect=lambda _p: next(usages)):
            status = logclean.check_disk(self.tmp, critical_free_pct=5.0, keep_newest=0)
        self.assertEqual(status.deleted, ["old.sfl"])
        self.assertTrue((self.tmp / "being_written.mcap").exists())

    def test_only_sfl_and_mcap_are_candidates(self):
        """記録以外のファイル（設定等）には触らないこと。"""
        self._touch("config.json", age_s=1000)
        sfl = self._touch("a.sfl", age_s=500)

        usages = iter([fake_disk_usage(100, 2), fake_disk_usage(100, 10)])
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        side_effect=lambda _p: next(usages)):
            status = logclean.check_disk(self.tmp, critical_free_pct=5.0, keep_newest=0)

        self.assertEqual(status.deleted, ["a.sfl"])
        self.assertFalse(sfl.exists())
        self.assertTrue((self.tmp / "config.json").exists())

    def test_mcap_files_are_also_candidates(self):
        self._touch("old.mcap", age_s=500)
        usages = iter([fake_disk_usage(100, 2), fake_disk_usage(100, 10)])
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        side_effect=lambda _p: next(usages)):
            status = logclean.check_disk(self.tmp, critical_free_pct=5.0, keep_newest=0)
        self.assertEqual(status.deleted, ["old.mcap"])

    def test_mcap_repair_backups_are_also_candidates(self):
        """`mcap_repair --inplace` の `.mcap.bak` も世代管理の対象（残り続けて空きを食わない）。"""
        self._touch("old.mcap.bak", age_s=500)
        usages = iter([fake_disk_usage(100, 2), fake_disk_usage(100, 10)])
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        side_effect=lambda _p: next(usages)):
            status = logclean.check_disk(self.tmp, critical_free_pct=5.0, keep_newest=0)
        self.assertEqual(status.deleted, ["old.mcap.bak"])

    def test_no_candidates_left_still_reports_warned(self):
        """消せるものが無くても crash せず、warned だけ立てて終わること。"""
        with mock.patch("raspi.rec.logclean.shutil.disk_usage",
                        return_value=fake_disk_usage(100, 1)):
            status = logclean.check_disk(self.tmp, critical_free_pct=5.0, keep_newest=0)
        self.assertTrue(status.warned)
        self.assertEqual(status.deleted, [])


if __name__ == "__main__":
    unittest.main()
