"""`ml_common/calib.py`（記録の校正値。レビュー B-12）・`augment.py`（共通の拡張。VC-4）・`train_utils` の
記録単位の分割と best.pt の扱い（B-14）のテスト。"""

import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # surge_mk2/

import numpy as np  # noqa: E402

from ml_common import augment, calib  # noqa: E402
from ml_common.train_utils import ensure_best, pick_val_groups, reset_best  # noqa: E402
from raspi.core.vehicle import Vehicle  # noqa: E402


def _cv(max_steer=0.4, link=(0.5, 0.1), w=640, fx=300.0, source=calib.SOURCE_RECORDED):
    return {"source": source, "image_w": w, "fx_px": fx, "fx_px_left": fx + 2, "max_steer": max_steer,
            "steer_link": list(link)}


class TestResolve(unittest.TestCase):
    def test_uses_recorded_values_only(self):
        cal = calib.resolve({"a": _cv(fx=300), "b": _cv(fx=310)}, assume_current=False, image_w=640)
        self.assertEqual((cal.max_steer, cal.steer_link), (0.4, (0.5, 0.1)))
        self.assertAlmostEqual(cal.fx_px, 305.0)
        self.assertEqual(cal.assumed, [])
        self.assertEqual(cal.warnings, [])

    def test_missing_calib_stops_without_flag(self):
        with self.assertRaises(calib.CalibError) as e:
            calib.resolve({"a": _cv(), "old": None}, assume_current=False)
        self.assertIn("old", str(e.exception))
        self.assertIn(calib.ASSUME_FLAG, str(e.exception))

    def test_current_toml_source_counts_as_missing(self):
        with self.assertRaises(calib.CalibError):
            calib.resolve({"a": _cv(source=calib.SOURCE_CURRENT)}, assume_current=False)

    def test_flag_fills_with_current_toml_and_warns(self):
        v = Vehicle()
        cv = calib.calib_values(v, 640)
        cal = calib.resolve({"a": dict(cv), "old": None}, assume_current=True, image_w=640, current_vehicle=v)
        self.assertEqual(cal.assumed, ["old"])
        self.assertEqual(len(cal.warnings), 1)
        self.assertEqual(cal.per_record["old"]["source"], calib.SOURCE_CURRENT)
        self.assertAlmostEqual(cal.max_steer, v.max_steer)

    def test_disagreeing_steer_or_width_stops(self):
        with self.assertRaises(calib.CalibError):
            calib.resolve({"a": _cv(), "b": _cv(link=(0.5, 0.2))}, assume_current=False)
        with self.assertRaises(calib.CalibError):
            calib.resolve({"a": _cv(), "b": _cv(max_steer=0.5)}, assume_current=False)
        with self.assertRaises(calib.CalibError):
            calib.resolve({"a": _cv(w=640), "b": _cv(w=320)}, assume_current=False)
        with self.assertRaises(calib.CalibError):
            calib.resolve({"a": _cv(w=640)}, assume_current=False, image_w=320)

    def test_recorded_vehicle_reads_provenance(self):
        from raspi.rec.mcap_log import McapLog

        root = Path(__file__).resolve().parents[2]
        text = (root / "config" / "vehicle.toml").read_text(encoding="utf-8").replace(
            "\nmax_steer =", "\nmax_steer = 0.31\n#max_steer =", 1)
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "r.mcap"
            with McapLog(p, t0_mono_ns=0, t0_unix_ns=0) as log:
                log.add_metadata("provenance", {"vehicle_toml": text})
            cv = calib.calib_for_recording(p, 640)
            self.assertAlmostEqual(cv["max_steer"], 0.31)           # 今の toml ではなく記録の値
            q = Path(d) / "old.mcap"
            with McapLog(q, t0_mono_ns=0, t0_unix_ns=0):
                pass
            self.assertIsNone(calib.calib_for_recording(q, 640))


class TestAugment(unittest.TestCase):
    def test_flip_swaps_then_mirrors(self):
        r = np.arange(12, dtype=np.uint8).reshape(1, 4, 3)
        l_ = r + 100
        fr, fl = augment.flip_pair([r, l_])
        np.testing.assert_array_equal(fr, l_[:, ::-1])
        np.testing.assert_array_equal(fl, r[:, ::-1])

    def test_brightness_draws_gain_then_bias_and_is_shared(self):
        x = np.full((2, 2, 3), 100, np.uint8)
        np.random.seed(3)
        a, b = augment.brightness_jitter([x, x])
        np.random.seed(3)
        gain = 1.0 + np.random.uniform(-augment.CONTRAST, augment.CONTRAST)
        bias = np.random.uniform(-augment.BRIGHTNESS, augment.BRIGHTNESS)
        np.testing.assert_allclose(a, np.clip(100 * gain + bias, 0, 255))
        np.testing.assert_array_equal(a, b)

    def test_photo_pair_same_disturbance_and_no_draw_when_off(self):
        rng = np.random.default_rng(0)
        x = rng.integers(0, 255, (16, 24, 3), dtype=np.uint8)
        np.random.seed(1)
        a, b = augment.photo_pair([x, x.copy()], 1.0)
        np.testing.assert_array_equal(a, b)
        np.random.seed(1)
        augment.photo_pair([x], 0.0)
        self.assertEqual(np.random.randint(0, 2**31), np.random.RandomState(1).randint(0, 2**31))


class TestPickValGroups(unittest.TestCase):
    def test_close_to_ratio_and_keeps_train(self):
        sizes = {"a": 900, "b": 50, "c": 60, "d": 40}
        val = pick_val_groups(sizes, val_ratio=0.2)
        n = sum(sizes[k] for k in val)
        self.assertTrue(val and len(val) < len(sizes))
        self.assertLess(n / sum(sizes.values()), 0.5)               # 900 の記録を丸ごと検証にしない
        self.assertEqual(val, pick_val_groups(sizes, val_ratio=0.2))  # 決まった組

    def test_single_or_zero(self):
        self.assertEqual(pick_val_groups({"a": 10}, val_ratio=0.2), set())
        self.assertEqual(pick_val_groups({"a": 10, "b": 10}, val_ratio=0.0), set())
        self.assertEqual(len(pick_val_groups({"a": 10, "b": 10}, val_ratio=0.9)), 1)


class TestBestFile(unittest.TestCase):
    def test_reset_and_ensure(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d)
            (out / "best.pt").write_text("old run")
            reset_best(out)
            self.assertFalse((out / "best.pt").exists())
            (out / "last.pt").write_text("last")
            self.assertTrue(ensure_best(out))
            self.assertEqual((out / "best.pt").read_text(), "last")
            self.assertFalse(ensure_best(out))


if __name__ == "__main__":
    unittest.main()
