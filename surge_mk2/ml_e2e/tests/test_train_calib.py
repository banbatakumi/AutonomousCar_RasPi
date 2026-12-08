"""`ml_e2e/train.py` の校正値の扱い（記録の値だけ・無ければ止める。レビュー B-12）と、検証が全エポック NaN の
ときに前の run の best.pt を読まないこと（B-14）のテスト。"""

import argparse
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # surge_mk2/

import torch  # noqa: E402

from ml_common import calib  # noqa: E402
from ml_e2e import train as T  # noqa: E402

K = 4


class _Tiny(torch.nn.Module):
    """経路点 0・不確かさ b=1 を出す最小のモデル（学習ループの配線だけを見る）。"""

    def __init__(self):
        super().__init__()
        self.w = torch.nn.Parameter(torch.zeros(4 * K))
        self.register_buffer("base", torch.cat([torch.zeros(3 * K), torch.ones(K)]))

    def forward(self, image, second, state, avail):
        return (self.w + self.base).expand(image.shape[0], -1)


def _batches(pt_ok: float, n=4):
    return [{"image": torch.zeros(n, 1), "lidar": torch.zeros(n, 1), "state": torch.zeros(n, 3),
             "path": torch.zeros(n, K, 2), "path_v": torch.zeros(n, K), "pt_ok": torch.full((n, K), pt_ok),
             "v_ok": torch.ones(n)}]


class TestFitNaN(unittest.TestCase):
    def test_all_nan_validation_uses_last_not_old_best(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d)
            torch.save({"w": torch.full((4 * K,), 7.0)}, out / "best.pt")      # 前の run の重み
            args = SimpleNamespace(lr=1e-3, epochs=2, out=out, drop_image=0.0, drop_state=0.0, w_v=1.0)
            model = _Tiny()
            written = {}
            T.fit(model, _batches(1.0), _batches(0.0), "cpu", SimpleNamespace(k=K, speed_ref=1.0), 1.0, 0.25, args,
                  second="lidar", second_label="点群", drop_second=0.0, write_config=lambda **e: written.update(e))
            best = torch.load(out / "best.pt")
            last = torch.load(out / "last.pt")
            torch.testing.assert_close(best["w"], last["w"])
            self.assertFalse(torch.allclose(best["w"], torch.full((4 * K,), 7.0)))
            self.assertEqual(written["best"], {})


class TestResolveCalib(unittest.TestCase):
    def _args(self, assume=False):
        ap = argparse.ArgumentParser()
        calib.add_assume_arg(ap)
        return ap.parse_args([calib.ASSUME_FLAG] if assume else [])

    def test_stops_without_recorded_calib(self):
        meta = {"records": {"a": {"calib_values": None, "calib": "無し"}}}
        self.assertIsNone(T.resolve_calib(meta, ["a"], self._args(), image_w=640))
        cal = T.resolve_calib(meta, ["a"], self._args(assume=True), image_w=640)
        self.assertEqual(cal.assumed, ["a"])

    def test_old_stereo_record_source_from_info(self):
        cv = {"image_w": 640, "fx_px": 300.0, "fx_px_left": 300.0, "max_steer": 0.4, "steer_link": [0.5, 0.1]}
        meta = {"records": {"a": {"calib_values": cv, "calib": calib.SOURCE_CURRENT},
                            "b": {"calib_values": cv, "calib": calib.SOURCE_RECORDED}}}
        self.assertIsNone(T.resolve_calib(meta, ["a", "b"], self._args()))
        self.assertIsNotNone(T.resolve_calib(meta, ["b"], self._args()))


if __name__ == "__main__":
    unittest.main()
