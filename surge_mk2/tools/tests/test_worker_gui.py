"""補助 GUI の共通の土台（`tools/worker_gui.py`。レビュー VC-4）: 4本の GUI が作れて、作業スレッドの結果が
`queue` 経由で主スレッドの `_handle` に届くこと。画面が作れない環境では飛ばす。"""

import unittest

try:
    import tkinter as tk
    _root = tk.Tk()
    _root.destroy()
    HAVE_TK = True
except Exception:                                   # noqa: BLE001 — 画面が無い CI
    HAVE_TK = False


@unittest.skipUnless(HAVE_TK, "Tk の画面が作れない")
class TestWorkerApps(unittest.TestCase):
    def test_each_app_builds_and_drains(self):
        from tools import mcap_stereo_cloud_gui, mcap_video_gui, run_summary_gui, slam_replay_gui
        from tools.worker_gui import WorkerApp

        for cls in (mcap_video_gui.McapVideoApp, mcap_stereo_cloud_gui.StereoCloudApp,
                    slam_replay_gui.SlamReplayApp, run_summary_gui.RunSummaryApp):
            app = cls()
            try:
                self.assertIsInstance(app, WorkerApp)
                got = []
                app._handle = got.append                 # 届いたイベントだけを見る
                app._start_worker(lambda q: q.put(("finished",)), app._q)
                app._worker.join(2.0)
                self.assertFalse(app._busy())
                app._drain()
                self.assertEqual(got, [("finished",)], cls.__name__)
                if hasattr(app, "text"):
                    app._log("x")
                    self.assertIn("x", app.text.get("1.0", "end"))
            finally:
                app.destroy()


if __name__ == "__main__":
    unittest.main()
