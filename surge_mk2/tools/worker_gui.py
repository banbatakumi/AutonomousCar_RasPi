"""補助 GUI（`mcap_video_gui`・`mcap_stereo_cloud_gui`・`slam_replay_gui`・`run_summary_gui`）の共通の土台。

4本とも「重い処理を作業スレッドで回し、画面は `queue` を `after()` で拾う」同じ作りを書き写していた
（2026-12-08 のレビュー VC-4）。**Tk は主スレッド以外から触ると壊れる**ので、作業スレッドは `queue` に
`(種類, ...)` のタプルを積むだけにし、主スレッドの `_drain` がそれを `_handle` に渡す。画面の作りと
`_handle`（イベントの解釈）は各 GUI が持つ。
"""

from __future__ import annotations

import queue
import threading
import tkinter as tk
from typing import Callable

__all__ = ["WorkerApp", "DRAIN_MS"]

#: `queue` を拾う間隔 [ms]
DRAIN_MS = 100


class WorkerApp(tk.Tk):
    """作業スレッド1本＋`queue`＋ログ欄の土台。サブクラスは `__init__` の最後で `self.after(DRAIN_MS, self._drain)` を
    呼び（画面を作った後に拾い始める）、`_handle` を実装する。ログ欄を使うなら `self.text`（`tk.Text`）を作る。"""

    def __init__(self) -> None:
        super().__init__()
        self._q: queue.Queue = queue.Queue()
        self._worker: threading.Thread | None = None

    # ── 作業スレッド ──

    def _busy(self) -> bool:
        """作業スレッドが動いている間は次を始めない。"""
        return self._worker is not None and self._worker.is_alive()

    def _start_worker(self, target: Callable[..., None], *args) -> None:
        self._worker = threading.Thread(target=target, args=args, daemon=True)
        self._worker.start()

    def _drain(self) -> None:
        try:
            while True:
                self._handle(self._q.get_nowait())
        except queue.Empty:
            pass
        self.after(DRAIN_MS, self._drain)

    def _handle(self, ev: tuple) -> None:            # pragma: no cover - サブクラスが実装する
        raise NotImplementedError

    # ── ログ欄 ──

    def _log(self, s: str) -> None:
        """`self.text`（読み取り専用にしておく）の末尾に1行足して見える所へ送る。"""
        self.text.configure(state="normal")
        self.text.insert("end", s + "\n")
        self.text.see("end")
        self.text.configure(state="disabled")
