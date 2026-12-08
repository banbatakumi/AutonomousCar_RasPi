"""Pi に配ったコードの版（`tools/deploy.sh` が書く `DEPLOYED_VERSION.json`）を読む。

Pi は rsync で配るので `.git` が無く、「どのコードで走ったか」が分からなかった（2026-12-08 の
レビュー C-2: 実機の 33 ファイルが master と食い違っていたのに、Pi 上で確かめる手段が無かった）。
deploy が `git rev-parse HEAD`・未コミットの変更の有無とその差分のハッシュ・時刻を書き、
記録（`raspi/rec/provenance.py`）と GUI の status がここから読む。

Mac（開発機）では deploy しないのでファイルが無い。そのときは git から同じ形を作る。
"""

from __future__ import annotations

import json
import subprocess
from pathlib import Path

__all__ = ["read", "VERSION_FILE"]

ROOT = Path(__file__).resolve().parents[2]
VERSION_FILE = ROOT / "DEPLOYED_VERSION.json"


def _git(root: Path, *args: str) -> str:
    try:
        out = subprocess.run(["git", "-C", str(root), *args], capture_output=True, text=True, timeout=2.0)
        return out.stdout.strip() if out.returncode == 0 else ""
    except (OSError, subprocess.SubprocessError):
        return ""


def read(root: Path = ROOT) -> dict[str, str]:
    """`{"commit", "dirty", "deployed_at", "source"}`（値は文字列）。分からなければ `commit="unknown"`。

    `dirty` は未コミットの変更が無ければ空、あれば差分の短いハッシュ（同じ差分なら同じ値）。
    `source` は `deploy`（Pi に配ったもの）か `git`（その場の作業ツリー）か `unknown`。
    """
    f = root / VERSION_FILE.name
    try:
        d = json.loads(f.read_text(encoding="utf-8"))
        return {"commit": str(d.get("commit", "unknown")), "dirty": str(d.get("dirty", "")),
                "deployed_at": str(d.get("deployed_at", "")), "source": "deploy"}
    except (OSError, ValueError):
        pass
    commit = _git(root, "rev-parse", "--short=12", "HEAD")
    if not commit:
        return {"commit": "unknown", "dirty": "", "deployed_at": "", "source": "unknown"}
    dirty = "dirty" if _git(root, "status", "--porcelain", "--untracked-files=no") else ""
    return {"commit": commit, "dirty": dirty, "deployed_at": "", "source": "git"}
