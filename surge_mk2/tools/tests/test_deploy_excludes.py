"""`tools/deploy_exclude.txt`（deploy の rsync の除外）が、運んではいけない物を全部含んでいるか。

除外を手書きしていたので、Pi が書く `config/signal.json`・操縦トークン `config/secret.txt`・Mac のシム用
`config/sim_params.json`・学習画像 `ml_arrow_yolo/runs/`（実機に 102MB 複製されていた）が漏れていた
（2026-12-08 のレビュー C-3）。deploy は `--delete` で Pi にだけある物を消すので、漏れは「Mac の値で Pi を
上書きする」だけでなく「Pi の状態を消す」事故にもなる。
"""

from __future__ import annotations

import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]          # surge_mk2/
GITIGNORE = ROOT.parent / ".gitignore"
EXCLUDES = ROOT / "tools" / "deploy_exclude.txt"

#: .gitignore で無視しているが Pi へ**運ぶ**もの（Mac で書き出したモデルを Pi が読む）
DEPLOYED_DESPITE_IGNORED = {"/models/"}


def _excludes() -> set[str]:
    return {ln.strip() for ln in EXCLUDES.read_text(encoding="utf-8").splitlines()
            if ln.strip() and not ln.lstrip().startswith("#")}


def _ignored_under_surge() -> set[str]:
    """.gitignore の `surge_mk2/...` の行を、転送元（surge_mk2/）直下に固定した rsync の形にしたもの。"""
    out = set()
    for ln in GITIGNORE.read_text(encoding="utf-8").splitlines():
        ln = ln.split("#", 1)[0].strip() if ln.lstrip().startswith("#") else ln.strip()
        if ln.startswith("surge_mk2/"):
            out.add("/" + ln[len("surge_mk2/"):])
    return out


class DeployExcludesTest(unittest.TestCase):
    def test_everything_gitignored_under_surge_mk2_is_excluded(self):
        excl = _excludes()
        dirs = [e for e in excl if e.startswith("/") and e.endswith("/")]
        missing = {p for p in _ignored_under_surge() - excl - DEPLOYED_DESPITE_IGNORED
                   if not any(p.startswith(d) for d in dirs)}      # ディレクトリごと除外していれば中身も外れる
        self.assertFalse(missing, f"deploy_exclude.txt に無い（Pi へ運ばれ、Pi の物を消す）: {sorted(missing)}")

    def test_machine_state_files_written_by_the_code_are_excluded_and_ignored(self):
        """コードが `REPO_ROOT / "config" / "x.json"` のように書く機械ごとの状態は、除外と .gitignore の両方にある。"""
        pat = re.compile(r'"config"\s*/\s*"([A-Za-z0-9_.-]+\.(?:json|txt))"')
        names = set()
        for py in [*ROOT.glob("raspi/**/*.py"), *ROOT.glob("sim/*.py")]:
            if "tests" in py.parts:
                continue
            names |= set(pat.findall(py.read_text(encoding="utf-8")))
        self.assertIn("signal.json", names, "検出の正規表現が古い（signal.json を拾えていない）")
        excl, ign = _excludes(), _ignored_under_surge()
        for n in sorted(names):
            with self.subTest(n=n):
                self.assertIn(f"/config/{n}", excl)
                self.assertIn(f"/config/{n}", ign)

    def test_models_are_not_excluded(self):
        """Pi の推論ノードが読むモデルは運ぶ（除外すると GUI でモデルを選べない）。"""
        self.assertFalse(any(e.startswith("/models") or e == "models/" for e in _excludes()))


if __name__ == "__main__":
    unittest.main()
