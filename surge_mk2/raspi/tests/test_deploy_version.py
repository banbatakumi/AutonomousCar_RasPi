"""`raspi/core/deploy_version.py`（deploy が書いた版を読む。記録と GUI が「どのコードで走ったか」を知る）。"""

import json
import tempfile
import unittest
from pathlib import Path

from raspi.core.deploy_version import read


class DeployVersionTest(unittest.TestCase):
    def test_reads_the_file_written_by_deploy(self):
        with tempfile.TemporaryDirectory() as d:
            (Path(d) / "DEPLOYED_VERSION.json").write_text(json.dumps(
                {"commit": "abc123", "dirty": "9f8e", "deployed_at": "2026-12-08T10:00:00+09:00"}))
            v = read(Path(d))
        self.assertEqual(v, {"commit": "abc123", "dirty": "9f8e",
                             "deployed_at": "2026-12-08T10:00:00+09:00", "source": "deploy"})

    def test_without_file_or_git_it_is_unknown(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(read(Path(d))["commit"], "unknown")

    def test_broken_file_falls_back_instead_of_raising(self):
        """壊れたファイルで記録の開始や GUI の status を止めない。"""
        with tempfile.TemporaryDirectory() as d:
            (Path(d) / "DEPLOYED_VERSION.json").write_text("{")
            self.assertIn("commit", read(Path(d)))


if __name__ == "__main__":
    unittest.main()
