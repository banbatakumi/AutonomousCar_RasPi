"""GUI → Pi の制御 JSON（`{"type": "cmd", ...}`）のキーの突き合わせ（レビュー VC-8）。

バスのメッセージ型は `config/gen_msgs.py` で TS を生成しているが、制御 JSON（GUI の `CmdOut`）は
GUI にしか無い手書きの型で、Python 側（`telemetry_node._decode_cmd` の `m.get(...)`）と照合されていない。
片方だけ改名すると `m.get()` の既定値に落ち、黙って制動力が 0・トグルが OFF になる。

    python3 -m pytest raspi/tests/test_cmd_json_keys.py
"""

from __future__ import annotations

import re
import unittest
from pathlib import Path

from raspi.nodes import telemetry_node as tn

TYPES_TS = Path(__file__).resolve().parents[2] / "gui" / "src" / "types.ts"


def cmd_out_keys(text: str) -> set[str]:
    """`export type CmdOut = { ... }` の直下のキー（JSDoc の中身は見ない）。"""
    m = re.search(r"^export type CmdOut = \{\n(.*?)^\}", text, re.S | re.M)
    if m is None:
        raise AssertionError("gui/src/types.ts に `export type CmdOut = {` が見つからない")
    return set(re.findall(r"^  (\w+)\??:", m.group(1), re.M))


class _Spy(dict):
    """`get` で引かれたキーを覚える dict。"""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.asked: set[str] = set()

    def get(self, key, default=None):
        self.asked.add(key)
        return super().get(key, default)

    def __getitem__(self, key):
        self.asked.add(key)
        return super().__getitem__(key)


class TestCmdJsonKeys(unittest.TestCase):
    def test_decode_cmd_reads_exactly_the_declared_keys(self):
        srv = tn.TelemetryServer.__new__(tn.TelemetryServer)
        srv.controller_name = "x"
        m = _Spy({"type": "cmd"})
        srv._decode_cmd(m)
        self.assertEqual(m.asked, set(tn.CMD_JSON_KEYS))

    @unittest.skipUnless(TYPES_TS.is_file(), "gui/src が無い（Pi には配らない）")
    def test_gui_cmd_out_has_the_same_keys(self):
        gui = cmd_out_keys(TYPES_TS.read_text(encoding="utf-8"))
        want = set(tn.CMD_JSON_KEYS) | {"type"}
        self.assertEqual(gui - want, set(), "GUI だけにあるキー（Pi が読まない）")
        self.assertEqual(want - gui, set(), "Pi だけが読むキー（GUI が送らない＝既定値に落ちる）")

    def test_the_parser_sees_a_renamed_key(self):
        text = "export type CmdOut = {\n  type: 'cmd'\n  /** x */\n  brake_nm?: number\n}\n"
        self.assertEqual(cmd_out_keys(text), {"type", "brake_nm"})


if __name__ == "__main__":
    unittest.main()
