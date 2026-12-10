"""`raspi/tools/control_params_check.py`（deploy --restart-io の後に `[control]` が STM32 に入ったかを見る）。"""

import io
import unittest
from contextlib import redirect_stdout
from unittest import mock

from raspi.msgs.types import TOPIC_DIAG_LINK, LinkDiag
from raspi.tools import control_params_check


class _FakeSub:
    """`poll` のたびに statuses を 1 つずつ流す。尽きたら何も流さない。"""

    def __init__(self, diags):
        self._diags = list(diags)

    def __call__(self, topics):
        return self

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False

    def poll(self, timeout_ms=0):
        return [(TOPIC_DIAG_LINK, self._diags.pop(0))] if self._diags else []


def _run(diags, timeout="0.3"):
    with mock.patch("raspi.bus.zbus.Subscriber", _FakeSub(diags)), redirect_stdout(io.StringIO()) as out:
        rc = control_params_check.main(["--timeout", timeout])
    return rc, out.getvalue()


class ControlParamsCheckTest(unittest.TestCase):
    def test_waits_through_pending_until_ok(self):
        rc, out = _run([LinkDiag(control_params_status="pending"),
                        LinkDiag(control_params_status="ok", control_params={"enc_left_lo": 0.001})])
        self.assertEqual(rc, 0)
        self.assertIn("適用済み", out)

    def test_mismatch_fails_with_problems(self):
        rc, out = _run([LinkDiag(control_params_status="mismatch", control_params_problems=["enc_left_hi を丸めた"])])
        self.assertEqual(rc, 1)
        self.assertIn("enc_left_hi を丸めた", out)

    def test_stuck_pending_or_silent_is_undecided(self):
        self.assertEqual(_run([LinkDiag(control_params_status="pending")])[0], 2)
        self.assertEqual(_run([])[0], 2)


if __name__ == "__main__":
    unittest.main()
