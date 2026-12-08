"""`raspi/tools/armed_check.py`（deploy が再起動の前に ARM 中かを見る）。"""

import unittest

from raspi.msgs.types import VehicleState
from raspi.tools.armed_check import is_armed


class IsArmedTest(unittest.TestCase):
    def test_disarmed_is_not_armed(self):
        self.assertFalse(is_armed(VehicleState()))

    def test_armed_flag_or_driving_mode_counts(self):
        self.assertTrue(is_armed(VehicleState(armed=True)))
        self.assertTrue(is_armed(VehicleState(mode=2)))      # AUTO（MD の起動待ちで armed がまだ偽でも）


if __name__ == "__main__":
    unittest.main()
