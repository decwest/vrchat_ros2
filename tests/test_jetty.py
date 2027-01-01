"""Check Jetty regression limits without ROS or an installed simulator."""
import math
import unittest

from jetty.verify import verify


def burger():
    rows = []
    for stage in ['start', 'forward', 'reverse', 'left', 'right']:
        x = .4 if stage == 'forward' else 0.
        yaw = 30. if stage == 'left' else 0.
        rows.append(dict(stage=stage, frames={'scan': 'base_scan'}, hits=1, age_s=.08,
                         center_m=(2.5-x)/math.cos(math.radians(yaw))+.032,
                         world=[x, 0., yaw], tf=[x, 0., yaw], odom=[x, 0., yaw]))
    return rows


class JettyTest(unittest.TestCase):
    def test_valid_burger(self):
        verify('burger', burger())

    def test_missing_strafe(self):
        with self.assertRaisesRegex(ValueError, 'strafe_left'):
            verify('pr2', burger())

    def test_reject_inconsistent_telemetry(self):
        for change in [dict(age_s=.4), dict(center_m=2.532), dict(tf=[0., 0., 0.]),
                       dict(frames={'scan': 'laser_link'}), dict(world=[math.nan, 0., 0.])]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                rows = burger()
                rows[1].update(change)
                verify('burger', rows)
