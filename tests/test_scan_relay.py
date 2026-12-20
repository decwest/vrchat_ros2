from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from scan_relay import filtered, messages, packet


class RelayTest(unittest.TestCase):
    def test_only_valid_rays(self):
        ray = packet("R18_Ratio", .4)
        self.assertEqual(list(filtered(ray)), [ray])
        for data in (b'bad', packet('X', .1), packet('R19_Ratio', .2),
                     packet('R09_Ratio', True), packet('R00_Ratio', 1.1)):
            self.assertEqual(list(filtered(data)), [])

    def test_anonymous_reset(self):
        data = b'/avatar/change\0\0,s\0\0private\0'
        result, = filtered(data)
        self.assertEqual(list(messages(result)), [('/avatar/change', True)])

    def test_session_feedback_is_opt_in(self):
        for key in ("External", "Lock"):
            data = packet(key, True)
            self.assertFalse(list(filtered(data)))
            self.assertEqual(list(filtered(data, feedback=True)), [data])
        for data in (packet("X", .2), packet("External", 1.), packet("OSC", True)):
            self.assertFalse(list(filtered(data, feedback=True)))
