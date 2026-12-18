import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from pilot import Pilot, messages, packet, PREFIX


def button(key, value=True):
    return packet('Pilot_' + key, value)


class PilotTests(unittest.TestCase):
    def setUp(self):
        self.p = Pilot(0)

    def move(self, key, ticks):
        start = self.p.last
        self.assertEqual(self.p.event(key, start), key)
        for i in range(1, ticks + 1):
            self.p.advance(start + i / 10)
        self.assertIsNone(self.p.active)

    def test_step_and_turn(self):
        p = self.p
        self.assertEqual(p.read([button('Pass')], 0), 'Ignored')
        self.assertEqual(p.read([button('Anchor')], 0), 'Anchor')
        self.move('Forward', 20)
        self.move('TurnLeft', 10)
        self.move('Right', 20)
        x, y, a = p.drive.pose
        self.assertAlmostEqual(x, .5 + math.sqrt(.125))
        self.assertAlmostEqual(y, -math.sqrt(.125))
        self.assertAlmostEqual(a, math.pi / 4)
        self.assertTrue(dict(messages(p.output()[-1]))[PREFIX+'Lock'])
        p.read([button('Follow')], 5)
        self.assertFalse(dict(messages(p.output()[-1]))[PREFIX+'Lock'])
        self.assertEqual(tuple(p.drive.pose), (0, 0, 0))

    def test_stop_and_edges(self):
        p = self.p
        p.event('Anchor', 0)
        p.read([button('Forward')], 0)
        self.assertEqual(p.read([button('Back')], .1), 'Ignored')
        self.assertEqual(p.read([button('Right'), button('Stop')], .2), 'Stop')
        self.assertIsNone(p.read([button('Forward'), b'bad', packet('Z', 1.)], .3))
        self.assertIsNone(p.active)
        self.assertAlmostEqual(p.drive.pose[0], .05)
        p.read([button('Forward', False), button('Forward')], .4)
        self.assertEqual(p.active, 'Forward')
        p.advance(2)
        self.assertIsNone(p.active)
        self.assertAlmostEqual(p.drive.pose[0], .05)
        p.read([b'/avatar/change\0\0,s\0\0abc\0'], 2)
        self.assertFalse(p.fixed)

    def test_workspace(self):
        self.p.event('Anchor', 0)
        self.move('Pass', 80)
        self.move('Pass', 80)
        self.assertEqual(self.p.event('Pass', 16), 'Limit')
        self.move('Return', 80)
        self.assertAlmostEqual(self.p.drive.pose[0], 2)
