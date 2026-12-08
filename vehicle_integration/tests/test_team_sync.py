import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'hybrid'))
from team_sync import ROBOTS, TeamSync


class ClockAndFeedback(unittest.TestCase):
    def setUp(self):
        self.sync = TeamSync(use_cloud=True)
        self.ok = dict.fromkeys(ROBOTS, True)
        self.data(100.)

    def data(self, now, maps=True):
        for robot in ROBOTS:
            for key in ('points', 'scan'):
                self.sync.observe(f'{robot}/{key}', now, now)
            self.sync.odometry(robot, now, now, 0., 0.)
            if maps:
                self.sync.observe_map(robot, now, now)
        self.sync.observe_map('world', now if maps else 100., now)
        self.sync.observe('octomap', now, now)

    def check(self, now):
        return self.sync.check(now, self.ok, self.ok)

    def test_time_skew_and_recovery_generation(self):
        self.assertEqual(self.check(100.), [])
        self.assertFalse(self.sync.allow_command(99.99, 100.))
        self.assertTrue(self.sync.allow_command(100., 100.01))
        self.sync.observe('robot2/odom', 100.4, 100.4)
        self.assertIn('odom/capture_skew', self.check(100.4))
        self.assertFalse(self.sync.allow_command(100.4, 100.4))
        self.data(100.42)
        self.assertEqual(self.check(100.42), [])
        self.assertFalse(self.sync.allow_command(100.4, 100.42))

    def test_map_retained_while_parked_but_not_when_driving(self):
        self.data(110., maps=False)
        self.assertEqual(self.check(110.), [])
        self.sync.odometry('robot1', 110.01, 110.01, .8, 0.)
        self.assertIn('robot1/SLAM_update', self.check(110.01))
        self.sync.observe_map('robot1', 110.01, 110.01)
        self.assertEqual(self.check(110.01), [])
        self.assertIn('world/map_stream', self.check(114.2))

    def test_external_odometry_cannot_replace_vehicle_feedback(self):
        self.sync.require_cav = True
        self.assertIn('robot1/cav/state_feedback', self.check(100.))
        self.sync.observe('cav_state', 100., 100.)
        self.assertEqual(self.check(100.), [])
        self.data(100.3)
        self.assertIn('robot1/cav/state_feedback', self.check(100.3))

    def test_future_stamps_and_action_outage(self):
        self.sync.observe('robot2/scan', 150., 100.)
        self.sync.observe('robot1/scan', math.nan, 100.)
        self.assertEqual(self.sync.samples['robot2/scan'], 100.)
        self.assertIn('robot2/move_base', self.sync.check(100., self.ok, {'robot1': True}))
        self.assertIn('robot1/TF', self.sync.check(100., {'robot2': True}, self.ok))
