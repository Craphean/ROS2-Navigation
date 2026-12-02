import json
import unittest
from pathlib import Path
import sys
import yaml

KIT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(KIT / 'nav2'))
from configure import configure


class VehicleClearance(unittest.TestCase):
    def test_static_stop_clearance_is_separate_from_actual_footprint(self):
        cfg = yaml.safe_load((KIT / 'course/config/nav2_multirobot_slam_params.yaml').read_text())
        cfg = configure(cfg, 1., .4, .4, 1.25, .35, .4, .30)
        monitor = cfg['collision_monitor']['ros__parameters']
        points = json.loads(monitor['FootprintStop']['points'])
        self.assertEqual(points[0], [1.55, .7])
        self.assertAlmostEqual(points[2][0], -.65)
        self.assertNotIn('polygon_sub_topic', monitor['FootprintStop'])
        self.assertEqual(json.loads(monitor['FootprintApproach']['points'])[0], [1.25, .4])
        self.assertEqual(monitor['cmd_vel_out_topic'], 'cav/cmd_vel')
