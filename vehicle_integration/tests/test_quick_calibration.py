import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'hybrid'))
import quick_calibration as calibration
import start_team


def vehicle():
    return dict(length=1.60, width=.82, wheelbase=.85, lidar_frame='laser_link',
                axle_lidar=None, axle_center=None, base_lidar=None, rear_bumper=None)


class QuickCalibration(unittest.TestCase):
    def test_live_and_cached_sources(self):
        p = vehicle()
        one = dict(STATE_TOPIC='/VehicleState', CLOUD_TOPIC='/rslidar_points')
        with tempfile.TemporaryDirectory() as tmp, patch.object(Path, 'home', return_value=Path(tmp)):
            with patch.object(calibration, 'ask', side_effect=['.3', 'center', 'yes', 'center', '.4']):
                result = calibration.quick_profile(p, one, .2, renew=True)
            self.assertAlmostEqual(float(result['LIDAR_X']), 1.1)
            self.assertAlmostEqual(float(result['REF_X']), .5)
            self.assertAlmostEqual(float(result['FRONT']), 1.3)
            p['base_lidar'] = [.4, -.1, 1.26, .1, -.02, 0.]
            with patch.object(calibration, 'ask', side_effect=AssertionError):
                result = calibration.quick_profile(p, one, .2)
            self.assertAlmostEqual(float(result['LIDAR_X']), .9)
            self.assertEqual(float(result['LIDAR_Z']), 1.26)
            with patch.object(calibration, 'ask', side_effect=ValueError):
                with self.assertRaises(ValueError):
                    calibration.quick_profile(p, one, .3)

    def test_first_quick_start_reports_all_missing_without_prompting(self):
        p = vehicle()
        for connected in (False, True):
            if connected:
                p['base_lidar'] = calibration.RECORDED_BASE_LIDAR
            with self.subTest(connected=connected), patch.object(calibration, 'ask', side_effect=AssertionError):
                with self.assertRaises(ValueError) as err:
                    calibration.resolve(p, {}, .2)
                for field in ('车尾', '定位点', '雷达', '停车净空'):
                    self.assertIn(field, str(err.exception))

    def test_complete_live_geometry_and_braking(self):
        p = dict(vehicle(), axle_lidar=[.4, 0, 1.26, 0, 0, 0], axle_center=[.5, 0, 0, 0, 0, 0],
                 rear_bumper=[-.3, 0, 0, 0, 0, 0], braking=dict(speed_mps=.2, margin_m=.4))
        with patch.object(calibration, 'ask', side_effect=AssertionError):
            result = calibration.resolve(p, {}, .2)
        self.assertEqual(float(result['STOP_MARGIN']), .4)
        with patch.object(calibration, 'ask', side_effect=ValueError):
            with self.assertRaises(ValueError):
                calibration.resolve(p, {}, .3)

    def test_unconfirmed_mount_and_missing_braking(self):
        values = dict(rear=.3, ref='center')
        with patch.object(calibration, 'ask', side_effect=['no', '.47 0 1.26 0 0 0', '0']):
            with self.assertRaisesRegex(ValueError, '停车净空'):
                calibration.resolve(vehicle(), values, .2, interactive=True)
        self.assertEqual(values['manual_mount'][0], .47)

    def test_launch_without_env_file(self):
        # Run the shell defaults and real supervisor. Stand in for hardware workers only.
        import subprocess
        script = """set -a
source examples/yhs.env
env -0
"""
        env = subprocess.check_output(['bash', '-c', script], cwd=ROOT, env={})
        settings = dict(x.decode().split('=', 1) for x in env.split(b'\0') if b'=' in x)
        site = ROOT / settings['SITE_REFERENCE']
        settings.update(SCENE=str(site / 'scene.json'), SITE_REFERENCE=str(site))
        p = dict(vehicle(), axle_lidar=[.4, 0, 1.24, 0, 0, 0], axle_center=[.5, 0, 0, 0, 0, 0],
                 rear_bumper=[-.3, 0, 0, 0, 0, 0], braking=dict(speed_mps=.2, margin_m=.4))
        def worker(cmd, env, **kwargs):
            self.assertEqual(cmd[-1], 'inputs')
            if 'CAV_QUICK_PROBE' in env:
                Path(env['CAV_QUICK_PROBE']).write_text(json.dumps(p))
        with tempfile.TemporaryDirectory() as tmp, patch.object(Path, 'home', return_value=Path(tmp)), \
                patch.dict(os.environ, dict(settings, ROS2_SETUP=__file__), clear=True), \
                patch.object(start_team.subprocess, 'run', side_effect=worker), \
                patch.object(start_team, 'supervise') as launch:
            self.assertEqual(start_team.run('--quick'), 0)
        edge, team, _, controller = launch.call_args.args
        self.assertEqual(edge[1]['PATH_OUTPUT'], '/PlanedPath')
        self.assertEqual(float(team[1]['LIDAR_Z']), 1.24)
        self.assertEqual(team[0][-1], 'team')
        self.assertIsNone(controller)
