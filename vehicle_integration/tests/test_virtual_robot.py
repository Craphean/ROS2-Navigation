import math
import sys
import unittest
from pathlib import Path

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'hybrid'))
from sim_core import Lidar, Scene, Simulator, Vehicle, beam_directions


def scene(start=(0., 0., 0.), boxes=()):
    return Scene.from_dict(dict(bounds=[-10,-10,10,10], wall_height=2.,
                                boxes=boxes, robot2=start), 'robot2')


class VirtualVehicleTests(unittest.TestCase):
    def test_timed_motion_is_local_to_rotated_spawn(self):
        model = Simulator(scene((1., -4., math.pi/2)), Vehicle(), 0.)
        self.assertTrue(model.command(.4, 0., .0, .0))
        model.advance(.2)
        self.assertAlmostEqual(model.pose[0], .08)
        np.testing.assert_allclose(model.world_pose(), (1., -3.92, math.pi/2))
        model.advance(1.)  # travel only to the timestamped watchdog expiry
        self.assertAlmostEqual(model.pose[0], .1)
        self.assertEqual(model.velocity, (0., 0.))

    def test_ackermann_curve_and_stop_on_invalid_twist(self):
        model = Simulator(scene(), Vehicle(), 2.)
        model.command(.4, .1, 2., 2.)
        model.advance(2.2)
        self.assertAlmostEqual(model.pose[0], 4*math.sin(.02))
        self.assertAlmostEqual(model.pose[1], 4*(1-math.cos(.02)))
        self.assertAlmostEqual(model.pose[2], .02)
        for v, w, stamp in [(0., .1, 2.2), (.4, .5, 2.2), (-.4, 0., 2.2),
                             (.4, 0., 1.), (.4, 0., 3.), (math.nan, 0., 2.2)]:
            self.assertFalse(model.command(v, w, stamp, 2.2))
            self.assertEqual(model.velocity, (0., 0.))

    def test_zero_and_clock_regression(self):
        model = Simulator(scene(), Vehicle(), 1.)
        model.command(.4, 0., 1., 1.)
        self.assertTrue(model.command(0., 0., 1.1, 1.1))
        model.advance(1.2)
        self.assertAlmostEqual(model.pose[0], .04)
        model.command(.4, .0, 1.2, 1.2)
        model.advance(.5)
        self.assertEqual(model.velocity, (0., 0.))

    def test_body_cannot_pass_through_obstacle(self):
        world = scene(boxes=[[1.32,-.2,1.34,.2,.2]])
        model = Simulator(world, Vehicle(), 0.)
        model.command(.4, 0., 0., 0.)
        model.advance(.2)
        self.assertLess(model.pose[0] + model.vehicle.front, 1.32)
        self.assertEqual(model.velocity, (0., 0.))
        with self.assertRaises(ValueError):
            Simulator(scene(start=(.3, 0., 0.), boxes=world.boxes), Vehicle(), 0.)

    def test_3d_rays_see_tops_floor_and_open_sky(self):
        lidar = Lidar(scene(boxes=[[2.,-1.,3.,1.,.75]]), .35, 20.)
        rays = beam_directions([0.], np.radians([0., 65., -45., 5., 25.]))
        ranges = lidar.ranges((0., 0., 0.), rays)
        self.assertAlmostEqual(ranges[0], 2.)
        self.assertTrue(math.isinf(ranges[1]))
        self.assertAlmostEqual(ranges[2], .35 * math.sqrt(2))
        self.assertAlmostEqual(ranges[3], 2./math.cos(math.radians(5)))
        self.assertTrue(math.isinf(ranges[4]))
        # Raised sensor sees the top of the short object rather than its side.
        lidar = Lidar(scene(boxes=[[2.,-1.,3.,1.,.75]]), 1.25, 20.)
        angle = math.atan2(-.50, 2.5)
        hit = lidar.ranges((0., 0., 0.), beam_directions([0.], [angle]))
        self.assertAlmostEqual(hit[0], math.hypot(2.5, .5))

    def test_scan_rotation_and_max_range(self):
        lidar = Lidar(scene(boxes=[[2.,-1.,3.,1.,1.]]), .35, 3.)
        rays = beam_directions([0., -math.pi/2], [0.])
        self.assertEqual(list(lidar.ranges((0.,0.,math.pi/2), rays)), [math.inf, 2.])

    def test_lidar_mount_rotates_with_vehicle(self):
        lidar = Lidar(scene(boxes=[[2.,-1.,3.,1.,1.]]), .35, 4., offset=(.2, -.95))
        rays = beam_directions([-math.pi/2], [0.])
        self.assertAlmostEqual(lidar.ranges((0., 0., math.pi/2), rays)[0], 1.05)


if __name__ == '__main__':
    unittest.main()
