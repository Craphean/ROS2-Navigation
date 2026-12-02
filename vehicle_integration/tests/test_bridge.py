import math
import subprocess
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros1_ws/src/cav_control/scripts'))
from link import Link, fresh
from motion import local_arc, local_pose, rear_axle


class Geometry(unittest.TestCase):
    def test_curved_and_straight(self):
        for omega in (-0.08, -1e-13, 0, 1e-13, 0.08):
            pts = local_arc(442664., 4428704., math.pi / 2, 1., .3, omega, .4, .4)
            self.assertEqual(len(pts), 46)
            self.assertEqual(pts[0][1:3], (442664., 4428704.))
            self.assertAlmostEqual(pts[-1][0], 1.8)
            self.assertAlmostEqual(pts[-1][4], math.pi / 2 + omega * 1.8)
            self.assertAlmostEqual(sum(math.dist(p[1:3], q[1:3]) for p, q in zip(pts, pts[1:])), .54, places=5)

    def test_unsupported_commands(self):
        for v, omega in [(0, 0), (0, .4), (-.2, 0), (.5, 0), (.2, .5), (.2, math.nan)]:
            self.assertEqual(local_arc(0., 0., 0., 1., v, omega, .4, .4), [])

    def test_axle_and_origin(self):
        x, y, vx, vy = rear_axle(100., 201., math.pi/2, .3, .2, .2, 1., 0.)
        self.assertEqual((x, y, vx, vy), (100., 200., .3, 0.))
        self.assertAlmostEqual(local_pose(x, y + 1, math.pi/2, (100, 200, math.pi/2))[0], 1)

    def test_freshness(self):
        for stamp in (0., 9.7, 10.001, math.nan):
            self.assertFalse(fresh(stamp, 10.))
        self.assertTrue(fresh(9.76, 10.))


class Gateway(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='cav-', dir='/tmp')
        self.a = Link('ros1', self.temp.name)
        self.b = Link('ros2', self.temp.name)
        self.addCleanup(self.temp.cleanup)
        self.addCleanup(self.a.close)
        self.addCleanup(self.b.close)
        # Exercise the real callback and tick, substituting only ROS messages/transport.
        rospy = types.ModuleType('rospy')
        rospy.get_time = time.time
        rospy.logwarn_throttle = Mock()
        msgs = types.ModuleType('cav_msgs.msg')
        msgs.PlanedPath = msgs.Point = msgs.VehicleState = types.SimpleNamespace
        with patch.dict(sys.modules, {'rospy': rospy, 'cav_msgs.msg': msgs}):
            from ros1_vehicle import VehicleBridge
        import threading
        self.vehicle = VehicleBridge.__new__(VehicleBridge)
        self.vehicle.link, self.vehicle.lock = self.a, threading.Lock()
        self.vehicle.max_speed, self.vehicle.max_angle = .4, .4
        self.vehicle.ref_x, self.vehicle.ref_y = 0., 0.
        self.vehicle.external_reference = False
        self.vehicle.state = self.vehicle.command = None
        self.vehicle.pub, self.vehicle.normalized = Mock(), Mock()
        self.feedback()

    def feedback(self, age=0.):
        self.vehicle.receive(types.SimpleNamespace(timestamp=time.time()-age, x=0., y=0.,
                             heading=0., speed_x=0., speed_y=0., yaw_rate=0., wheelbase=1.))

    def tick(self):
        self.vehicle.step()
        return self.vehicle.pub.publish.call_args.args[0]

    def test_move_stop_disconnect(self):
        self.assertIsNotNone(self.b.latest(8))
        self.assertFalse(self.tick().Go)
        self.b.send([time.time(), .25, .05])
        self.assertTrue(self.tick().Go)
        self.b.send([time.time(), 0., 0.])
        stop = self.tick()
        self.assertEqual((stop.Go, stop.Estop, stop.planedPath), (False, 3, []))
        self.b.send([time.time(), .25, .05])
        self.assertTrue(self.tick().Go)
        self.vehicle.command[0] -= .4
        self.assertFalse(self.tick().Go)

    def test_course_path_payload(self):
        self.b.send([time.time(), .25, -.05])
        msg = self.tick()
        self.assertEqual(set(vars(msg)), {'timestamp', 'Go', 'Estop', 'forward_flag', 'backward_flag', 'planedPath'})
        self.assertEqual((msg.Go, msg.Estop, msg.forward_flag, msg.backward_flag), (True, 0, True, False))
        self.assertEqual(len(msg.planedPath), 46)
        for index, pt in enumerate(msg.planedPath):
            self.assertEqual(set(vars(pt)), {'t', 'x', 'y', 'v', 'heading', 'cr'})
            self.assertAlmostEqual(pt.t, .04 * index)
            self.assertAlmostEqual(pt.v, .25)
            self.assertAlmostEqual(pt.cr, -.2)
            self.assertAlmostEqual(pt.heading, -.05 * pt.t)
        self.assertGreater(msg.planedPath[-1].x, .44)
        self.assertLess(msg.planedPath[-1].y, 0.)

    def test_public_path_uses_stock_tracker_reference(self):
        self.vehicle.external_reference = True
        self.vehicle.ref_x, self.vehicle.ref_y = .65, -.1
        self.feedback()
        self.b.send([time.time(), .25, .05])
        pts = self.tick().planedPath
        self.assertAlmostEqual(pts[0].x, 0.)
        self.assertAlmostEqual(pts[0].y, 0.)
        axle = local_arc(-.65, .1, 0., 1., .25, .05, .4, .4)[-1]
        self.assertAlmostEqual(pts[-1].x, axle[1] + .65*math.cos(axle[4]) + .1*math.sin(axle[4]))
        self.assertAlmostEqual(pts[-1].y, axle[2] + .65*math.sin(axle[4]) - .1*math.cos(axle[4]))

    def test_independent_process(self):
        self.b.close()
        code = """from link import Link
import sys,time
b=Link('ros2',sys.argv[1])
try:
    b.send([time.time(), .25, -.05])
finally:
    b.close()
"""
        import os
        subprocess.run([sys.executable, '-B', '-c', code, self.temp.name], check=True,
                       env=dict(os.environ, PYTHONPATH=str(ROOT / 'ros1_ws/src/cav_control/scripts')))
        # The vehicle publishes continuously; starting another interpreter can
        # outlast the feedback timeout on a loaded development machine.
        self.feedback()
        self.assertTrue(self.tick().Go)

    def test_stale_and_invalid(self):
        self.b.send([time.time() - 2., .25, 0.])
        self.assertFalse(self.tick().Go)
        self.feedback(age=1.)
        self.b.send([time.time(), .25, 0.])
        self.assertFalse(self.tick().Go)
        self.feedback()
        self.b.send([time.time(), .25, 0.])
        self.b.send([time.time(), 0., .3])
        self.assertFalse(self.tick().Go)


if __name__ == '__main__':
    unittest.main()
