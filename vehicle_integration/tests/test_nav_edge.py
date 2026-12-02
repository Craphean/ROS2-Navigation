"""Test the callbacks at the ROS 2 edge without requiring DDS on the development host."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import MagicMock, Mock, patch

ROOT = Path(__file__).resolve().parents[1]


class NavCallbacks(unittest.TestCase):
    def setUp(self):
        modules = {name: MagicMock() for name in (
            'rclpy', 'rclpy.node', 'builtin_interfaces.msg', 'geometry_msgs.msg',
            'nav_msgs.msg', 'tf2_msgs.msg', 'std_msgs.msg')}
        modules['rclpy.node'].Node = object
        for module, typ in [('nav_msgs.msg', 'Odometry'), ('geometry_msgs.msg', 'TransformStamped')]:
            setattr(modules[module], typ, MagicMock(side_effect=MagicMock))
        modules['tf2_msgs.msg'].TFMessage = types.SimpleNamespace
        modules['builtin_interfaces.msg'].Time = types.SimpleNamespace
        spec = importlib.util.spec_from_file_location('edge', ROOT / 'bridge/ros2_nav.py')
        edge = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, modules):
            spec.loader.exec_module(edge)
        self.edge = edge.NavigationBridge.__new__(edge.NavigationBridge)
        self.edge.get_clock = MagicMock()
        self.edge.get_clock.return_value.now.return_value.nanoseconds = 100_000_000_000
        self.edge.get_namespace = lambda: '/robot1'
        self.edge.get_logger = Mock()
        self.edge.base_frame, self.edge.odom_frame = 'base_footprint', 'odom'
        self.edge.link = Mock()
        self.edge.feedback_stamp = Mock()

    def test_velocity_and_zero(self):
        m = MagicMock()
        m.header.stamp.sec, m.header.stamp.nanosec = 100, 0
        m.header.frame_id = 'base_footprint'
        m.twist.linear = types.SimpleNamespace(x=.3, y=0., z=0.)
        m.twist.angular = types.SimpleNamespace(x=0., y=0., z=.05)
        self.edge.command(m)
        self.edge.link.send.assert_called_with([100., .3, .05])
        m.twist.linear.x = m.twist.angular.z = 0.
        self.edge.command(m)
        self.edge.link.send.assert_called_with([100., 0., 0.])
        m.header.frame_id = 'map'
        self.edge.command(m)
        self.edge.link.send.assert_called_with([0., 0., 0.])

    def test_unstamped_velocity_uses_dds_source_time(self):
        twist = types.SimpleNamespace(linear=types.SimpleNamespace(x=.2, y=0., z=0.),
                                      angular=types.SimpleNamespace(x=0., y=0., z=.01))
        self.edge.unstamped_command(twist, {'source_timestamp':100_000_000_000})
        self.edge.link.send.assert_called_with([100., .2, .01])
        for info in ({}, {'source_timestamp':99_000_000_000}):
            self.edge.unstamped_command(twist, info)
            self.edge.link.send.assert_called_with([0., 0., 0.])

    def test_odometry_follows_real_measurement(self):
        self.edge.origin, self.edge.last_state = (100., 200., 0.), 0.
        self.edge.odom_enabled = True
        self.edge.tf, self.edge.odom = Mock(), Mock()
        self.edge.link.latest.return_value = [2., 100., 102., 200., 0., .3, 0., .05, 1.]
        self.edge.state()
        o = self.edge.odom.publish.call_args.args[0]
        self.assertEqual((o.pose.pose.position.x, o.pose.pose.position.y), (2., 0.))
        self.assertEqual((o.header.frame_id, o.child_frame_id), ('odom', 'base_footprint'))
        self.assertEqual(o.twist.twist.linear.x, .3)
        tf = self.edge.tf.publish.call_args.args[0].transforms[0]
        self.assertEqual(tf.transform.translation.x, 2.)
        self.edge.state()
        self.edge.odom.publish.assert_called_once()
