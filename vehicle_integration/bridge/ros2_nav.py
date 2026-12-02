#!/usr/bin/env python3
"""ROS 2 hardware edge for robot1, using Nav2's final collision-monitored velocity."""
import math
import sys
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros1_ws/src/cav_control/scripts'))
from link import Link, fresh
from motion import local_pose


class NavigationBridge(Node):
    def __init__(self):
        super().__init__('cav_nav', namespace='robot1')
        if self.get_parameter('use_sim_time').value:
            raise ValueError('Hardware requires Unix time')
        self.link = Link('ros2')
        self.odom_enabled = self.declare_parameter('publish_odom', True).value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.origin = None
        if self.declare_parameter('fixed_origin', False).value:
            self.origin = tuple(self.declare_parameter(name, 0.).value for name in
                                ('origin_x', 'origin_y', 'origin_yaw'))
            if not all(map(math.isfinite, self.origin)):
                raise ValueError('Origin must be finite')
        self.feedback_stamp = self.create_publisher(Header, 'cav/state_feedback', 1)
        self.odom = self.create_publisher(Odometry, 'odom', 5)
        self.tf = self.create_publisher(TFMessage, 'tf', 10)
        cmd_topic = self.declare_parameter('cmd_topic', 'cav/cmd_vel').value
        cmd_type = self.declare_parameter('cmd_type', 'TwistStamped').value
        if cmd_type == 'TwistStamped':
            self.create_subscription(TwistStamped, cmd_topic, self.command, 1)
        elif cmd_type == 'Twist':
            from rclpy.subscription import Subscription
            if not hasattr(Subscription, 'CallbackType'):
                raise RuntimeError('Twist requires rclpy message-info callbacks. Use a stamped publisher on this ROS release.')
            self.create_subscription(Twist, cmd_topic, self.unstamped_command, 1)
        else:
            raise ValueError('cmd_type must be TwistStamped or Twist')
        self.create_timer(0.02, self.state)
        self.last_state = 0.

    def command(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.velocity(msg.twist, stamp, msg.header.frame_id)

    def unstamped_command(self, msg, info):
        # Use middleware publisher time. Receipt time can make a queued command look new.
        source_ns = info.get('source_timestamp', 0)
        self.velocity(msg, (source_ns or 0) * 1e-9, self.base_frame)

    def velocity(self, twist, stamp, frame):
        components = (twist.linear.x, twist.linear.y, twist.linear.z,
                      twist.angular.x, twist.angular.y, twist.angular.z)
        valid = (all(map(math.isfinite, components)) and fresh(stamp, self.get_clock().now().nanoseconds * 1e-9)
                 and all(abs(v) < 1e-6 for v in components[1:5])
                 and frame in ('', self.base_frame, 'base_link',
                                              self.get_namespace().strip('/') + '/' + self.base_frame,
                                              self.get_namespace().strip('/') + '/base_link'))
        if valid:
            self.link.send([stamp, twist.linear.x, twist.angular.z])
        else:
            self.get_logger().warning('Invalid velocity frame, timestamp or components', throttle_duration_sec=2.)
            self.link.send([0., 0., 0.])

    def state(self):
        data = self.link.latest(8)
        if data is None:
            return
        _, stamp, x, y, h, vx, vy, omega, _ = data
        if not fresh(stamp, self.get_clock().now().nanoseconds * 1e-9) or stamp <= self.last_state:
            return
        self.last_state = stamp
        ns = round(stamp * 1e9)
        acquired = Time(sec=ns // 10**9, nanosec=ns % 10**9)
        self.feedback_stamp.publish(Header(stamp=acquired, frame_id=self.base_frame))
        if not self.odom_enabled:
            return
        if self.origin is None:
            self.origin = (x, y, h)
            self.get_logger().info('Odometry origin latched from first valid vehicle state')
        px, py, yaw = local_pose(x, y, h, self.origin)
        odom = Odometry()
        odom.header.stamp = acquired
        odom.header.frame_id, odom.child_frame_id = self.odom_frame, self.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y = px, py
        q = odom.pose.pose.orientation
        q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = vx, vy
        odom.twist.twist.angular.z = omega
        self.odom.publish(odom)
        tf = TransformStamped()
        tf.header, tf.child_frame_id = odom.header, odom.child_frame_id
        tf.transform.translation.x, tf.transform.translation.y = px, py
        tf.transform.rotation = q
        self.tf.publish(TFMessage(transforms=[tf]))


if __name__ == '__main__':
    rclpy.init()
    node = NavigationBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.link.close()
        node.destroy_node()
        rclpy.try_shutdown()
