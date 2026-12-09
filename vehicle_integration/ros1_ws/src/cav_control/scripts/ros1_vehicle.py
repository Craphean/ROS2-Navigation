#!/usr/bin/env python3
import math
import os
import sys
import threading
import time

import rospy
from cav_msgs.msg import PlanedPath, Point, VehicleState

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from link import MAX_AGE, fresh, host_monotonic
from motion import local_arc, local_pose, rear_axle
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
import tf2_ros


class VehicleBridge:
    heading_sample = None
    yaw_rate_from_heading = False

    def __init__(self):
        self.lock = threading.Lock()
        self.state = None
        self.command = None
        self.closed = False
        self.origin = None
        self.last_state = 0.
        self.yaw_rate_from_heading = rospy.get_param('~yaw_rate_from_heading', False)
        self.publish_odom = rospy.get_param('~publish_odom', False)
        self.odom = rospy.Publisher('/robot1/odom', Odometry, queue_size=1) if self.publish_odom else None
        self.tf = tf2_ros.TransformBroadcaster() if self.publish_odom else None
        self.feedback = rospy.Publisher('/robot1/cav/state_feedback', Header, queue_size=1)
        self.max_speed = float(rospy.get_param('~max_speed', 0.4))
        self.max_angle = float(rospy.get_param('~max_angle', 0.40))
        if not (math.isfinite(self.max_speed) and self.max_speed > 0 and 0 < self.max_angle < math.pi/2):
            raise ValueError('Invalid speed or steering limit')
        self.ref_x = float(rospy.get_param('~ref_x', 0.))
        self.ref_y = float(rospy.get_param('~ref_y', 0.))
        if not all(map(math.isfinite, (self.ref_x, self.ref_y))):
            raise ValueError('Invalid vehicle reference offset')
        self.normalized = rospy.Publisher('/robot1/cav/VehicleState', VehicleState, queue_size=1)
        self.external_reference = rospy.resolve_name('/robot1/cav/PlanedPath') == '/PlanedPath'
        self.pub = rospy.Publisher('/robot1/cav/PlanedPath', PlanedPath, queue_size=1)
        self.cmd = rospy.Subscriber('/robot1/cav/cmd_vel', TwistStamped, self.receive_command, queue_size=1)
        self.sub = rospy.Subscriber('/VehicleState', VehicleState, self.receive, queue_size=1)

    def receive(self, msg):
        valid = (all(map(math.isfinite, (msg.timestamp, msg.x, msg.y, msg.heading, msg.speed_x,
                                        msg.speed_y, msg.yaw_rate, msg.wheelbase)))
                 and msg.wheelbase > 0 and fresh(msg.timestamp, rospy.get_time()))
        with self.lock:
            if self.closed:
                return
            if not valid:
                self.state = self.heading_sample = None
                return
            if msg.timestamp <= self.last_state:
                return
            if self.yaw_rate_from_heading:
                # The YHS localization driver fills angular velocity with zero.
                # Differentiate wrapped headings only across consecutive samples.
                if self.heading_sample is not None:
                    previous_stamp, previous_heading = self.heading_sample
                    dt = msg.timestamp - previous_stamp
                    if .001 <= dt <= MAX_AGE:
                        msg.yaw_rate = math.remainder(msg.heading - previous_heading, 2 * math.pi) / dt
                self.heading_sample = (msg.timestamp, msg.heading)
            msg.x, msg.y, msg.speed_x, msg.speed_y = rear_axle(
                msg.x, msg.y, msg.heading, msg.speed_x, msg.speed_y, msg.yaw_rate, self.ref_x, self.ref_y)
            msg.heading = math.remainder(msg.heading, 2 * math.pi)
            data = (msg.timestamp, msg.x, msg.y, msg.heading, msg.speed_x, msg.speed_y,
                    msg.yaw_rate, msg.wheelbase)
            self.state = (host_monotonic(), data)
            self.normalized.publish(msg)
            self.last_state = msg.timestamp
            self.publish_feedback(data)

    def receive_command(self, msg):
        twist = msg.twist
        stamp = msg.header.stamp.to_sec()
        valid = (fresh(stamp, rospy.get_time())
                 and msg.header.frame_id in ('', 'base_footprint', 'robot1/base_footprint')
                 and math.isfinite(twist.linear.x) and math.isfinite(twist.angular.z)
                 and all(abs(v) < 1e-6 for v in (twist.linear.y, twist.linear.z, twist.angular.x, twist.angular.y)))
        with self.lock:
            self.command = (host_monotonic(), stamp, twist.linear.x, twist.angular.z) if valid else None

    def publish_feedback(self, data):
        stamp, x, y, heading, vx, vy, omega, _ = data
        acquired = rospy.Time.from_sec(stamp)
        header = Header(stamp=acquired, frame_id='robot1/base_footprint')
        self.feedback.publish(header)
        if self.odom is None:
            return
        if self.origin is None:
            self.origin = (x, y, heading)
        px, py, yaw = local_pose(x, y, heading, self.origin)
        odom = Odometry(header=Header(stamp=acquired, frame_id='robot1/odom'),
                        child_frame_id=header.frame_id)
        pose = odom.pose.pose
        pose.position.x, pose.position.y = px, py
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = vx, vy
        odom.twist.twist.angular.z = omega
        self.odom.publish(odom)
        tf = TransformStamped(header=odom.header, child_frame_id=odom.child_frame_id)
        tf.transform.translation.x, tf.transform.translation.y = px, py
        tf.transform.rotation = pose.orientation
        self.tf.sendTransform(tf)

    def step(self):
        now, wall = host_monotonic(), rospy.get_time()
        with self.lock:
            state, command = self.state, self.command
        pts = []
        if (state and command and fresh(state[0], now) and fresh(state[1][0], wall)
                and fresh(command[0], now) and fresh(command[1], wall)):
            _, x, y, heading, _, _, _, wheelbase = state[1]
            _, _, v, omega = command
            pts = local_arc(x, y, heading, wheelbase, v, omega, self.max_speed, self.max_angle)
            if not pts and (v != 0 or omega != 0):
                rospy.logwarn_throttle(2, 'Rejected unsupported velocity or steering request')
        self.publish(pts, min(wall, state[1][0], command[1]) if pts else wall)

    def publish(self, pts, stamp):
        msg = PlanedPath(timestamp=stamp, Go=bool(pts), Estop=0 if pts else 3,
                         forward_flag=bool(pts), backward_flag=False)
        msg.planedPath = []
        for t, x, y, v, h, k in pts:
            if self.external_reference:
                # The stock course tracker uses the original VehicleState position.
                x += self.ref_x * math.cos(h) - self.ref_y * math.sin(h)
                y += self.ref_x * math.sin(h) + self.ref_y * math.cos(h)
            msg.planedPath.append(Point(t=t, x=x, y=y, v=v, heading=h, cr=k))
        self.pub.publish(msg)

    def close(self):
        self.sub.unregister()
        self.cmd.unregister()
        try:
            if not rospy.is_shutdown():
                self.publish([], rospy.get_time())
        finally:
            with self.lock:
                self.closed = True


if __name__ == '__main__':
    rospy.init_node('cav_vehicle')
    if rospy.get_param('/use_sim_time', False):
        raise RuntimeError('Vehicle link requires hardware/Unix time')
    bridge = VehicleBridge()
    try:
        while not rospy.is_shutdown():
            start = time.monotonic()
            bridge.step()
            time.sleep(max(0, 0.04 - (time.monotonic() - start)))
    finally:
        bridge.close()
