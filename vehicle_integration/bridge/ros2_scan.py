#!/usr/bin/env python3
"""Publish calibrated horizontal lidar and its namespaced static TF in ROS 2."""
import math
import os
from pathlib import Path
import sys

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from cloud_scan import BINS, RANGE_MIN
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros1_ws/src/cav_control/scripts'))
from scan_link import ScanLink
from link import fresh


class ScanEdge(Node):
    def __init__(self):
        super().__init__('cloud_scan_edge', namespace='robot1')
        self.link = ScanLink('ros2', Path(os.environ['CAV_LINK_DIR']) / 'scan')
        self.pub = self.create_publisher(LaserScan, 'scan', 1)
        self.static = self.create_publisher(TFMessage, 'tf_static', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # A virtual horizontal scan through the obstacle band. Keep it inside
        # the Nav2 profile's accepted height interval. XY stays at the lidar.
        plane_z = max(.16, min(1.9, (float(os.environ['SCAN_LOW']) + float(os.environ['SCAN_HIGH'])) / 2))
        frames = []
        for parent, child, xyz in [('base_footprint', 'base_link', (0., 0., 0.)),
                                  ('base_link', 'base_scan', (float(os.environ['LIDAR_X']),
                                                               float(os.environ['LIDAR_Y']), plane_z))]:
            tf = TransformStamped()
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id, tf.child_frame_id = parent, child
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
            tf.transform.rotation.w = 1.
            frames.append(tf)
        self.static.publish(TFMessage(transforms=frames))
        self.max_range = float(os.environ['SCAN_RANGE'])
        self.last = 0
        self.create_timer(.02, self.poll)

    def poll(self):
        data = self.link.latest_scan()
        if data is None:
            return
        sec, ns, ranges = data
        stamp = sec * 10**9 + ns
        if stamp <= self.last or not fresh(stamp * 1e-9, self.get_clock().now().nanoseconds * 1e-9):
            return
        msg = LaserScan()
        msg.header.stamp.sec, msg.header.stamp.nanosec = sec, ns
        msg.header.frame_id = 'base_scan'
        msg.angle_min, msg.angle_increment = -math.pi, 2*math.pi/BINS
        msg.angle_max = -math.pi + (BINS-1)*msg.angle_increment
        msg.range_min, msg.range_max = RANGE_MIN, self.max_range
        msg.scan_time = (stamp - self.last)*1e-9 if self.last else 0.
        msg.ranges = [v if v else math.nan for v in ranges]
        self.pub.publish(msg)
        self.last = stamp


if __name__ == '__main__':
    rclpy.init()
    node = ScanEdge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.link.close()
        node.destroy_node()
        rclpy.try_shutdown()
