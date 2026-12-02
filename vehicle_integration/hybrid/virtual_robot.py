#!/usr/bin/env python3
"""A wall-clock ROS 2 base and simulated laser for one robot namespace."""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from tf2_msgs.msg import TFMessage

from sim_core import Lidar, Scene, Simulator, Vehicle, beam_directions


class VirtualRobot(Node):
    def __init__(self):
        super().__init__('virtual_vehicle', namespace='robot2')
        if self.get_parameter('use_sim_time').value:
            raise ValueError('Hybrid vehicle requires use_sim_time=false')
        self.robot = self.get_namespace().strip('/')
        scene = Scene.read(self.declare_parameter('scene', '').value, self.robot)
        vehicle = Vehicle(**{name: self.declare_parameter(name, default).value
                             for name, default in vars(Vehicle()).items()})
        self.model = Simulator(scene, vehicle, self.get_clock().now().nanoseconds * 1e-9)
        self.lidar = Lidar(scene, self.declare_parameter('lidar_z', getattr(scene, 'lidar_z', 0.35)).value,
                           self.declare_parameter('scan_range', 12.0).value)
        self.azimuths = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        self.flat_rays = beam_directions(self.azimuths, [0.])
        self.cloud_rays = beam_directions(self.azimuths, np.radians(np.linspace(-15., 15., 16)))
        self.last_scan = None
        self.odom = self.create_publisher(Odometry, 'odom', 5)
        self.tf = self.create_publisher(TFMessage, 'tf', 10)
        static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.static_tf = self.create_publisher(TFMessage, 'tf_static', static_qos)
        self.scan = self.create_publisher(LaserScan, 'scan', 1)
        self.points = None
        if self.declare_parameter('enable_3d', False).value:
            if self.lidar.site is not None:
                raise ValueError('Reviewed site uses planar returns; launch with use_3d_gain:=false')
            self.points = self.create_publisher(PointCloud2, 'points', 1)
        stamp = self.get_clock().now().to_msg()
        self.static_tf.publish(TFMessage(transforms=[
            self.transform(stamp, 'base_footprint', 'base_link', 0., 0., 0., 0.),
            self.transform(stamp, 'base_link', 'base_scan', 0., 0., self.lidar.height, 0.)]))
        self.create_subscription(TwistStamped, 'cav/cmd_vel', self.on_command, 1)
        self.create_timer(0.02, self.tick)

    @staticmethod
    def transform(stamp, parent, child, x, y, z, heading):
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, parent, child
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = x, y, z
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(heading / 2), math.cos(heading / 2)
        return tf

    def on_command(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t = msg.twist
        v, omega = t.linear.x, t.angular.z
        if (msg.header.frame_id not in ('', 'base_footprint', 'base_link', self.robot+'/base_link',
                                        self.robot+'/base_footprint') or not all(
                abs(value) < 1e-6 for value in (t.linear.y, t.linear.z, t.angular.x, t.angular.y))):
            v = math.nan
        if not self.model.command(v, omega, stamp, self.get_clock().now().nanoseconds * 1e-9):
            self.get_logger().warning('Stopped on stale or unsupported cmd_vel', throttle_duration_sec=2.)

    def tick(self):
        clock = self.get_clock().now()
        now = clock.nanoseconds * 1e-9
        stamp = clock.to_msg()
        self.model.advance(now)
        x, y, heading = self.model.pose
        tf = self.transform(stamp, 'odom', 'base_footprint', x, y, 0., heading)
        odom = Odometry()
        odom.header, odom.child_frame_id = tf.header, tf.child_frame_id
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation = tf.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.model.velocity
        self.odom.publish(odom)
        self.tf.publish(TFMessage(transforms=[tf]))
        if self.last_scan is None or now < self.last_scan or now - self.last_scan >= .10 - 1e-6:
            self.last_scan = now
            self.sense(stamp)

    def sense(self, stamp):
        pose = self.model.world_pose()
        scan = LaserScan()
        scan.header.frame_id, scan.header.stamp = 'base_scan', stamp
        scan.angle_min, scan.angle_max = float(self.azimuths[0]), float(self.azimuths[-1])
        scan.angle_increment, scan.scan_time = 2*math.pi / len(self.azimuths), .10
        scan.range_min, scan.range_max = .05, self.lidar.max_range
        scan.ranges = self.lidar.ranges(pose, self.flat_rays).astype(np.float32).tolist()
        self.scan.publish(scan)
        if self.points is not None:
            ranges = self.lidar.ranges(pose, self.cloud_rays)
            valid = np.isfinite(ranges)
            xyz = (self.cloud_rays[valid] * ranges[valid, None]).astype('<f4')
            cloud = PointCloud2()
            cloud.header = scan.header
            cloud.height, cloud.width = 1, len(xyz)
            cloud.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                            for i, name in enumerate(('x', 'y', 'z'))]
            cloud.point_step, cloud.row_step = 12, 12*len(xyz)
            cloud.is_bigendian, cloud.is_dense = False, True
            cloud.data = xyz.tobytes()
            self.points.publish(cloud)


def main():
    rclpy.init()
    node = VirtualRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
