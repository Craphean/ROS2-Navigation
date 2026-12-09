#!/usr/bin/env python3
"""A wall-clock ROS 2 base and simulated laser for one robot namespace."""
import math
from pathlib import Path
import sys
import threading

import numpy as np
import rospy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_core import Lidar, Scene, Simulator, Vehicle, beam_directions


class VirtualRobot:
    def __init__(self):
        if rospy.get_param('/use_sim_time', False):
            raise ValueError('Hybrid vehicle requires use_sim_time=false')
        self.robot = rospy.get_namespace().strip('/')
        scene = Scene.read(rospy.get_param('~scene', ''), self.robot)
        vehicle = Vehicle(**{name: rospy.get_param("~" + name, default)
                             for name, default in vars(Vehicle()).items()})
        self.model = Simulator(scene, vehicle, rospy.Time.now().to_nsec() * 1e-9)
        self.lidar = Lidar(scene, rospy.get_param('~lidar_z', getattr(scene, 'lidar_z', 0.35)),
                           rospy.get_param('~scan_range', 12.0),
                           (rospy.get_param('~lidar_x', 0.), rospy.get_param('~lidar_y', 0.)))
        self.azimuths = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        self.flat_rays = beam_directions(self.azimuths, [0.])
        self.cloud_rays = beam_directions(self.azimuths, np.radians(np.linspace(-15., 15., 16)))
        self.last_scan = None
        self.lock = threading.Lock()
        self.odom = rospy.Publisher('odom', Odometry, queue_size=5)
        self.tf = rospy.Publisher('/tf', TFMessage, queue_size=10)

        self.static_tf = rospy.Publisher('/tf_static', TFMessage, queue_size=1, latch=True)
        self.scan = rospy.Publisher('scan', LaserScan, queue_size=1)
        self.points = None
        if rospy.get_param('~enable_3d', False):
            if self.lidar.site is not None:
                raise ValueError('Reviewed site uses planar returns; launch with use_3d_gain:=false')
            self.points = rospy.Publisher('points', PointCloud2, queue_size=1)
        stamp = rospy.Time.now()
        self.static_tf.publish(TFMessage(transforms=[
            self.transform(stamp, 'base_footprint', 'base_link', 0., 0., 0., 0.),
            self.transform(stamp, 'base_link', 'base_scan', *self.lidar.offset, self.lidar.height, 0.)]))
        rospy.Subscriber('cav/cmd_vel', TwistStamped, self.on_command, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(.02), lambda _event: self.tick())

    def transform(self, stamp, parent, child, x, y, z, heading):
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, self.robot + "/" + parent, self.robot + "/" + child
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = x, y, z
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(heading / 2), math.cos(heading / 2)
        return tf

    def on_command(self, msg):
        stamp = msg.header.stamp.secs + msg.header.stamp.nsecs * 1e-9
        t = msg.twist
        v, omega = t.linear.x, t.angular.z
        if (msg.header.frame_id not in ('', 'base_footprint', 'base_link', self.robot+'/base_link',
                                        self.robot+'/base_footprint') or not all(
                abs(value) < 1e-6 for value in (t.linear.y, t.linear.z, t.angular.x, t.angular.y))):
            v = math.nan
        with self.lock:
            accepted = self.model.command(v, omega, stamp, rospy.get_time())
        if not accepted:
            rospy.logwarn_throttle(2., 'Stopped on stale or unsupported cmd_vel')

    def tick(self):
        clock = rospy.Time.now()
        now = clock.to_nsec() * 1e-9
        stamp = clock
        with self.lock:
            self.model.advance(now)
            x, y, heading = self.model.pose
            velocity = self.model.velocity
        tf = self.transform(stamp, 'odom', 'base_footprint', x, y, 0., heading)
        odom = Odometry()
        odom.header, odom.child_frame_id = tf.header, tf.child_frame_id
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation = tf.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = velocity
        self.odom.publish(odom)
        self.tf.publish(TFMessage(transforms=[tf]))
        if self.last_scan is None or now < self.last_scan or now - self.last_scan >= .10 - 1e-6:
            self.last_scan = now
            self.sense(stamp)

    def sense(self, stamp):
        pose = self.model.world_pose()
        scan = LaserScan()
        scan.header.frame_id, scan.header.stamp = self.robot + '/base_scan', stamp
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
    rospy.init_node("virtual_vehicle")
    node = VirtualRobot()
    rospy.spin()


if __name__ == "__main__":
    main()
