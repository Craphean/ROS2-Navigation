#!/usr/bin/env python3
"""Vehicle state/trajectory edge and projected raw lidar, sharing one ROS 1 node."""
import math
import os
from pathlib import Path
import sys
import time

import rospy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import LaserScan, PointCloud2
import tf2_ros

from cloud_scan import BINS, RANGE_MIN, Projection, xyz_fields
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros1_ws/src/cav_control/scripts'))
from ros1_vehicle import VehicleBridge
from link import fresh


def values(names):
    return tuple(float(os.environ[name]) for name in names.split())


def main():
    rospy.init_node('hybrid_vehicle_edge', anonymous=True)
    if rospy.get_param('/use_sim_time', False):
        raise RuntimeError('Vehicle link requires Unix time')
    topics = dict(rospy.get_published_topics('/'))
    for name, typ in [(os.environ['STATE_TOPIC'], 'cav_msgs/VehicleState'),
                      (os.environ['CLOUD_TOPIC'], 'sensor_msgs/PointCloud2')]:
        if topics.get(name) != typ:
            raise RuntimeError('Expected live {} on {}, found {}'.format(typ, name, topics.get(name)))
    output = rospy.resolve_name('/robot1/cav/PlanedPath')
    if output in topics:
        raise RuntimeError('Path topic already has a publisher: ' + output)
    projection = Projection(values('LIDAR_X LIDAR_Y LIDAR_Z LIDAR_ROLL LIDAR_PITCH LIDAR_YAW'),
                            values('FRONT REAR HALF_WIDTH'), values('SCAN_LOW SCAN_HIGH'),
                            float(os.environ['SCAN_RANGE']))
    scan = rospy.Publisher('/robot1/scan', LaserScan, queue_size=1)
    static = tf2_ros.StaticTransformBroadcaster()
    laser = TransformStamped()
    laser.header.stamp = rospy.Time.now()
    laser.header.frame_id, laser.child_frame_id = 'robot1/base_footprint', 'robot1/base_scan'
    laser.transform.translation.x, laser.transform.translation.y = values('LIDAR_X LIDAR_Y')
    laser.transform.translation.z = sum(values('SCAN_LOW SCAN_HIGH')) / 2.
    laser.transform.rotation.w = 1.
    static.sendTransform(laser)
    rospy.set_param('~publish_odom', True)
    rospy.set_param('~yaw_rate_from_heading', os.getenv('DRIVER_NODE') == '/cav_bywire_fr')

    def receive(msg):
        if msg.header.frame_id.lstrip('/') != os.environ['LIDAR_FRAME'].lstrip('/'):
            rospy.logerr_throttle(2, 'Unexpected lidar frame: ' + msg.header.frame_id)
            return
        if not fresh(msg.header.stamp.to_sec(), rospy.get_time()):
            rospy.logwarn_throttle(2, 'Stale/future cloud acquisition time')
            return
        try:
            ranges = projection.ranges(*xyz_fields(msg))
        except ValueError as error:
            rospy.logwarn_throttle(2, str(error))
            return
        projected = LaserScan()
        projected.header.stamp = msg.header.stamp
        projected.header.frame_id = laser.child_frame_id
        projected.angle_min = -math.pi
        projected.angle_increment = 2 * math.pi / BINS
        projected.angle_max = projected.angle_min + (BINS - 1) * projected.angle_increment
        projected.range_min, projected.range_max = RANGE_MIN, float(os.environ['SCAN_RANGE'])
        projected.ranges = [float(v) if v else math.nan for v in ranges]
        scan.publish(projected)

    vehicle = VehicleBridge()
    sub = rospy.Subscriber(os.environ['CLOUD_TOPIC'], PointCloud2, receive,
                           queue_size=1, buff_size=8*1024*1024)
    rospy.loginfo('Two vehicle inputs connected. Trajectory output: %s', output)
    try:
        while not rospy.is_shutdown():
            start = time.monotonic()
            vehicle.step()
            time.sleep(max(0, .04 - (time.monotonic() - start)))
    finally:
        sub.unregister()
        vehicle.close()


if __name__ == '__main__':
    main()
