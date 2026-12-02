#!/usr/bin/env python3
"""Vehicle state/trajectory edge and projected raw lidar, sharing one ROS 1 node."""
import os
from pathlib import Path
import sys
import time

import rospy
from sensor_msgs.msg import PointCloud2

from cloud_scan import Projection, xyz_fields
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros1_ws/src/cav_control/scripts'))
from ros1_vehicle import VehicleBridge
from scan_link import ScanLink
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
    scan = ScanLink('ros1', Path(os.environ['CAV_LINK_DIR']) / 'scan')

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
        scan.send_scan(msg.header.stamp.secs, msg.header.stamp.nsecs, ranges)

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
        # Exiting the process closes the scan socket after rospy callbacks finish.


if __name__ == '__main__':
    main()
