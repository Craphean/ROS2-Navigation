#!/usr/bin/env python3
"""Convert Gazebo Classic's CPU multi-layer LaserScan point cloud to PointCloud2."""
import rospy
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud, PointCloud2


def main():
    rospy.init_node('lidar_cloud2')
    output = rospy.Publisher('points', PointCloud2, queue_size=2)
    octomap = rospy.Publisher('/octomap_cloud_input', PointCloud2, queue_size=2)

    def convert(msg):
        cloud = point_cloud2.create_cloud_xyz32(msg.header, [(p.x, p.y, p.z) for p in msg.points])
        output.publish(cloud)
        octomap.publish(cloud)

    subscriber = rospy.Subscriber('points_legacy', PointCloud, convert, queue_size=1, buff_size=2**20)
    rospy.spin()
    subscriber.unregister()


if __name__ == '__main__':
    main()
