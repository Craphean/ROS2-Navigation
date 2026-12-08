#!/usr/bin/env python3
"""Express Gazebo world odometry in each robot's spawn-relative odom frame."""
from math import atan2, cos, sin

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry


def main():
    rospy.init_node('sim_odom')
    x, y, yaw = rospy.get_param('~spawn')
    ns = rospy.get_namespace().strip('/')
    c, s = cos(yaw), sin(yaw)
    output = rospy.Publisher('odom', Odometry, queue_size=5)
    transforms = tf2_ros.TransformBroadcaster()

    def receive(msg):
        pose = msg.pose.pose
        dx, dy = pose.position.x - x, pose.position.y - y
        pose.position.x, pose.position.y = c * dx + s * dy, -s * dx + c * dy
        heading = 2 * atan2(pose.orientation.z, pose.orientation.w) - yaw
        pose.orientation.x = pose.orientation.y = 0.0
        pose.orientation.z, pose.orientation.w = sin(heading / 2), cos(heading / 2)
        msg.header.frame_id, msg.child_frame_id = ns + '/odom', ns + '/base_footprint'
        tf = TransformStamped(header=msg.header, child_frame_id=msg.child_frame_id)
        tf.transform.translation.x, tf.transform.translation.y = pose.position.x, pose.position.y
        tf.transform.rotation = pose.orientation
        transforms.sendTransform(tf)
        output.publish(msg)

    subscriber = rospy.Subscriber('world_odom', Odometry, receive, queue_size=5)
    rospy.spin()
    subscriber.unregister()


if __name__ == '__main__':
    main()
