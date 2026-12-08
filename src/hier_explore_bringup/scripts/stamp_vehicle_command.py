#!/usr/bin/env python3
"""Publish stamped single-vehicle commands from the local Noetic planner."""
import math

import rospy
from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import LaserScan


def main():
    rospy.init_node('cav_cmd_stamp')
    stop = rospy.get_param('~approach_clearance', 1.2)
    output = rospy.Publisher('/robot1/cav/cmd_vel', TwistStamped, queue_size=1)
    last_scan = None

    def scan(msg):
        nonlocal last_scan
        if msg.ranges:
            values = (r for i, r in enumerate(msg.ranges)
                      if abs(msg.angle_min + i * msg.angle_increment) < .42
                      and math.isfinite(r) and msg.range_min <= r <= msg.range_max)
            last_scan = (msg.header.stamp, min(values, default=math.inf))

    def command(msg):
        now = rospy.Time.now()
        stamped = TwistStamped()
        stamped.header.stamp = now
        stamped.header.frame_id = 'robot1/base_footprint'
        if (msg._connection_header.get('callerid') == '/robot1/move_base'
                and last_scan and 0 <= (now - last_scan[0]).to_sec() <= .5
                and (msg.linear.x <= 0 or last_scan[1] >= stop)):
            stamped.twist = msg
        output.publish(stamped)

    subscribers = [rospy.Subscriber('/robot1/scan', LaserScan, scan, queue_size=1),
                   rospy.Subscriber('/robot1/cav/nav_cmd_vel', Twist, command, queue_size=1)]
    rospy.spin()
    for sub in subscribers:
        sub.unregister()


if __name__ == '__main__':
    main()
