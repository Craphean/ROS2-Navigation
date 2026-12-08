#!/usr/bin/env python3
"""Arbitrate autonomous and operator velocity in the Gazebo simulation."""
import math
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool, SetBoolResponse


def main():
    rospy.init_node('velocity_gate')
    output = rospy.Publisher('cmd_vel', Twist, queue_size=1)
    lock = threading.Lock()
    enabled = True
    command = None
    laser = None

    def select(req):
        nonlocal enabled, command
        with lock:
            enabled = req.data
            command = None
            output.publish(Twist())
        return SetBoolResponse(success=True, message='Navigation' if enabled else 'Teleoperation')

    def receive(msg, autonomous):
        nonlocal command
        with lock:
            if autonomous == enabled:
                command = (time.monotonic(), msg)

    def scan(msg):
        nonlocal laser
        values = [r for i, r in enumerate(msg.ranges)
                  if abs(msg.angle_min + i * msg.angle_increment) < .45
                  and math.isfinite(r) and r >= msg.range_min]
        laser = (time.monotonic(), min(values, default=math.inf))

    def tick(_event):
        with lock:
            now = time.monotonic()
            msg = command[1] if command and now - command[0] <= .3 else Twist()
            if not enabled and msg.linear.x > 0.0:
                if laser is None or now - laser[0] > .5 or laser[1] < .22:
                    msg = Twist()
            output.publish(msg)

    subscribers = [
        rospy.Subscriber('nav_cmd_vel', Twist, receive, True, queue_size=1),
        rospy.Subscriber('teleop_cmd_vel', Twist, receive, False, queue_size=1),
        rospy.Subscriber('scan', LaserScan, scan, queue_size=1),
    ]
    service = rospy.Service('velocity_gate/autonomous', SetBool, select)
    timer = rospy.Timer(rospy.Duration(.05), tick)
    rospy.spin()
    timer.shutdown()
    for sub in subscribers:
        sub.unregister()
    service.shutdown()


if __name__ == '__main__':
    main()
