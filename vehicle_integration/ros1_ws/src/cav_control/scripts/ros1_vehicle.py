#!/usr/bin/env python3
import math
import os
import sys
import threading
import time

import rospy
from cav_msgs.msg import PlanedPath, Point, VehicleState

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from link import Link, fresh, host_monotonic
from motion import local_arc, rear_axle


class VehicleBridge:
    def __init__(self):
        self.link = Link('ros1')
        self.lock = threading.Lock()
        self.state = None
        self.command = None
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
        self.sub = rospy.Subscriber('/VehicleState', VehicleState, self.receive, queue_size=1)

    def receive(self, msg):
        if math.isfinite(msg.heading):
            msg.x, msg.y, msg.speed_x, msg.speed_y = rear_axle(
                msg.x, msg.y, msg.heading, msg.speed_x, msg.speed_y, msg.yaw_rate, self.ref_x, self.ref_y)
            msg.heading = math.remainder(msg.heading, 2 * math.pi)
        data = (msg.timestamp, msg.x, msg.y, msg.heading, msg.speed_x, msg.speed_y,
                msg.yaw_rate, msg.wheelbase)
        valid = (all(map(math.isfinite, data)) and msg.wheelbase > 0
                 and fresh(msg.timestamp, rospy.get_time()))
        with self.lock:
            if self.link.sock.fileno() == -1:
                return
            self.state = (host_monotonic(), data) if valid else None
            if valid:
                self.normalized.publish(msg)
                self.link.send(data)

    def step(self):
        new = self.link.latest(3)
        if new is not None:
            self.command = new
        now, wall = host_monotonic(), rospy.get_time()
        with self.lock:
            state = self.state
        pts = []
        if (state and self.command and fresh(state[0], now) and fresh(state[1][0], wall)
                and fresh(self.command[0], now) and fresh(self.command[1], wall)):
            _, x, y, heading, _, _, _, wheelbase = state[1]
            _, _, v, omega = self.command
            pts = local_arc(x, y, heading, wheelbase, v, omega, self.max_speed, self.max_angle)
            if not pts and (v != 0 or omega != 0):
                rospy.logwarn_throttle(2, 'Rejected unsupported velocity or steering request')
        self.publish(pts, min(wall, state[1][0], self.command[1]) if pts else wall)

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
        try:
            if not rospy.is_shutdown():
                self.publish([], rospy.get_time())
        finally:
            with self.lock:
                self.link.close()


if __name__ == '__main__':
    rospy.init_node('nav2_cav_vehicle')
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
