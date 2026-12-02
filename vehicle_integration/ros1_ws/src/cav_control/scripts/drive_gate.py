#!/usr/bin/env python3
"""Final ROS 1 output for the cav_msgs speed-command chassis."""
import math
import os
import sys
import threading
import time

import rospy
from cav_msgs.msg import Control, VehicleState
from std_srvs.srv import SetBool, SetBoolResponse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from link import fresh
from team_interlock import TeamInterlock


class DriveGate:
    interlock = None
    run_ended = False
    yhs_feedback_required = False
    can_received = None
    can_speed = 0.
    def __init__(self):
        self.interlock = TeamInterlock.for_autodrive('chassis-armed')
        self.lock = threading.Lock()
        self.armed = False
        self.state = self.preview = None
        self.sequence = 0
        self.max_speed = float(rospy.get_param('~max_speed'))
        self.max_angle = float(rospy.get_param('~max_angle'))
        self.driver_node = rospy.get_param('~driver_node', '')
        if (rospy.get_param('/use_sim_time', False) or not math.isfinite(self.max_speed)
                or self.max_speed <= 0 or not 0 < self.max_angle < math.pi / 2):
            raise ValueError('Hardware output requires wall time and valid vehicle limits')
        if rospy.resolve_name('command') == '/robot1/cav/control_preview':
            raise ValueError('Chassis output must be separate from the preview')
        self.pub = rospy.Publisher('command', Control, queue_size=1)
        rospy.Subscriber('state', VehicleState, self.state_cb, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber('/robot1/cav/control_preview', Control, self.preview_cb, queue_size=1,
                         tcp_nodelay=True)
        self.yhs_feedback_required = (self.driver_node == '/cav_bywire_fr'
                                      or bool(os.environ.get('YHS_FEEDBACK_TOPIC')))
        if self.yhs_feedback_required:
            from yhs_can_msgs.msg import ctrl_fb
            rospy.Subscriber(os.environ.get('YHS_FEEDBACK_TOPIC') or '/ctrl_fb', ctrl_fb,
                             self.can_cb, queue_size=1, tcp_nodelay=True)
        rospy.Service('~arm', SetBool, self.arm)

    @staticmethod
    def state_ok(m):
        return (m.by_wire_enabled and m.vehicle_mode == 1 and m.gear_pos == 4
                and m.vehicle_bug_code == 0 and m.wheelbase > 0
                and all(map(math.isfinite, (m.speed_x, m.speed_y, m.x, m.y, m.heading,
                                            m.yaw_rate, m.wheelbase)))
                and not any((m.brake_override, m.steer_override, m.throttle_override,
                             m.brake_driver, m.throttle_driver,
                             m.brake_timeout, m.steer_timeout, m.throttle_timeout)))

    def preview_ok(self, m):
        return (m.bywire_control_enable == 1 and 0 <= m.speed_cmd <= self.max_speed
                and abs(m.steering_cmd_front_wheel) <= self.max_angle + 1e-8
                and m.gear_cmd in (0, 4) and (m.speed_cmd == 0 or m.gear_cmd == 4))

    def store(self, attr, msg, valid):
        wall, now = rospy.get_time(), time.monotonic()
        with self.lock:
            old = getattr(self, attr)
            if self.armed and (not self.current(old, wall, now) or not valid
                               or not fresh(msg.timestamp, wall) or msg.timestamp <= old[0].timestamp):
                self.disarm('invalid, interrupted or out-of-order ' + attr)
            setattr(self, attr, (msg, now) if valid and fresh(msg.timestamp, wall) else None)

    @staticmethod
    def current(sample, wall, now):
        return sample is not None and fresh(sample[0].timestamp, wall) and fresh(sample[1], now)

    def state_cb(self, msg):
        self.store('state', msg, self.state_ok(msg))

    def preview_cb(self, msg):
        self.store('preview', msg, self.preview_ok(msg))

    def can_cb(self, msg):
        # This driver republishes cached CAN fields on each localization callback.
        # ctrl_fb itself is emitted only for a checksum-valid chassis feedback frame.
        now = time.monotonic()
        valid = (msg._connection_header.get('callerid') == self.driver_node
                 and msg.ctrl_fb_mode == 0 and msg.ctrl_fb_gear == 4
                 and math.isfinite(msg.ctrl_fb_velocity) and math.isfinite(msg.ctrl_fb_steering))
        with self.lock:
            if self.armed and (not valid or not self.can_fresh(now)):
                self.disarm('YHS chassis feedback lost or no longer in autonomous drive')
            self.can_received = now if valid else None
            self.can_speed = msg.ctrl_fb_velocity

    def can_fresh(self, now):
        return (not self.yhs_feedback_required or
                (self.can_received is not None and fresh(self.can_received, now)))

    def disarm(self, reason):
        if self.armed:
            if self.interlock:
                self.interlock.signal(False)
                self.run_ended = True
            rospy.logwarn('Chassis output disarmed: %s', reason)
        self.armed = False

    def graph_ok(self):
        if not self.driver_node.startswith('/'):
            return False
        status, _, system = rospy.get_master().getSystemState()
        if status != 1:
            return False
        topic = rospy.resolve_name('command')
        pubs, subs, _ = system
        return (self.pub.get_num_connections() > 0
                and set(dict(pubs).get(topic, [])) == {rospy.get_name()}
                and self.driver_node in dict(subs).get(topic, []))

    def arm(self, request):
        if request.data:
            try:
                if not self.graph_ok():
                    return SetBoolResponse(False, 'Check driver_node, chassis subscriber and sole command publisher')
            except Exception as exc:
                return SetBoolResponse(False, 'Cannot verify ROS master graph: ' + str(exc))
        with self.lock:
            if not request.data:
                self.disarm('operator request')
                return SetBoolResponse(True, 'disarmed')
            wall, now = rospy.get_time(), time.monotonic()
            if not all(self.current(s, wall, now) for s in (self.state, self.preview)):
                return SetBoolResponse(False, 'Need fresh auto/drive/by-wire state, no overrides or faults, and preview')
            if not self.can_fresh(now) or abs(self.can_speed) > .01:
                return SetBoolResponse(False, 'Need fresh stationary /ctrl_fb from the YHS driver in auto and drive')
            if self.interlock and (self.run_ended or not self.interlock.peer_live()):
                return SetBoolResponse(False, 'Wait for ready navigation; restart the experiment after a disarm')
            if abs(self.state[0].speed_y) > .01 or abs(self.state[0].speed_x) > .01 or self.preview[0].speed_cmd != 0:
                return SetBoolResponse(False, 'Stand still and cancel the existing navigation goal first')
            self.armed = True
            return SetBoolResponse(True, 'armed')

    def tick(self):
        with self.lock:
            wall, now = rospy.get_time(), time.monotonic()
            if self.armed and (not self.can_fresh(now) or not all(
                    self.current(s, wall, now) for s in (self.state, self.preview))):
                self.disarm('state or preview timed out')
            if self.interlock:
                if self.armed and not self.interlock.peer_live():
                    self.disarm('team navigation lost readiness')
                self.interlock.signal(self.armed)
            msg = Control()
            msg.timestamp = wall
            self.sequence = (self.sequence + 1) % 100001
            msg.count = self.sequence
            if self.armed:
                src = self.preview[0]
                msg.bywire_control_enable = 1
                msg.speed_cmd = src.speed_cmd
                msg.steering_cmd_front_wheel = src.steering_cmd_front_wheel
                msg.gear_cmd = src.gear_cmd
            self.pub.publish(msg)


if __name__ == '__main__':
    rospy.init_node('cav_drive_gate')
    gate = DriveGate()
    while not rospy.is_shutdown():
        start = time.monotonic()
        gate.tick()
        time.sleep(max(0., .02 - (time.monotonic() - start)))
