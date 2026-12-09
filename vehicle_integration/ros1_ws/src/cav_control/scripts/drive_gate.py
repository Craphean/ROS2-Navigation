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
    shift_state = None
    shift_can = None
    shift_until = 0.
    trial = False
    trial_origin = None
    trial_until = 0.
    def __init__(self):
        self.interlock = TeamInterlock.for_autodrive('chassis-armed')
        self.trial = self.interlock is not None and os.environ.get('CAV_FIELD_TRIAL') == '1'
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
        if self.yhs_feedback_required and self.interlock:
            rospy.Service('~select_drive', SetBool, self.select_drive)

    @staticmethod
    def healthy(m):
        return (m.by_wire_enabled and m.vehicle_mode == 1
                and m.vehicle_bug_code == 0 and m.wheelbase > 0
                and all(map(math.isfinite, (m.speed_x, m.speed_y, m.x, m.y, m.heading,
                                            m.yaw_rate, m.wheelbase)))
                and not any((m.brake_override, m.steer_override, m.throttle_override,
                             m.brake_driver, m.throttle_driver,
                             m.brake_timeout, m.steer_timeout, m.throttle_timeout)))

    @classmethod
    def state_ok(cls, m):
        return cls.healthy(m) and m.gear_pos == 4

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
        ok = self.healthy(msg)
        self.store('state', msg, ok and msg.gear_pos == 4)
        now, wall = time.monotonic(), rospy.get_time()
        with self.lock:
            self.shift_state = ((msg, now) if ok and msg.gear_pos in (1, 4)
                                and abs(msg.speed_x) <= .01 and abs(msg.speed_y) <= .01
                                and fresh(msg.timestamp, wall) else None)

    def preview_cb(self, msg):
        self.store('preview', msg, self.preview_ok(msg))

    def can_cb(self, msg):
        # This driver republishes cached CAN fields on each localization callback.
        # ctrl_fb itself is emitted only for a checksum-valid chassis feedback frame.
        now = time.monotonic()
        healthy = (msg._connection_header.get('callerid') == self.driver_node
                   and msg.ctrl_fb_mode == 0 and math.isfinite(msg.ctrl_fb_velocity)
                   and math.isfinite(msg.ctrl_fb_steering))
        valid = healthy and msg.ctrl_fb_gear == 4
        with self.lock:
            self.shift_can = (now if healthy and msg.ctrl_fb_gear in (1, 4)
                              and abs(msg.ctrl_fb_velocity) <= .01 else None)
            if self.armed and (not valid or not self.can_fresh(now)):
                self.disarm('YHS chassis feedback lost or no longer in autonomous drive')
            self.can_received = now if valid else None
            self.can_speed = msg.ctrl_fb_velocity

    def can_fresh(self, now):
        return (not self.yhs_feedback_required or
                (self.can_received is not None and fresh(self.can_received, now)))

    def disarm(self, reason):
        self.shift_until = 0.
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

    def shift_ready(self, wall, now):
        return (self.interlock and self.interlock.peer_live() and not self.run_ended
                and self.current(self.shift_state, wall, now)
                and self.shift_can is not None and fresh(self.shift_can, now))

    def select_drive(self, request):
        if request.data and not self.graph_ok():
            return SetBoolResponse(False, 'Check the sole chassis command publisher')
        with self.lock:
            if not request.data:
                self.shift_until = 0.
                return SetBoolResponse(True, 'Drive selection canceled')
            now, wall = time.monotonic(), rospy.get_time()
            if self.armed or not self.shift_ready(wall, now):
                return SetBoolResponse(False, 'Need ready navigation and fresh stationary auto feedback in P or D')
            self.shift_until = now + 5.
            return SetBoolResponse(True, 'Requesting D at zero speed for up to five seconds')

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
            self.shift_until = 0.
            if self.trial:
                self.trial_origin = (self.state[0].x, self.state[0].y)
                self.trial_until = now + 10.
            self.armed = True
            return SetBoolResponse(True, 'armed')

    def tick(self):
        with self.lock:
            wall, now = rospy.get_time(), time.monotonic()
            if self.armed and (not self.can_fresh(now) or not all(
                    self.current(s, wall, now) for s in (self.state, self.preview))):
                self.disarm('state or preview timed out')
            if self.armed and self.trial:
                state = self.state[0]
                if now >= self.trial_until or math.dist(self.trial_origin, (state.x, state.y)) >= .8:
                    self.disarm('short trial limit reached')
                elif abs(self.preview[0].steering_cmd_front_wheel) > .22:
                    command = self.preview[0]
                    self.disarm('short trial steering limit exceeded: requested {:.3f} rad at {:.3f} m/s, '
                                'vehicle speed {:.3f} m/s and steering {:.3f} rad'.format(
                                    command.steering_cmd_front_wheel, command.speed_cmd, state.speed_x,
                                    state.steer_state_front_wheel))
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
                if self.trial and msg.speed_cmd == 0.:
                    msg.gear_cmd = 4
                    msg.steering_cmd_front_wheel = 0.
            elif self.shift_until > 0.:
                if now < self.shift_until and self.shift_ready(wall, now) and self.graph_ok():
                    msg.bywire_control_enable = 1
                    msg.gear_cmd = 4
                else:
                    self.shift_until = 0.
            self.pub.publish(msg)


if __name__ == '__main__':
    rospy.init_node('cav_drive_gate')
    gate = DriveGate()
    while not rospy.is_shutdown():
        start = time.monotonic()
        gate.tick()
        time.sleep(max(0., .02 - (time.monotonic() - start)))
