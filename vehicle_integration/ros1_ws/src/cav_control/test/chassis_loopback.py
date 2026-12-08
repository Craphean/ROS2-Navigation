#!/usr/bin/env python3
"""ROS 1 transport + compiled controller + drive gate, using a synthetic chassis."""
import threading
import time
import unittest
from pathlib import Path
import sys

import rospkg
import rospy
import rostest
from cav_msgs.msg import Control, VehicleState
from std_srvs.srv import SetBool
from geometry_msgs.msg import TwistStamped

sys.path.insert(0, str(Path(rospkg.RosPack().get_path('cav_control')) / 'scripts'))


class ChassisLoopback(unittest.TestCase):
    def test_preview_arm_takeover(self):
        self.velocity = 0.
        self.override = False
        self.send_state = True
        self.last = None
        stop = threading.Event()
        command = rospy.Publisher('/robot1/cav/cmd_vel', TwistStamped, queue_size=1)
        state = rospy.Publisher('/cav_loopback/state', VehicleState, queue_size=1)
        rospy.Subscriber('/cav_loopback/received', Control, self.received, queue_size=1)

        def pump():
            while not stop.is_set() and not rospy.is_shutdown():
                t = rospy.get_time()
                if self.send_state:
                    state.publish(VehicleState(timestamp=t, wheelbase=1., vehicle_mode=1, gear_pos=4,
                                               by_wire_enabled=True, steer_override=self.override))
                velocity = TwistStamped()
                velocity.header.stamp = rospy.Time.from_sec(t)
                velocity.header.frame_id = 'robot1/base_footprint'
                velocity.twist.linear.x = self.velocity
                command.publish(velocity)
                stop.wait(.025)

        sender = threading.Thread(target=pump, daemon=True)
        sender.start()
        try:
            rospy.wait_for_service('/cav_drive_gate/arm', timeout=10)
            arm = rospy.ServiceProxy('/cav_drive_gate/arm', SetBool)
            self.wait(lambda: self.last and self.last.bywire_control_enable == 0)
            self.wait(lambda: arm(True).success)
            self.velocity = .2
            self.wait(lambda: self.last.speed_cmd > .19 and self.last.bywire_control_enable == 1)
            self.override = True
            self.wait(lambda: self.last.speed_cmd == 0 and self.last.bywire_control_enable == 0)
            self.override = False
            self.velocity = 0.
            # Confirm newly arrived disarmed samples after override is cleared.
            stamp = rospy.get_time() + .2
            self.wait(lambda: self.last.timestamp >= stamp and self.last.bywire_control_enable == 0)
            self.wait(lambda: arm(True).success)
            self.velocity = .2
            self.wait(lambda: self.last.speed_cmd > .19)
            self.send_state = False
            self.wait(lambda: self.last.speed_cmd == 0 and self.last.bywire_control_enable == 0)
        finally:
            stop.set()
            sender.join(timeout=2)
            command.unregister()

    def received(self, msg):
        self.last = msg

    def wait(self, condition):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(.02)
        self.fail('Timed out waiting for expected chassis feedback')


if __name__ == '__main__':
    rospy.init_node('chassis_loopback_test')
    rostest.rosrun('cav_control', 'chassis_loopback', ChassisLoopback)
