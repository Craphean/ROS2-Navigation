import importlib.util
import os
import tempfile
import time
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, patch
import sys

KIT = Path(__file__).resolve().parents[1]
SCRIPTS = KIT / 'ros1_ws/src/cav_control/scripts'
sys.path.insert(0, str(SCRIPTS))


class ChassisGate(unittest.TestCase):
    def setUp(self):
        ros = MagicMock()
        ros.get_time.return_value = 105.
        ros.get_name.return_value = '/cav_drive_gate'
        ros.resolve_name.return_value = '/Control'
        self.master = ros.get_master()
        self.master.getSystemState.return_value = (1, '', [[('/Control', ['/cav_drive_gate'])],
                                                           [('/Control', ['/can_driver'])], []])
        def control():
            return NS(speed_cmd=0., steering_cmd_front_wheel=0., gear_cmd=0, bywire_control_enable=0)
        types = {'rospy': ros, 'cav_msgs.msg': NS(Control=control, VehicleState=object),
                 'std_srvs.srv': NS(SetBool=object, SetBoolResponse=lambda ok, msg: NS(success=ok))}
        spec = importlib.util.spec_from_file_location('gate_under_test', SCRIPTS/'drive_gate.py')
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, types):
            spec.loader.exec_module(module)
        gate = self.g = module.DriveGate.__new__(module.DriveGate)
        gate.lock = threading.Lock()
        gate.armed = False
        gate.preview = gate.state = None
        gate.driver_node, gate.max_speed, gate.max_angle = '/can_driver', .4, .4
        gate.pub, gate.sequence = MagicMock(), 0
        gate.pub.get_num_connections.return_value = 1
        self.ros = ros
        self.s = NS(timestamp=105., x=0., y=0., heading=0., speed_x=0., speed_y=0., yaw_rate=0.,
                    steer_state_front_wheel=0.,
                    wheelbase=1., gear_pos=4, vehicle_mode=1, vehicle_bug_code=0, by_wire_enabled=True,
                    brake_driver=False, throttle_driver=False, brake_override=False, throttle_override=False,
                    steer_override=False, brake_timeout=False, throttle_timeout=False, steer_timeout=False)
        self.p = control()
        self.p.timestamp, self.p.bywire_control_enable, self.p.gear_cmd = 105., 1, 4
        gate.state_cb(self.s)
        gate.preview_cb(self.p)

    def arm(self):
        return self.g.arm(NS(data=True)).success

    def output(self):
        self.g.tick()
        return self.g.pub.publish.call_args.args[0]

    def test_explicit_arm_takeover_latches(self):
        self.assertEqual(self.output().bywire_control_enable, 0)
        self.assertTrue(self.arm())
        self.ros.get_time.return_value += .04
        self.g.preview_cb(NS(**{**vars(self.p), 'speed_cmd': .2, 'timestamp': 105.04}))
        self.assertEqual(self.output().speed_cmd, .2)
        self.g.state_cb(NS(**{**vars(self.s), 'steer_override': True, 'timestamp': 105.04}))
        self.g.state_cb(NS(**{**vars(self.s), 'timestamp': 105.04}))
        stopped = self.output()
        self.assertEqual((stopped.bywire_control_enable, stopped.speed_cmd), (0, 0))
        self.assertFalse(self.arm())  # old nonzero request

    def test_faults_and_mode_block_arming(self):
        for field, value in [('vehicle_mode', 0), ('gear_pos', 2), ('by_wire_enabled', False),
                             ('brake_driver', True), ('steer_timeout', True), ('vehicle_bug_code', 1),
                             ('speed_x', .2), ('wheelbase', 0)]:
            with self.subTest(field=field):
                self.g.state_cb(NS(**{**vars(self.s), field: value}))
                self.assertFalse(self.arm())
        self.g.state_cb(self.s)
        self.master.getSystemState.return_value[2][0][0][1].append('/other')
        self.assertFalse(self.arm())

    def test_timeout_does_not_auto_rearm(self):
        self.assertTrue(self.arm())
        self.ros.get_time.return_value += .3
        self.assertEqual(self.output().bywire_control_enable, 0)
        self.g.state_cb(NS(**{**vars(self.s), 'timestamp': 105.3}))
        self.g.preview_cb(NS(**{**vars(self.p), 'timestamp': 105.3}))
        self.assertEqual(self.output().bywire_control_enable, 0)
        self.assertTrue(self.arm())
        self.g.arm(NS(data=False))
        self.assertEqual(self.output().bywire_control_enable, 0)

    def test_hybrid_requires_live_navigation_and_latches_after_loss(self):
        from team_interlock import TeamInterlock
        with tempfile.TemporaryDirectory() as tmp:
            self.g.interlock = TeamInterlock('chassis-armed', tmp)
            nav = TeamInterlock('navigation-ready', tmp)
            self.assertFalse(self.arm())
            nav.signal(True)
            self.assertTrue(self.arm())
            self.assertEqual(self.output().bywire_control_enable, 1)
            self.assertTrue(nav.peer_live())
            old = time.time() - 2
            os.utime(nav.local, (old, old))
            self.assertEqual(self.output().bywire_control_enable, 0)
            self.assertFalse(nav.peer_live())
            nav.signal(False)
            nav.signal(True)
            self.assertFalse(self.arm())

    def test_yhs_stale_can_blocks_motion_even_with_fresh_vehicle_state(self):
        self.g.yhs_feedback_required = True
        msg = NS(_connection_header={'callerid':'/wrong'}, ctrl_fb_mode=0, ctrl_fb_gear=4,
                 ctrl_fb_velocity=0., ctrl_fb_steering=0.)
        self.g.can_cb(msg)
        self.assertFalse(self.arm())
        msg._connection_header['callerid'] = '/can_driver'
        self.g.can_cb(msg)
        self.assertTrue(self.arm())
        self.g.can_received -= .3
        self.assertEqual(self.output().bywire_control_enable, 0)
        self.assertFalse(self.arm())
        self.g.can_cb(msg)
        self.assertTrue(self.arm())
        msg.ctrl_fb_mode = 1
        self.g.can_cb(msg)
        self.assertFalse(self.g.armed)

    def test_malformed_command_disarms(self):
        self.assertTrue(self.arm())
        self.g.preview_cb(NS(**{**vars(self.p), 'speed_cmd': float('nan')}))
        self.assertFalse(self.g.armed)

    def test_stationary_drive_selection_does_not_arm(self):
        from team_interlock import TeamInterlock
        with tempfile.TemporaryDirectory() as tmp:
            self.g.interlock = TeamInterlock('chassis-armed', tmp)
            nav = TeamInterlock('navigation-ready', tmp)
            nav.signal(True)
            self.g.yhs_feedback_required = True
            parked = NS(**{**vars(self.s), 'gear_pos': 1})
            feedback = NS(_connection_header={'callerid': '/can_driver'}, ctrl_fb_mode=0,
                          ctrl_fb_gear=1, ctrl_fb_velocity=0., ctrl_fb_steering=0.)
            self.g.state_cb(parked)
            self.g.can_cb(feedback)
            self.assertFalse(self.arm())
            self.assertTrue(self.g.select_drive(NS(data=True)).success)
            shifted = self.output()
            self.assertEqual((shifted.gear_cmd, shifted.speed_cmd, shifted.steering_cmd_front_wheel),
                             (4, 0., 0.))
            self.assertFalse(self.g.armed)
            self.assertFalse(nav.peer_live())
            self.g.can_cb(NS(**{**vars(feedback), 'ctrl_fb_velocity': .02}))
            self.assertEqual(self.output().gear_cmd, 0)
            self.assertFalse(self.g.select_drive(NS(data=True)).success)

    def test_short_trial_rejects_turn_before_publishing(self):
        self.g.trial = True
        self.assertTrue(self.arm())
        self.g.preview_cb(NS(**{**vars(self.p), 'speed_cmd': .15,
                               'steering_cmd_front_wheel': .23, 'timestamp': 105.01}))
        msg = self.output()
        self.assertEqual((msg.speed_cmd, msg.bywire_control_enable), (0., 0))
        self.assertFalse(self.g.armed)
