#!/usr/bin/env python3
"""Keep both move_base command channels tied to synchronized live feedback."""
import copy
import json
import math
import os
import threading

import numpy as np
from pathlib import Path
import signal
import subprocess
import sys
import time

import rospy
from geometry_msgs.msg import Twist, TwistStamped
from hier_explore_core.navigation import MoveBaseClient
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parent))
from team_sync import ROBOTS, TeamSync
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros1_ws/src/cav_control/scripts'))
from team_interlock import TeamInterlock


def stamp_s(msg):
    return msg.header.stamp.secs + msg.header.stamp.nsecs * 1e-9


class TeamGate:
    def __init__(self):
        if rospy.get_param('/use_sim_time', False):
            raise ValueError('Both robots must use the live wall clock')
        self.course = Path(rospy.get_param('~course', ''))
        self.scene = json.loads(Path(rospy.get_param('~scene', '')).read_text())
        self.explore = rospy.get_param('~explore', True)
        self.sync = TeamSync(rospy.get_param('~use_3d_gain', False),
                             rospy.get_param('~require_cav', False))
        if self.sync.require_cav:
            rospy.Subscriber('/robot1/cav/state_feedback', Header, self.cav_state, queue_size=1)
        self.interlock = TeamInterlock.for_autodrive('navigation-ready')
        self.short_trial = self.interlock is not None and not self.explore and os.getenv('CAV_FIELD_TRIAL') == '1'
        self.proc = None
        self.ever_ready = False
        self.failed_at = None
        self.failure = None
        self.previous_status = None
        self.last_status = 0.
        self.outputs, self.actions = {}, {}
        self.shared_maps = {}
        self.scan_clearance = {}
        self.lock = threading.RLock()
        self.approach = float(rospy.get_param('~approach_clearance', .45))
        self.subscribers = []
        self.nav_maps = {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer)

        self.site = None
        self.site_policy = None
        self.observed_body = rospy.get_param('~observed_body', [])
        expectation = rospy.get_param('~site_masks', '')
        if expectation:
            from site_keepout import MaskReadiness
            contract = json.loads(Path(expectation).read_text())
            self.site_policy = contract['policy']
            self.site = MaskReadiness(contract['masks'], self.scene)
            for robot in ROBOTS:
                self.nav_maps[robot] = rospy.Publisher(
                    f'/{robot}/navigation_map', OccupancyGrid, queue_size=1, latch=True)
                self.subscribers.append(rospy.Subscriber(
                    f'/{robot}/keepout_filter_mask', OccupancyGrid,
                    lambda msg, r=robot: self.site.mask(r, msg), queue_size=1))
        elif self.observed_body:
            for robot in ROBOTS:
                self.nav_maps[robot] = rospy.Publisher(
                    f'/{robot}/navigation_map', OccupancyGrid, queue_size=1, latch=True)
        self.status = rospy.Publisher('/team/status', String, queue_size=1, latch=True)
        rospy.Subscriber('/map', OccupancyGrid, lambda m: self.map_seen('world', m), queue_size=1)
        for robot in ROBOTS:
            rospy.Subscriber(f'/{robot}/map', OccupancyGrid, lambda m, r=robot: self.map_seen(r, m), queue_size=1)
            rospy.Subscriber(f'/{robot}/shared_map', OccupancyGrid, lambda m, r=robot: self.shared_map(r, m), queue_size=1)
            for key, typ in [('odom', Odometry), ('scan', LaserScan)] + (
                    [('points', PointCloud2)] if self.sync.use_cloud else []):
                name = robot + '/' + key
                rospy.Subscriber('/' + name, typ, lambda m, n=name: self.seen(n, m), queue_size=1)
            self.outputs[robot] = rospy.Publisher(f'/{robot}/cav/cmd_vel', TwistStamped, queue_size=1)
            rospy.Subscriber(f'/{robot}/cav/nav_cmd_vel', Twist, lambda m, r=robot: self.forward(r, m), queue_size=1)
            self.actions[robot] = MoveBaseClient(f'/{robot}/move_base')
        if self.sync.use_cloud:
            rospy.Subscriber('/octomap_point_cloud_centers', PointCloud2, lambda m: self.seen('octomap', m), queue_size=1, buff_size=16 * 1024 * 1024)
        self.timer = rospy.Timer(rospy.Duration(.05), lambda _event: self.tick())

    def now_s(self):
        return rospy.Time.now().to_nsec() * 1e-9

    def cav_state(self, msg):
        self.sync.observe('cav_state', msg.stamp.secs + msg.stamp.nsecs * 1e-9, self.now_s())

    def seen(self, name, msg):
        if isinstance(msg, Odometry):
            p = msg.pose.pose.position
            self.sync.odometry(name.split('/')[0], stamp_s(msg), self.now_s(), p.x, p.y)
            return
        if isinstance(msg, LaserScan):
            if not msg.ranges:
                return
            # A positive infinity is a scan's explicit clear beam up to its
            # sensor limit. NaN is unobserved and cannot establish clearance.
            values = (msg.range_max if r == math.inf else r for i, r in enumerate(msg.ranges)
                      if abs(msg.angle_min + i * msg.angle_increment) <= .42
                      and (r == math.inf or msg.range_min <= r <= msg.range_max))
            self.scan_clearance[name.split('/')[0]] = min(values, default=0.)
        if isinstance(msg, PointCloud2) and not (msg.width and msg.height):
            return
        self.sync.observe(name, stamp_s(msg), self.now_s())

    def map_seen(self, robot, msg):
        if msg.info.width and msg.info.height and msg.data and msg.header.frame_id.strip('/') == (
                'world' if robot == 'world' else robot + '/map'):
            self.sync.observe_map(robot, stamp_s(msg), self.now_s())
            if self.observed_body and robot in self.nav_maps:
                self.nav_maps[robot].publish(self.connect_start(robot, msg))

    def connect_start(self, robot, msg):
        # Only the current, unpadded body can bridge the scanner's near blind
        # area. Never clear a measured obstacle or persist inferred free cells.
        info = msg.info
        q = info.origin.orientation
        if (not 0 < info.resolution or len(msg.data) != info.width * info.height
                or any(abs(v) > 1.e-6 for v in (q.x, q.y, q.z))
                or abs(abs(q.w) - 1.) > 1.e-6):
            return msg
        try:
            tf = self.buffer.lookup_transform(msg.header.frame_id, robot + '/base_footprint', rospy.Time(0))
        except TransformException:
            return msg
        if not -.1 <= self.now_s() - stamp_s(tf) <= .5:
            return msg
        p, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        front, rear, half_width = self.observed_body
        origin, res = info.origin.position, info.resolution
        radius = math.hypot(max(front, rear), half_width)
        i0 = max(0, math.floor((p.x - radius - origin.x) / res))
        j0 = max(0, math.floor((p.y - radius - origin.y) / res))
        i1 = min(info.width, math.ceil((p.x + radius - origin.x) / res))
        j1 = min(info.height, math.ceil((p.y + radius - origin.y) / res))
        if i0 >= i1 or j0 >= j1:
            return msg
        x = origin.x + (np.arange(i0, i1) + .5) * res - p.x
        y = origin.y + (np.arange(j0, j1)[:, None] + .5) * res - p.y
        along, across = c * x + s * y, -s * x + c * y
        # Require the entire cell to be inside the body at any orientation.
        inset = .5 * res * (abs(c) + abs(s))
        inside = ((along >= -rear + inset) & (along <= front - inset)
                  & (np.abs(across) <= half_width - inset))
        data = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width).copy()
        patch = data[j0:j1, i0:i1]
        patch[inside & (patch == -1)] = 0
        result = copy.copy(msg)
        result.data = data.ravel().tolist()
        return result

    def shared_map(self, robot, msg):
        if msg.header.frame_id != robot + '/map' or not (msg.info.width and msg.info.height and msg.data):
            return
        if self.site:
            mask = self.site.maps.get(robot)
            if mask is None:
                return
            expected = self.site.expected[robot]
            res = float(msg.info.resolution)
            h, w = msg.info.height, msg.info.width
            if not res > 0 or h * w > 16_000_000:
                return
            x0, y0 = msg.info.origin.position.x, msg.info.origin.position.y
            u, v = expected['origin']
            grid_x = np.floor((x0 + (np.arange(w) + .5) * res - u) / expected['resolution']).astype(int)
            grid_y = np.floor((y0 + (np.arange(h) + .5) * res - v) / expected['resolution']).astype(int)
            valid_x = (grid_x >= 0) & (grid_x < mask.shape[1])
            valid_y = (grid_y >= 0) & (grid_y < mask.shape[0])
            permitted = valid_y[:, None] & valid_x[None, :]
            permitted &= mask[np.ix_(grid_y.clip(0, mask.shape[0] - 1), grid_x.clip(0, mask.shape[1] - 1))] == 0
            output = copy.deepcopy(msg)
            output.data = np.where(permitted, np.asarray(msg.data).reshape(h, w), 100).astype(np.int8).ravel().tolist()
            self.nav_maps[robot].publish(output)
        self.shared_maps[robot] = stamp_s(msg)

    def zero(self):
        cmd = TwistStamped()
        cmd.header.stamp = rospy.Time.now()
        cmd.header.frame_id = 'base_footprint'
        return cmd

    def forward(self, robot, velocity):
        publisher = velocity._connection_header.get('callerid')
        if publisher != f'/{robot}/move_base':
            self.outputs[robot].publish(self.zero())
            return
        cmd = self.zero()
        with self.lock:
            armed = not self.interlock or (
                (self.proc is not None or self.short_trial) and self.interlock.peer_live())
            limit = self.scan_clearance.get(robot, 0.)
            if (armed and self.failure is None and self.sync.allow_command(stamp_s(cmd), self.now_s())
                    and (velocity.linear.x <= 0. or limit >= self.approach)):
                cmd.twist = velocity
            self.outputs[robot].publish(cmd)

    def start_coordinator(self):
        from xml.etree.ElementTree import Element, SubElement, ElementTree
        import yaml

        root = Element('launch')
        entry = SubElement(root, 'node', pkg='hier_explore_core', type='coordinator_node',
                           name='multi_robot_coordinator', output='screen')
        params = yaml.safe_load((self.course / 'config/coordinator_params.yaml').read_text())
        params.update(robot_namespaces=list(ROBOTS), use_3d_gain=self.sync.use_cloud,
                      convergence_require_3d=self.sync.use_cloud)
        for robot in ROBOTS:
            params[robot + '_init_pose'] = self.scene[robot]
        SubElement(entry, 'rosparam').text = yaml.safe_dump(params)
        staged = Path(rospy.get_param('~coordinator_launch'))
        ElementTree(root).write(str(staged), encoding='utf-8')
        self.proc = subprocess.Popen(['roslaunch', str(staged)], start_new_session=True)

    def tick(self):
        now = self.now_s()
        frames = {}
        missing_maps = [r + '/shared_map' for r in ROBOTS
                        if not -.1 <= now - self.shared_maps.get(r, 0.) <= 4.]
        site_missing = []
        for robot in ROBOTS:
            try:
                tf = self.buffer.lookup_transform('world', robot + '/base_footprint', rospy.Time(0))
                frames[robot] = -0.1 <= now - stamp_s(tf) <= 1.
                if self.site:
                    p = tf.transform.translation
                    if not (self.nav_maps[robot].get_num_connections() > 0
                            and self.site.position_ok(robot, (p.x, p.y))):
                        site_missing.append(robot + '/site_keepout')
            except TransformException:
                frames[robot] = False
        servers = {r: client.ready() for r, client in self.actions.items()}
        with self.lock:
            self._update_ready(now, frames, servers, missing_maps, site_missing)

    def _update_ready(self, now, frames, servers, missing_maps, site_missing):
        missing = self.sync.check(now, frames, servers)
        if site_missing or missing_maps:
            missing.extend(site_missing + missing_maps)
            self.sync.ready = False
        if self.proc and self.proc.poll() is not None:
            self.failure = f'Coordinator exited ({self.proc.returncode})'
        armed = self.interlock is None or self.interlock.peer_live()
        if self.interlock:
            if self.proc and not armed:
                self.failure = 'Chassis disarmed; ending this exploration run'
            self.interlock.signal(not missing and not self.failure)
        if missing:
            if self.ever_ready and self.failed_at is None:
                self.failed_at = time.monotonic()
            if self.failed_at is not None and time.monotonic() - self.failed_at >= 3.:
                self.failure = 'Team feedback lost: ' + ', '.join(missing)
            for out in self.outputs.values():
                out.publish(self.zero())
        else:
            self.failed_at = None
            self.ever_ready = True
            if self.explore and armed and self.proc is None and not self.failure:
                self.start_coordinator()
        report = json.dumps({**({'site_keepout_policy':self.site_policy} if self.site else {}),
                             **({'chassis_armed': armed} if self.interlock else {}),
                             'ready': self.sync.ready and not self.failure, 'missing': missing,
                             'coordinator': bool(self.proc and self.proc.poll() is None),
                             'failure': self.failure})
        if self.previous_status != report or time.monotonic() - self.last_status > 1:
            self.status.publish(String(data=report))
            if report != self.previous_status:
                rospy.loginfo(report)
            self.previous_status = report
            self.last_status = time.monotonic()

    def close(self):
        if self.interlock:
            self.interlock.signal(False)
        if not rospy.is_shutdown():
            for out in self.outputs.values():
                out.publish(self.zero())
        if self.proc and self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()


def main():
    rospy.init_node('team_gate')
    team = TeamGate()
    try:
        while not rospy.is_shutdown() and team.failure is None:
            time.sleep(.1)
        if team.failure:
            raise RuntimeError(team.failure)
    finally:
        team.timer.shutdown()
        team.timer.join()
        team.close()


if __name__ == '__main__':
    main()
