#!/usr/bin/env python3
"""Keep both final Nav2 command channels tied to synchronized live feedback."""
import json
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from team_sync import ROBOTS, TeamSync
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros1_ws/src/cav_control/scripts'))
from team_interlock import TeamInterlock


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class TeamGate(Node):
    def __init__(self):
        super().__init__('team_gate')
        if self.get_parameter('use_sim_time').value:
            raise ValueError('Both robots must use the live wall clock')
        self.course = Path(self.declare_parameter('course', '').value)
        self.scene = json.loads(Path(self.declare_parameter('scene', '').value).read_text())
        self.explore = self.declare_parameter('explore', True).value
        self.sync = TeamSync(self.declare_parameter('use_3d_gain', False).value,
                             self.declare_parameter('require_cav', False).value)
        if self.sync.require_cav:
            self.create_subscription(Header, '/robot1/cav/state_feedback', self.cav_state, 1)
        self.interlock = TeamInterlock.for_autodrive('navigation-ready')
        self.proc = None
        self.ever_ready = False
        self.failed_at = None
        self.failure = None
        self.previous_status = None
        self.last_status = 0.
        self.outputs, self.actions = {}, {}
        self.shared_maps = {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.site = None
        self.site_policy = None
        expectation = self.declare_parameter('site_masks', '').value
        if expectation:
            from nav2_msgs.msg import CostmapFilterInfo
            from site_keepout import MaskReadiness
            contract = json.loads(Path(expectation).read_text())
            self.site_policy = contract['policy']
            self.site = MaskReadiness(contract['masks'], self.scene)
            for robot in ROBOTS:
                self.create_subscription(OccupancyGrid, f'/{robot}/keepout_filter_mask',
                                         lambda m, r=robot: self.site.mask(r,m), latched)
                self.create_subscription(CostmapFilterInfo, f'/{robot}/keepout_costmap_filter_info',
                                         lambda m, r=robot: self.site.info(r,m), latched)
            self.create_timer(.5, lambda: self.site.check_connections(self))
        self.status = self.create_publisher(String, '/team/status', latched)
        self.create_subscription(OccupancyGrid, '/map', lambda m: self.map_seen('world', m), latched)
        for robot in ROBOTS:
            self.create_subscription(OccupancyGrid, f'/{robot}/map',
                                     lambda m, r=robot: self.map_seen(r, m), latched)
            self.create_subscription(OccupancyGrid, f'/{robot}/shared_map',
                                     lambda m, r=robot: self.shared_map(r, m), latched)
            for key, typ in [('odom', Odometry), ('scan', LaserScan)] + (
                    [('points', PointCloud2)] if self.sync.use_cloud else []):
                name = robot + '/' + key
                self.create_subscription(typ, '/' + name,
                                         lambda m, n=name: self.seen(n, m), qos_profile_sensor_data)
            self.outputs[robot] = self.create_publisher(TwistStamped, f'/{robot}/cav/cmd_vel', 1)
            self.create_subscription(TwistStamped, f'/{robot}/cav/nav_cmd_vel',
                                     lambda m, r=robot: self.forward(r, m), 1)
            self.actions[robot] = (ActionClient(self, NavigateToPose, f'/{robot}/navigate_to_pose'),
                                   ActionClient(self, NavigateThroughPoses, f'/{robot}/navigate_through_poses'))
        if self.sync.use_cloud:
            self.create_subscription(PointCloud2, '/octomap_point_cloud_centers',
                                     lambda m: self.seen('octomap', m), qos_profile_sensor_data)
        self.create_timer(.05, self.tick)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cav_state(self, msg):
        self.sync.observe('cav_state', msg.stamp.sec + msg.stamp.nanosec * 1e-9, self.now_s())

    def seen(self, name, msg):
        if isinstance(msg, Odometry):
            p = msg.pose.pose.position
            self.sync.odometry(name.split('/')[0], stamp_s(msg), self.now_s(), p.x, p.y)
            return
        if isinstance(msg, LaserScan) and not msg.ranges:
            return
        if isinstance(msg, PointCloud2) and not (msg.width and msg.height):
            return
        self.sync.observe(name, stamp_s(msg), self.now_s())

    def map_seen(self, robot, msg):
        if msg.info.width and msg.info.height and msg.data and msg.header.frame_id.strip('/') == (
                'world' if robot == 'world' else 'map'):
            self.sync.observe_map(robot, stamp_s(msg), self.now_s())

    def shared_map(self, robot, msg):
        if msg.header.frame_id == 'map' and msg.info.width and msg.info.height and msg.data:
            self.shared_maps[robot] = stamp_s(msg)

    def zero(self):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_footprint'
        return cmd

    def forward(self, robot, cmd):
        if self.interlock and (self.proc is None or not self.interlock.peer_live()):
            self.outputs[robot].publish(self.zero())
            return
        self.outputs[robot].publish(cmd if self.sync.allow_command(stamp_s(cmd), self.now_s())
                                    and self.failure is None else self.zero())

    def start_coordinator(self):
        from ament_index_python.packages import get_package_prefix
        entry = Path(get_package_prefix('hier_explore_core')) / 'lib/hier_explore_core/coordinator_node'
        args = [str(entry),
                '--ros-args', '--params-file', str(self.course/'config/coordinator_params.yaml'),
                '-p', 'use_sim_time:=false', '-p', "robot_namespaces:=['robot1','robot2']",
                '-p', 'backup_recovery_enable:=false',
                '-p', 'use_3d_gain:=' + str(self.sync.use_cloud).lower()]
        if not self.sync.use_cloud:
            args.extend(['-p', 'convergence_require_3d:=false'])
        for robot in ROBOTS:
            pose = [float(v) for v in self.scene[robot]]
            args.extend(['-p', f'{robot}_init_pose:=' + json.dumps(pose)])
        self.proc = subprocess.Popen(args)

    def tick(self):
        now = self.now_s()
        frames = {}
        missing_maps = [r + '/shared_map' for r in ROBOTS
                        if not -.1 <= now - self.shared_maps.get(r, 0.) <= 4.]
        site_missing = []
        for robot in ROBOTS:
            try:
                tf = self.buffer.lookup_transform('world', robot + '/base_footprint', Time())
                frames[robot] = -0.1 <= now - stamp_s(tf) <= 1.
                if self.site:
                    p = tf.transform.translation
                    if not (self.site.info_ok[robot] and self.site.connections[robot]
                            and self.site.position_ok(robot,(p.x,p.y))):
                        site_missing.append(robot + '/site_keepout')
            except TransformException:
                frames[robot] = False
        servers = {r: all(a.server_is_ready() for a in clients) for r, clients in self.actions.items()}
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
                self.get_logger().info(report)
            self.previous_status = report
            self.last_status = time.monotonic()

    def close(self):
        if self.interlock:
            self.interlock.signal(False)
        if rclpy.ok():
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
    rclpy.init()
    node = TeamGate()
    try:
        while rclpy.ok() and node.failure is None:
            rclpy.spin_once(node, timeout_sec=.2)
        if node.failure:
            raise RuntimeError(node.failure)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
