#!/usr/bin/env python3
"""Read-only ROS 2 acceptance observer; run before starting the hybrid launch."""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

from team_sync import ROBOTS


class Acceptance(Node):
    def __init__(self):
        super().__init__('team_acceptance')
        self.team = {}
        self.start_cells = self.max_cells = None
        self.poses = {}
        self.goals = {}
        self.first_goal = {}
        self.action_stamps = {}
        self.progress = {r: {'assigned_goals': 0, 'action_seen': False,
                             'max_displacement_after_goal_m': 0.} for r in ROBOTS}
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/team/status', self.status, latched)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        for r in ROBOTS:
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.pose(r, m),
                                     qos_profile_sensor_data)
            self.create_subscription(PoseStamped, f'/{r}/exploration_goal', lambda m, r=r: self.goal(r, m), 10)
            for action in ('navigate_to_pose', 'navigate_through_poses'):
                self.create_subscription(GoalStatusArray, f'/{r}/{action}/_action/status',
                                         lambda m, r=r: self.action(r, m), latched)

    def status(self, msg):
        self.team = json.loads(msg.data)

    def on_map(self, msg):
        # Count observed cells; dimensions alone include padding/unknown regions.
        cells = int(np.count_nonzero(np.asarray(msg.data) >= 0))
        if self.start_cells is None:
            self.start_cells = self.max_cells = cells
        self.max_cells = max(self.max_cells, cells)

    def action(self, robot, msg):
        for s in msg.status_list:
            if s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_SUCCEEDED):
                stamp = s.goal_info.stamp.sec + s.goal_info.stamp.nanosec * 1e-9
                self.action_stamps[robot] = max(self.action_stamps.get(robot, 0.), stamp)
        self.match(robot)

    def match(self, robot):
        if robot in self.first_goal and self.action_stamps.get(robot, 0.) >= self.first_goal[robot] - .05:
            self.progress[robot]['action_seen'] = True

    def goal(self, robot, msg):
        self.first_goal.setdefault(robot, msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        self.match(robot)
        self.progress[robot]['assigned_goals'] += 1
        if robot in self.poses:
            self.goals[robot] = self.poses[robot]

    def pose(self, robot, msg):
        p = msg.pose.pose.position
        self.poses[robot] = (p.x, p.y)
        if robot in self.goals:
            out = self.progress[robot]
            out['max_displacement_after_goal_m'] = max(out['max_displacement_after_goal_m'],
                                                      math.dist(self.goals[robot], self.poses[robot]))

    def result(self):
        gain = (self.max_cells or 0) - (self.start_cells or 0)
        passed = bool(self.team.get('ready') and self.team.get('coordinator') and gain > 0 and all(
            s['assigned_goals'] > 0 and s['action_seen'] and s['max_displacement_after_goal_m'] >= .15
            for s in self.progress.values()))
        return {'passed': passed, 'team': self.team, 'robots': self.progress,
                'known_cell_gain': gain}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=240.)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('Expected a positive timeout')
    rclpy.init(args=[])
    node = Acceptance()
    try:
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.25)
            if node.result()['passed'] or node.team.get('failure'):
                break
        result = node.result()
        data = json.dumps(result, indent=2, ensure_ascii=False)
        print(data)
        if args.output:
            args.output.write_text(data + '\n')
        return 0 if result['passed'] else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
