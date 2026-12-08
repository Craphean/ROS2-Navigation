#!/usr/bin/env python3
"""Read-only Noetic acceptance observer; run before starting the hybrid launch."""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
import rospy
from actionlib_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String

from team_sync import ROBOTS


class Acceptance:
    def __init__(self):
        self.team = {}
        self.start_cells = self.max_cells = None
        self.poses = {}
        self.goals = {}
        self.first_goal = {}
        self.action_stamps = {}
        self.progress = {r: {'assigned_goals': 0, 'action_seen': False,
                             'max_displacement_after_goal_m': 0.} for r in ROBOTS}

        rospy.Subscriber('/team/status', String, self.status, queue_size=1)
        rospy.Subscriber('/map', OccupancyGrid, self.on_map, queue_size=1)
        for r in ROBOTS:
            rospy.Subscriber(f'/{r}/odom', Odometry, lambda m, r=r: self.pose(r, m), queue_size=1)
            rospy.Subscriber(f'/{r}/exploration_goal', PoseStamped, lambda m, r=r: self.goal(r, m), queue_size=10)
            rospy.Subscriber(f'/{r}/move_base/status', GoalStatusArray,
                             lambda msg, name=r: self.action(name, msg), queue_size=5)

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
            if s.status in (GoalStatus.PENDING, GoalStatus.ACTIVE, GoalStatus.SUCCEEDED):
                stamp = s.goal_id.stamp.to_sec()
                self.action_stamps[robot] = max(self.action_stamps.get(robot, 0.), stamp)
        self.match(robot)

    def match(self, robot):
        if robot in self.first_goal and self.action_stamps.get(robot, 0.) >= self.first_goal[robot] - .05:
            self.progress[robot]['action_seen'] = True

    def goal(self, robot, msg):
        self.first_goal.setdefault(robot, msg.header.stamp.secs + msg.header.stamp.nsecs * 1e-9)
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
    rospy.init_node('team_acceptance')
    node = Acceptance()
    try:
        deadline = time.monotonic() + args.timeout
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            time.sleep(.25)
            if node.result()['passed'] or node.team.get('failure'):
                break
        result = node.result()
        data = json.dumps(result, indent=2, ensure_ascii=False)
        print(data)
        if args.output:
            args.output.write_text(data + '\n')
        return 0 if result['passed'] else 1
    finally:
        rospy.signal_shutdown('acceptance complete')


if __name__ == '__main__':
    raise SystemExit(main())
