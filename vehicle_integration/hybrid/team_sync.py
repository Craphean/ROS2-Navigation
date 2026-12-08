"""Wall-clock freshness and command gating, independent of ROS middleware."""
import math

ROBOTS = ('robot1', 'robot2')


class TeamSync:
    def __init__(self, use_cloud=False, require_cav=False):
        self.use_cloud = use_cloud
        self.require_cav = require_cav
        self.samples = {}
        self.maps = set()
        self.last_merged = -math.inf
        self.last_map = {}
        self.positions = {}
        self.map_positions = {}
        self.ready = False
        self.ready_since = math.inf

    def observe(self, topic, stamp, now):
        # Ignore older packets. A restarted source must again produce current Unix stamps.
        if math.isfinite(stamp) and 0 < stamp <= now + 0.05:
            self.samples[topic] = max(self.samples.get(topic, 0.), stamp)

    def observe_map(self, robot, source_stamp, now):
        if not 0 < source_stamp <= now + .1:
            return
        self.maps.add(robot)
        if robot == 'world':
            self.last_merged = now  # the merger republishes while parked
        if source_stamp > self.last_map.get(robot, -math.inf):
            self.last_map[robot] = source_stamp
            if robot in self.positions:
                self.map_positions[robot] = self.positions[robot]

    def odometry(self, robot, stamp, now, x, y):
        if all(map(math.isfinite, (x, y))) and 0 < stamp <= now + .05:
            if stamp < self.samples.get(robot + '/odom', 0.):
                return
            self.positions[robot] = (x, y)
            self.map_positions.setdefault(robot, (x, y))
            self.observe(robot + '/odom', stamp, now)

    def check(self, now, tf_ok, actions_ok):
        missing = []
        for name in (*ROBOTS, 'world'):
            if name not in self.maps:
                missing.append(name + '/map')
        if 'world' in self.maps and not 0 <= now - self.last_merged <= 4.:
            missing.append('world/map_stream')
        for robot in ROBOTS:
            if (robot in self.positions and robot in self.maps and
                    now - self.last_map[robot] > 8.0 and
                    math.dist(self.positions[robot], self.map_positions[robot]) > .6):
                missing.append(robot + '/SLAM_update')
            if not tf_ok.get(robot):
                missing.append(robot + '/TF')
            if not actions_ok.get(robot):
                missing.append(robot + '/move_base')
        # Scans and poses are asynchronous. Compare capture times, not receipt times.
        for signal, age, skew in [('odom', 0.5, 0.35), ('scan', 1., 0.65)] + (
                [('points', 1.5, 1.)] if self.use_cloud else []):
            stamps = []
            for robot in ROBOTS:
                key = robot + '/' + signal
                stamp = self.samples.get(key, 0.)
                if stamp <= 0 or not -0.05 <= now - stamp <= age:
                    missing.append(key)
                else:
                    stamps.append(stamp)
            if len(stamps) == 2 and abs(stamps[0] - stamps[1]) > skew:
                missing.append(signal + '/capture_skew')
        if self.require_cav and not -.05 <= now - self.samples.get('cav_state', -math.inf) <= .25:
            missing.append('robot1/cav/state_feedback')
        if self.use_cloud and not -0.05 <= now - self.samples.get('octomap', -math.inf) <= 4.:
            missing.append('octomap')
        if not missing and not self.ready:
            self.ready_since = now
        self.ready = not missing
        return missing

    def allow_command(self, stamp, now):
        return self.ready and self.ready_since <= stamp <= now and now - stamp <= .25
