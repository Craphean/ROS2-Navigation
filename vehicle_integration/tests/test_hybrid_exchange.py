"""Offline hybrid contract: observations and new post-recovery commands cross both edges."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

HYBRID = Path(__file__).resolve().parents[1] / 'hybrid'
sys.path.insert(0, str(HYBRID))
from sim_core import Lidar, Scene, Simulator, Vehicle, beam_directions
from team_sync import ROBOTS, TeamSync
from world_core import compose, fuse, observation


def scan_to_local_grid(model, lidar):
    """Simple inverse sensor model for this fixture; it has no access to obstacle geometry."""
    count, resolution = 180, .1
    origin = (-9., -9., 0.)
    cells = np.full((count, count), -1, np.int8)
    az = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    ranges = lidar.ranges(model.world_pose(), beam_directions(az, [0.]))
    x, y, h = model.pose
    for bearing, distance in zip(az, ranges):
        c, s = math.cos(h + bearing), math.sin(h + bearing)
        extent = min(distance, lidar.max_range)
        steps = np.arange(0, extent, resolution/3)
        ix = np.floor((x + steps*c - origin[0])/resolution).astype(int)
        iy = np.floor((y + steps*s - origin[1])/resolution).astype(int)
        inside = (ix >= 0) & (iy >= 0) & (ix < count) & (iy < count)
        cells[iy[inside], ix[inside]] = np.maximum(0, cells[iy[inside], ix[inside]])
        if math.isfinite(distance):
            ex = math.floor((x + distance*c - origin[0])/resolution)
            ey = math.floor((y + distance*s - origin[1])/resolution)
            if 0 <= ex < count and 0 <= ey < count:
                cells[ey, ex] = 100
    # In ROS this step is provided by SLAM with the known map-start transform.
    return observation(count, count, resolution, compose(model.scene.start, origin),
                       cells.ravel(), max_cells=count**2)


def occupied_world_cells(grid):
    iy, ix = np.nonzero(grid.data >= 65)
    dx, dy = [round(v/grid.resolution) for v in grid.origin[:2]]
    return set(zip(ix + dx, iy + dy))


class Exchange(unittest.TestCase):
    def test_move_observe_fuse_outage_recovery(self):
        now = 100.
        models = {r: Simulator(Scene.read(HYBRID/'example_scene.json', r), Vehicle(), now)
                  for r in ROBOTS}
        lidars = {r: Lidar(m.scene, .35, 6.) for r, m in models.items()}
        gate = TeamSync()
        available = dict.fromkeys(ROBOTS, True)

        def receive(stamp, omit=None):
            for r in ROBOTS:
                for topic in ('scan', 'odom'):
                    key = r + '/' + topic
                    if key != omit:
                        gate.observe(key, stamp, stamp)
            return gate.check(stamp, available, available)

        def observe_and_merge(stamp):
            grids = [scan_to_local_grid(models[r], lidars[r]) for r in ROBOTS]
            merged = fuse(grids)
            left, right = [occupied_world_cells(fuse([grid])) for grid in grids]
            self.assertTrue(left - right)
            self.assertTrue(right - left)
            self.assertEqual(occupied_world_cells(merged), left | right)
            self.assertTrue(np.any(merged.data == -1))
            self.assertTrue(np.any(merged.data == 0))
            for source in (*ROBOTS, 'world'):
                gate.observe_map(source, stamp, stamp)
            return merged

        baseline = observe_and_merge(now)
        requests = {'robot1': (.32, .05), 'robot2': (.20, -.06)}
        for tick in range(20):
            stamp = now + tick * .1
            self.assertEqual(receive(stamp), [])
            self.assertTrue(gate.allow_command(stamp, stamp))
            for robot, model in models.items():
                self.assertTrue(model.command(*requests[robot], stamp, stamp))
                model.advance(stamp + .1)
        # Different online commands produce different paths and new returns.
        self.assertGreater(models['robot1'].pose[2], 0.)
        self.assertLess(models['robot2'].pose[2], 0.)
        updated = observe_and_merge(102.)
        self.assertFalse(np.array_equal(updated.data, baseline.data))

        lost = 103.1
        self.assertIn('robot2/scan', receive(lost, omit='robot2/scan'))
        for robot, model in models.items():
            command = requests[robot] if gate.allow_command(lost, lost) else (0., 0.)
            self.assertTrue(model.command(*command, lost, lost))
            self.assertEqual(model.velocity, (0., 0.))
        resumed = lost + .05
        self.assertEqual(receive(resumed), [])
        self.assertFalse(gate.allow_command(lost, resumed))
        self.assertTrue(gate.allow_command(resumed, resumed))
        for robot, model in models.items():
            self.assertEqual(model.velocity, (0., 0.))
            self.assertTrue(model.command(*requests[robot], resumed, resumed))
            self.assertEqual(model.velocity, requests[robot])


if __name__ == '__main__':
    unittest.main()
