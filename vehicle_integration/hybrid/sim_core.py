"""Forward-steered virtual vehicle and box-scene lidar, independent of ROS."""
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from site_sim_scene import SiteScene


def _vector(value, size, name):
    if not isinstance(value, (list, tuple)) or len(value) != size or not all(
            isinstance(v, (float, int)) and not isinstance(v, bool) and math.isfinite(v)
            for v in value):
        raise ValueError(f'{name} needs {size} finite numbers')
    return tuple(float(v) for v in value)


@dataclass(frozen=True)
class Scene:
    bounds: tuple
    boxes: tuple
    wall_height: float
    start: tuple

    @classmethod
    def read(cls, filename, robot='robot2'):
        path = Path(filename)
        data = json.loads(path.read_text())
        if data.get('model') in ('reviewed_site_2d', 'bag_observation_2d'):
            return SiteScene(data, path.parent, robot)
        return cls.from_dict(data, robot)

    @classmethod
    def from_dict(cls, data, robot):
        bounds = _vector(data['bounds'], 4, 'bounds')
        xmin, ymin, xmax, ymax = bounds
        if xmax <= xmin or ymax <= ymin:
            raise ValueError('Invalid scene bounds')
        height, = _vector([data['wall_height']], 1, 'wall_height')
        if height <= 0:
            raise ValueError('Expected positive wall_height')
        boxes = tuple(_vector(box, 5, 'box') for box in data['boxes'])
        for x0, y0, x1, y1, h in boxes:
            if not (xmin <= x0 < x1 <= xmax and ymin <= y0 < y1 <= ymax and h > 0):
                raise ValueError(f'Invalid box bounds or height: {(x0, y0, x1, y1, h)}')
        return cls(bounds, boxes, height, _vector(data[robot], 3, robot))


@dataclass(frozen=True)
class Vehicle:
    wheelbase: float = 1.0
    front: float = 1.25
    rear: float = 0.35
    half_width: float = 0.4
    speed: float = 0.4
    max_angle: float = 0.4

    def __post_init__(self):
        if (not all(math.isfinite(v) and v > 0 for v in vars(self).values())
                or self.front < self.wheelbase or self.max_angle >= math.pi / 2):
            raise ValueError('Invalid Ackermann dimensions or motion limits')

    def can_occupy(self, pose, scene):
        x, y, heading = pose
        c, s = math.cos(heading), math.sin(heading)
        length = (self.front + self.rear) / 2
        offset = (self.front - self.rear) / 2
        cx, cy = x + c * offset, y + s * offset
        ex = abs(c) * length + abs(s) * self.half_width
        ey = abs(s) * length + abs(c) * self.half_width
        xmin, ymin, xmax, ymax = scene.bounds
        if cx - ex <= xmin or cx + ex >= xmax or cy - ey <= ymin or cy + ey >= ymax:
            return False
        if isinstance(scene, SiteScene):
            return scene.footprint_clear(cx, cy, c, s, length, self.half_width, ex, ey)
        # Separating-axis test of oriented vehicle and axis-aligned obstacles.
        for x0, y0, x1, y1, _ in scene.boxes:
            hx, hy = (x1 - x0) / 2, (y1 - y0) / 2
            dx, dy = cx - (x0 + hx), cy - (y0 + hy)
            if abs(dx) > hx + ex or abs(dy) > hy + ey:
                continue
            if abs(dx * c + dy * s) > length + hx * abs(c) + hy * abs(s):
                continue
            if abs(dy * c - dx * s) > self.half_width + hx * abs(s) + hy * abs(c):
                continue
            return False
        return True


class Simulator:
    timeout = 0.25

    def __init__(self, scene, vehicle, now):
        self.scene, self.vehicle = scene, vehicle
        self.pose = (0., 0., 0.)  # local odom at spawn; pose denotes rear axle
        self.velocity = (0., 0.)
        self.last_time = now
        self.expires = now
        self.last_command_stamp = -math.inf
        if not vehicle.can_occupy(scene.start, scene):
            raise ValueError('Initial vehicle footprint collides with scene geometry')

    def world_pose(self, local=None):
        x, y, yaw = self.pose if local is None else local
        sx, sy, sh = self.scene.start
        c, s = math.cos(sh), math.sin(sh)
        return sx + c*x - s*y, sy + s*x + c*y, sh + yaw

    def command(self, v, omega, stamp, now):
        self.advance(now)
        valid = (all(math.isfinite(x) for x in (v, omega, stamp, now))
                 and 0 <= now - stamp <= self.timeout and stamp >= self.last_command_stamp
                 and 0 <= v <= self.vehicle.speed
                 and abs(omega) <= v * math.tan(self.vehicle.max_angle) / self.vehicle.wheelbase + 1e-9
                 and (v > 0.001 or (v == 0 and omega == 0)))
        if valid:
            self.velocity = (v, omega)
            self.expires = stamp + self.timeout
            self.last_command_stamp = stamp
        else:
            self.velocity = (0., 0.)
            self.expires = now
        return valid

    def advance(self, now):
        if now < self.last_time:
            self.expires = now
            self.last_command_stamp = -math.inf
        elapsed = max(0., min(now, self.expires) - self.last_time)
        self.last_time = now
        v, omega = self.velocity
        while elapsed > 0 and v > 0:
            # Small steps also bound swept-footprint displacement.
            dt = min(0.02, elapsed, 0.01 / v)
            x, y, heading = self.pose
            half = omega * dt / 2
            distance = v * dt * (math.sin(half) / half if half else 1.)
            candidate = (x + distance * math.cos(heading + half),
                         y + distance * math.sin(heading + half),
                         math.remainder(heading + 2 * half, 2 * math.pi))
            if not self.vehicle.can_occupy(self.world_pose(candidate), self.scene):
                self.velocity = (0., 0.)
                break
            self.pose = candidate
            elapsed -= dt
        if now >= self.expires:
            self.velocity = (0., 0.)


def beam_directions(azimuths, elevations):
    az, el = np.meshgrid(azimuths, elevations)
    return np.column_stack(((np.cos(az) * np.cos(el)).ravel(),
                            (np.sin(az) * np.cos(el)).ravel(), np.sin(el).ravel()))


class Lidar:
    """Intersect rays with box faces, finite-height perimeter walls and the floor."""
    def __init__(self, scene, height, max_range, offset=(0., 0.)):
        if not all(math.isfinite(v) and v > 0.05 for v in (height, max_range)):
            raise ValueError('Invalid sensor height or range')
        self.height, self.max_range = height, max_range
        self.offset = _vector(offset, 2, 'lidar offset')
        self.site = scene if isinstance(scene, SiteScene) else None
        if self.site is not None:
            if not math.isclose(height, self.site.lidar_z, abs_tol=1.e-9):
                raise ValueError('Virtual scan height differs from the reviewed PCD slice')
            return
        x0, y0, x1, y1 = scene.bounds
        self.solids = scene.boxes + (
            (x0, y0, x0, y1, scene.wall_height), (x1, y0, x1, y1, scene.wall_height),
            (x0, y0, x1, y0, scene.wall_height), (x0, y1, x1, y1, scene.wall_height))

    def ranges(self, pose, directions):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = self.offset
        x, y = x + c * dx - s * dy, y + s * dx + c * dy
        if self.site is not None:
            return self.site.ranges((x, y, yaw), directions, self.max_range)
        dx, dy, dz = directions.T
        world = (c * dx - s * dy, s * dx + c * dy, dz)
        origin = (x, y, self.height)
        result = np.full(len(directions), np.inf)
        down = dz < -1e-12
        result[down] = -self.height / dz[down]
        for x0, y0, x1, y1, height in self.solids:
            near, far = np.full(len(directions), -np.inf), np.full(len(directions), np.inf)
            for component, pos, lo, hi in zip(world, origin, (x0, y0, 0), (x1, y1, height)):
                parallel = np.abs(component) < 1e-12
                divisor = np.where(parallel, 1., component)
                entry, leave = (lo - pos) / divisor, (hi - pos) / divisor
                near = np.maximum(near, np.where(parallel, -np.inf, np.minimum(entry, leave)))
                far = np.minimum(far, np.where(parallel, np.inf, np.maximum(entry, leave)))
                if pos < lo or pos > hi:
                    far[parallel] = -np.inf
            hit = np.where(near >= 0., near, far)
            result = np.minimum(result, np.where((far >= near) & (hit >= 0.), hit, np.inf))
        return np.where((result >= .05) & (result <= self.max_range), result, np.inf)
