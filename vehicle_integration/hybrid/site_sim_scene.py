#!/usr/bin/env python3
"""Build a portable planar virtual-sensor scene from a reviewed site and its original PCD.

Coordinates are original PCD/world XY metres. Both initialized local map frames
are assumed to coincide with the rear axle at spawn (measured yaw in radians).
Put the virtual scan origin directly over the rear axle. The model uses a
height band above the fitted site plane and a cell-sized physical hit surface.
A traversable, field-reviewed cell must also have floor evidence and no body
returns to be treated as clear along a beam. No synthetic perimeter or floor.
"""
import argparse
import json
import math
from pathlib import Path
import tempfile

import numpy as np

from prepare_site_cloud import read_xyzi, sha256


UNKNOWN, FREE, HIT, UNRESOLVED_OBSTACLE = range(4)
NO_GO = 4  # Independent access restriction; the two low bits describe physical evidence.
SURFACE = 3


def make_scene(pcd, evidence_dir, reference_dir, output, yaws, lidar_z, half_width):
    if output.exists():
        raise FileExistsError(f'Choose a new output directory: {output}')
    evidence_file = evidence_dir / 'evidence.json'
    reference_file = reference_dir / 'reference.json'
    evidence = json.loads(evidence_file.read_text())
    reference = json.loads(reference_file.read_text())
    archive = reference_dir / 'reference.npz'
    raw_grid = evidence_dir / 'evidence.npz'
    if (evidence['frame_id'] != 'world' or reference['frame_id'] != 'world'
            or reference['evidence_json_sha256'] != sha256(evidence_file)
            or reference['evidence_npz_sha256'] != sha256(raw_grid)
            or reference['reference_npz_sha256'] != sha256(archive)
            or not sha256(pcd) == evidence['pcd_sha256'] == reference['pcd_sha256']
            or any(reference[key] != evidence[key] for key in ('origin', 'shape', 'resolution'))):
        raise ValueError('PCD, evidence metadata and frozen reference must describe the same survey and grid')
    band_low, band_high = evidence['height_band_obstacle']
    if not (math.isfinite(lidar_z) and lidar_z > .05 and math.isfinite(half_width)
            and half_width > 0 and band_low <= lidar_z - half_width < lidar_z + half_width <= band_high):
        raise ValueError('Laser slice must lie within the evidenced body-height band')
    if len(yaws) != 2 or not all(map(math.isfinite, yaws)):
        raise ValueError('Expected both measured start yaws in radians')
    origin = np.asarray(reference['origin'], dtype=float)
    resolution = reference['resolution']
    height, width = reference['shape']
    with np.load(archive, allow_pickle=False) as masks, np.load(raw_grid, allow_pickle=False) as raw:
        free, occupied, no_go, roi, reviewed_unknown = [
            masks[key] for key in ('known_free', 'occupied', 'no_go', 'roi', 'reviewed_unknown')]
        floor, obstacle, ambiguous = [raw[key] for key in ('floor_candidate', 'obstacle_candidate', 'ambiguous')]
        if any(m.shape != (height, width) or m.dtype != bool
               for m in (free, occupied, no_go, roi, reviewed_unknown, floor, obstacle, ambiguous)):
            raise ValueError('Invalid frozen site mask dimensions or types')
        if ((free & occupied) | (free & no_go) | (occupied & no_go)).any():
            raise ValueError('Conflicting frozen free, occupied and no-go masks')
        # Traverse rays through a no-go zone only with independent physical
        # evidence inside the reviewed survey, respecting explicit unknowns.
        seen_no_go = no_go & roi & ~reviewed_unknown & ~ambiguous
        free |= seen_no_go & floor & ~obstacle
        occupied |= seen_no_go & obstacle
    # Require actual returns in this sensor's height band in a reviewed obstacle cell.
    xyz = read_xyzi(pcd)[:, :3].astype(float)
    a, b, c = evidence['floor_plane_z_eq_ax_by_c']
    dz = xyz[:, 2] - (a * xyz[:, 0] + b * xyz[:, 1] + c)
    xy = xyz[np.abs(dz - lidar_z) <= half_width, :2]
    col, row = np.floor((xy - origin) / resolution).astype(int).T
    if ((row < 0) | (row >= height) | (col < 0) | (col >= width)).any():
        raise ValueError('PCD slice falls outside its declared grid')
    counts = np.bincount(row * width + col, minlength=height * width).reshape(height, width)
    hit = occupied & (counts >= evidence['obstacle_min_returns'])
    cells = np.full((height, width), UNKNOWN, dtype=np.uint8)
    cells[free], cells[occupied], cells[hit] = FREE, UNRESOLVED_OBSTACLE, HIT
    cells[no_go] |= NO_GO
    spec = dict(model='reviewed_site_2d', frame_id='world', cells='cells.npy',
                origin=reference['origin'], resolution=resolution, shape=[height, width],
                lidar_z=lidar_z, slice_half_width=half_width, pcd_sha256=reference['pcd_sha256'],
                reference_npz_sha256=reference['reference_npz_sha256'], reference_json_sha256=sha256(reference_file),
                slice_hit_cells=int(hit.sum()))
    for robot, yaw in zip(('robot1', 'robot2'), yaws):
        spec[robot] = [*reference['robot_starts'][robot], yaw]
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        staging = Path(tmp) / 'site'
        staging.mkdir()
        np.save(staging / 'cells.npy', cells, allow_pickle=False)
        spec['cells_sha256'] = sha256(staging / 'cells.npy')
        (staging / 'scene.json').write_text(json.dumps(spec, indent=2, allow_nan=False) + '\n')
        output.mkdir()
        staging.replace(output)
    return spec


class SiteScene:
    def __init__(self, data, directory, robot):
        path = directory / data['cells']
        if sha256(path) != data['cells_sha256'] or data['frame_id'] != 'world':
            raise ValueError('Invalid reviewed site grid checksum or frame')
        self.cells = np.load(path, allow_pickle=False)
        if (self.cells.dtype != np.uint8 or self.cells.ndim != 2 or self.cells.size == 0
                or self.cells.max() > (NO_GO | SURFACE) or list(self.cells.shape) != data['shape']):
            raise ValueError('Unsupported reviewed site grid')
        self.ox, self.oy = data['origin']
        self.resolution = data['resolution']
        self.lidar_z = data['lidar_z']
        self.start = tuple(data[robot])
        if (len(self.start) != 3 or not all(map(math.isfinite, (*self.start, self.ox, self.oy)))
                or not math.isfinite(self.resolution) or self.resolution <= 0
                or not math.isfinite(self.lidar_z) or self.lidar_z <= .05):
            raise ValueError('Invalid site origin, start, resolution or laser height')
        rows, cols = self.cells.shape
        self.bounds = self.ox, self.oy, self.ox + self.resolution * cols, self.oy + self.resolution * rows

    def footprint_clear(self, cx, cy, c, s, length, half_width, ex, ey):
        # Vehicle.can_occupy has checked the continuous grid bounds. Test every
        # forbidden cell touching the oriented rectangle, including edge contact.
        res = self.resolution
        col0 = max(0, math.floor((cx - ex - self.ox) / res) - 1)
        row0 = max(0, math.floor((cy - ey - self.oy) / res) - 1)
        col1 = math.floor((cx + ex - self.ox) / res) + 1
        row1 = math.floor((cy + ey - self.oy) / res) + 1
        rows, cols = np.nonzero(self.cells[row0:row1, col0:col1] != FREE)
        dx = self.ox + (col0 + cols + .5) * res - cx
        dy = self.oy + (row0 + rows + .5) * res - cy
        half = res / 2
        margin = half * (abs(c) + abs(s))
        overlap = ((abs(dx) <= ex + half) & (abs(dy) <= ey + half)
                   & (abs(dx*c + dy*s) <= length + margin)
                   & (abs(dy*c - dx*s) <= half_width + margin))
        return not overlap.any()

    def ray(self, gx, gy, dx, dy, max_range):
        """Traverse exact cell boundaries, in cell units; range result is in metres."""
        col, row = math.floor(gx), math.floor(gy)
        rows, cols = self.cells.shape
        sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        tx = ((col + (sx > 0) - gx) / dx) if abs(dx) > 1.e-12 else math.inf
        ty = ((row + (sy > 0) - gy) / dy) if abs(dy) > 1.e-12 else math.inf
        step_x = 1 / abs(dx) if abs(dx) > 1.e-12 else math.inf
        step_y = 1 / abs(dy) if abs(dy) > 1.e-12 else math.inf
        limit = max_range / self.resolution
        distance = 0.
        while 0 <= row < rows and 0 <= col < cols:
            state = self.cells[row, col] & SURFACE
            if state == HIT:
                metres = distance * self.resolution
                return metres if metres >= .05 else math.nan
            if state != FREE:
                return math.nan
            if min(tx, ty) > limit:
                return math.inf
            if abs(tx - ty) <= 1.e-10:
                # Grazing an unresolved/blocked cell corner cannot establish a clear beam.
                if not (0 <= row + sy < rows and 0 <= col + sx < cols
                        and (self.cells[row + sy, col] & SURFACE) == FREE
                        and (self.cells[row, col + sx] & SURFACE) == FREE):
                    return math.nan
                col, row, distance = col + sx, row + sy, min(tx, ty)
                tx, ty = tx + step_x, ty + step_y
            elif tx < ty:
                col, distance, tx = col + sx, tx, tx + step_x
            else:
                row, distance, ty = row + sy, ty, ty + step_y
        return math.nan

    def ranges(self, pose, directions, max_range):
        if (directions.ndim != 2 or directions.shape[1] != 3 or not np.isfinite(directions).all()
                or np.any(np.abs(directions[:, 2]) > 1.e-12)
                or not np.allclose(np.linalg.norm(directions[:, :2], axis=1), 1.)):
            raise ValueError('Reviewed site lidar supports horizontal unit rays only')
        x, y, yaw = pose
        gx, gy = (x - self.ox) / self.resolution, (y - self.oy) / self.resolution
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([self.ray(gx, gy, c*dx-s*dy, s*dx+c*dy, max_range)
                         for dx, dy in directions[:, :2].tolist()])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('pcd', 'evidence_dir', 'reference_dir', 'output_dir'):
        parser.add_argument(key, type=Path)
    for key in ('robot1-yaw', 'robot2-yaw', 'lidar-z', 'slice-half-width'):
        parser.add_argument('--' + key, type=float, required=True)
    args = parser.parse_args()
    try:
        spec = make_scene(args.pcd, args.evidence_dir, args.reference_dir, args.output_dir,
                          (args.robot1_yaw, args.robot2_yaw), args.lidar_z, args.slice_half_width)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(2, f'{parser.prog}: {exc}\n')
    print(f"{args.output_dir/'scene.json'} ({spec['slice_hit_cells']} cells with physical returns in laser band)")


if __name__ == '__main__':
    main()
