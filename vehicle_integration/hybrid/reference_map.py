#!/usr/bin/env python3
"""Generate evaluation-only world grids from the hybrid simulator's box geometry."""
import argparse
from collections import deque
import hashlib
import json
import math
from pathlib import Path
import tempfile

import numpy as np

from sim_core import Scene


ROBOTS = ('robot1', 'robot2')
MAX_CELLS = 4_000_000


def reachable(free, starts):
    height, width = free.shape
    found = np.zeros_like(free)
    queue = deque()
    for row, col in starts:
        if not found[row, col]:
            found[row, col] = True
            queue.append((row, col))
    while queue:
        row, col = queue.popleft()
        for r, c in ((row-1, col), (row+1, col), (row, col-1), (row, col+1)):
            if 0 <= r < height and 0 <= c < width and free[r, c] and not found[r, c]:
                found[r, c] = True
                queue.append((r, c))
    return found


def build_reference(data, resolution=0.05, clearance=0.0):
    """Return occupied/eligible bool grids and metadata. Row zero is south."""
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('resolution must be positive and finite')
    if not math.isfinite(clearance) or clearance < 0:
        raise ValueError('clearance must be finite and nonnegative')
    scenes = {robot: Scene.from_dict(data, robot) for robot in ROBOTS}
    scene = scenes['robot1']
    xmin, ymin, xmax, ymax = scene.bounds
    spans = ((xmax-xmin)/resolution, (ymax-ymin)/resolution)
    if any(not math.isfinite(s) or s > MAX_CELLS for s in spans):
        raise ValueError('reference exceeds grid size limit')
    # Suppress only roundoff for exact-multiple dimensions.
    w, h = (math.ceil(math.nextafter(s, 0.0)) for s in spans)
    if w * h > MAX_CELLS or min(w, h) < 1:
        raise ValueError('invalid reference grid size')
    x0 = xmin + np.arange(w) * resolution
    y0 = ymin + np.arange(h)[:, None] * resolution
    x1, y1 = x0 + resolution, y0 + resolution
    eps = resolution * 1e-9
    if xmin + resolution <= xmin or ymin + resolution <= ymin:
        raise ValueError('resolution too fine for world coordinates')

    # Model the zero-thickness perimeter as occupied boundary cells. Exclude
    # partial padding cells at the east/north edges from every area calculation.
    edge_distance = np.minimum(np.minimum(x0-xmin, xmax-x1), np.minimum(y0-ymin, ymax-y1))
    occupied = edge_distance <= eps
    clear = edge_distance > clearance + eps
    for bx0, by0, bx1, by1, _height in scene.boxes:
        # Positive area overlap, including boxes narrower than one cell.
        inside = (x0 < bx1-eps) & (x1 > bx0+eps) & (y0 < by1-eps) & (y1 > by0+eps)
        occupied |= inside
        if clearance > 0:
            # Minimum Euclidean separation of the full cell from the box.
            dx = np.maximum(0., np.maximum(bx0-x1, x0-bx1))
            dy = np.maximum(0., np.maximum(by0-y1, y0-by1))
            clear &= np.hypot(dx, dy) > clearance + eps

    free = clear & ~occupied
    starts = {}
    for robot, local in scenes.items():
        x, y, _ = local.start
        if not (xmin < x < xmax and ymin < y < ymax):
            raise ValueError(f'{robot} start is outside the scene')
        col, row = math.floor((x-xmin)/resolution), math.floor((y-ymin)/resolution)
        if not (0 <= row < h and 0 <= col < w and free[row, col]):
            raise ValueError(f'{robot} start cell is blocked at the chosen resolution or clearance')
        starts[robot] = (row, col)
    eligible = reachable(free, starts.values())
    count = int(eligible.sum())
    if not count:
        raise ValueError('empty eligible region')
    meta = dict(frame_id='world', origin=[xmin, ymin], bounds=list(scene.bounds),
                shape=[h, w], resolution=resolution, clearance=clearance,
                row_order='row 0 at ymin, increasing row points to +y; column 0 at xmin',
                robot_starts={r: list(scene.start) for r, scene in scenes.items()},
                start_cells_rc={r: list(cell) for r, cell in starts.items()},
                occupied_rule='Any positive area overlap with a box footprint, all heights; outer wall and partial edge cells occupied.',
                eligible_rule='4-neighbour free cells connected to either start. Full cell must clear boxes and perimeter by the chosen radius. Static circular approximation; steering constraints excluded.',
                eligible_count=count, eligible_area_m2=count*resolution**2)
    return occupied, eligible, meta


def write_reference(scene_path, output_dir, resolution=0.05, clearance=0.0):
    content = Path(scene_path).read_bytes()
    occupied, eligible, meta = build_reference(json.loads(content), resolution, clearance)
    meta['scene_sha256'] = hashlib.sha256(content).hexdigest()
    output = Path(output_dir)
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        raise FileExistsError(f'Output exists; choose a new benchmark directory: {output}')
    with tempfile.TemporaryDirectory(prefix='.reference-', dir=output.parent) as tmp:
        staging = Path(tmp) / 'dataset'
        staging.mkdir()
        np.savez_compressed(staging/'reference.npz', occupied=occupied, eligible=eligible)
        meta['reference_npz_sha256'] = hashlib.sha256((staging/'reference.npz').read_bytes()).hexdigest()
        (staging/'reference.json').write_text(json.dumps(meta, indent=2, allow_nan=False)+'\n')
        for name, white in [('occupancy', ~occupied), ('eligible', eligible)]:
            h,w = white.shape
            img = (np.flipud(white).astype(np.uint8) * 255).tobytes()
            (staging/(name+'.pgm')).write_bytes(f'P5\n{w} {h}\n255\n'.encode()+img)
        # Atomically reserve the name, then publish the complete dataset.
        output.mkdir()
        staging.replace(output)
    return meta


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene', type=Path)
    parser.add_argument('output_dir', type=Path)
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--clearance', type=float, default=0.0,
                        help='Circular clearance of cell area (m); zero uses point-agent connectivity.')
    args = parser.parse_args()
    try:
        meta = write_reference(args.scene, args.output_dir, args.resolution, args.clearance)
    except (ValueError, OSError, KeyError) as e:
        parser.exit(2, f'{parser.prog}: {e}\n')
    print(f"{meta['eligible_count']} eligible cells, {meta['eligible_area_m2']:.3f} m²")


if __name__ == '__main__':
    main()
