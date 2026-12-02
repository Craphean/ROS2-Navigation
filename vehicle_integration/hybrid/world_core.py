"""Known-pose 2D map fusion. All coordinates are metres in the common world."""
from dataclasses import dataclass
import math

import numpy as np


ROBOTS = ('robot1', 'robot2')


def pose(value):
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError('Expected [x, y, yaw]')
    if not all(type(v) in (int, float) and math.isfinite(v) for v in value):
        raise ValueError('Pose contains a non-finite or non-numeric coordinate')
    return tuple(map(float, value))


def qualified_frame(robot, frame):
    """Map local TF IDs onto the team's TF tree without crossing robot boundaries."""
    if robot not in ROBOTS or not isinstance(frame, str):
        raise ValueError('Invalid robot or frame ID')
    name = frame.lstrip('/')
    if name.startswith(robot + '/'):
        name = name[len(robot) + 1:]
    parts = name.split('/')
    if (name.strip() != name or parts[0] in (*ROBOTS, 'world') or
            any(not p or p in ('.', '..') or any(c.isspace() for c in p) for p in parts)):
        raise ValueError('Invalid local frame ID')
    return robot + '/' + name


def compose(parent, child):
    x, y, angle = parent
    u, v, offset = child
    c, s = math.cos(angle), math.sin(angle)
    return x + c*u - s*v, y + s*u + c*v, angle + offset


@dataclass
class Grid:
    resolution: float
    origin: tuple       # Lower-left corner of cell (0, 0), not its centre.
    data: np.ndarray    # [row (y), column (x)]; -1 unknown or 0..100.


def observation(width, height, resolution, origin, values, max_cells):
    if (width <= 0 or height <= 0 or width * height > max_cells or
            not math.isfinite(resolution) or resolution <= 0):
        raise ValueError('Invalid grid dimensions or resolution')
    raw = np.asarray(values)
    if (raw.ndim != 1 or raw.size != width * height or raw.dtype.kind not in 'iu'
            or raw.min() < -1 or raw.max() > 100):
        raise ValueError('Invalid occupancy array')
    return Grid(resolution, pose(origin), raw.astype(np.int8, copy=False).reshape(height, width))


def _bounds(grid, resolution):
    x, y, yaw = grid.origin
    c, s = math.cos(yaw), math.sin(yaw)
    h, w = (n * grid.resolution for n in grid.data.shape)
    corners = [(x + c*u - s*v, y + s*u + c*v) for u in (0., w) for v in (0., h)]
    # Right-angle rotations can introduce tiny signed errors at integer boundaries.
    left = math.floor(min(a for a, _ in corners)/resolution + 1e-9)
    bottom = math.floor(min(b for _, b in corners)/resolution + 1e-9)
    right = math.ceil(max(a for a, _ in corners)/resolution - 1e-9)
    top = math.ceil(max(b for _, b in corners)/resolution - 1e-9)
    return left, bottom, right, top


def _project(grid, result, bounds, left, bottom):
    """Centre sample free space; keep obstacles whose cell interiors overlap."""
    l, b, r, t = bounds
    dest = result.data[b-bottom:t-bottom, l-left:r-left]
    h, w = grid.data.shape
    x0, y0, yaw = grid.origin
    c, s = math.cos(yaw), math.sin(yaw)
    res, src = result.resolution, grid.resolution
    if (abs(c-1) < 1e-12 and abs(s) < 1e-12 and res == src and
            abs(x0/res-l) < 1e-9 and abs(y0/res-b) < 1e-9 and dest.shape == (h, w)):
        np.maximum(dest, grid.data, out=dest)
        return

    # Work in tiles. Destination cells are at most one source cell wide.
    # Offsets +/-1 suffice to enumerate all intersecting source squares.
    # Test separating axes of both squares, so touching boundaries alone
    # never create a spurious occupied cell at exact metre-grid alignments.
    abs_cs = abs(c) + abs(s)
    source_limit = (src + res * abs_cs) / 2 - 1e-10 * res
    world_limit = (res + src * abs_cs) / 2 - 1e-10 * res
    tile = 256
    for dy in range(0, t-b, tile):
        ys = (np.arange(b+dy, min(b+dy+tile, t))[:, None]+0.5) * res - y0
        for dx in range(0, r-l, tile):
            xs = (np.arange(l+dx, min(l+dx+tile, r))+0.5) * res - x0
            u, v = c*xs + s*ys, -s*xs + c*ys
            ix, iy = np.floor(u/src).astype(np.int64), np.floor(v/src).astype(np.int64)
            out = dest[dy:dy+u.shape[0], dx:dx+u.shape[1]]
            inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
            out[inside] = np.maximum(out[inside], grid.data[iy[inside], ix[inside]])
            for oy in (-1, 0, 1):
                for ox in (-1, 0, 1):
                    sx, sy = ix + ox, iy + oy
                    good = (sx >= 0) & (sx < w) & (sy >= 0) & (sy < h)
                    value = grid.data[sy.clip(0, h-1), sx.clip(0, w-1)]
                    good &= value >= 65
                    if not np.any(good):
                        continue
                    ax, ay = (sx+.5)*src-u, (sy+.5)*src-v
                    good &= ((np.abs(ax) < source_limit) & (np.abs(ay) < source_limit) &
                             (np.abs(c*ax-s*ay) < world_limit) & (np.abs(s*ax+c*ay) < world_limit))
                    np.maximum(out, value, out=out, where=good)


def fuse(grids, max_cells=4_000_000):
    """Input origins are in world. No arena geometry enters the merged map."""
    if not grids:
        raise ValueError('No maps to fuse')
    res = min(grid.resolution for grid in grids)
    bounds = [_bounds(grid, res) for grid in grids]
    left = min(b[0] for b in bounds)
    bottom = min(b[1] for b in bounds)
    w, h = max(b[2] for b in bounds)-left, max(b[3] for b in bounds)-bottom
    if w <= 0 or h <= 0 or w*h > max_cells:
        raise ValueError('World grid exceeds map cell budget; check starts and resolution')
    result = Grid(res, (left*res, bottom*res, 0.), np.full((h, w), -1, np.int8))
    for grid, rect in zip(grids, bounds):
        _project(grid, result, rect, left, bottom)
    return result
