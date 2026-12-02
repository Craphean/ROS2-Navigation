"""Project a PointCloud2 into a horizontal scan at the calibrated lidar origin."""
import math

import numpy as np

BINS = 360
RANGE_MIN = 0.05


def xyz_fields(msg):
    formats = {7: 'f4', 8: 'f8'}
    axes = {f.name: f for f in msg.fields if f.name in ('x', 'y', 'z')}
    if (len(axes) != 3 or msg.width <= 0 or msg.height <= 0
            or msg.row_step < msg.width * msg.point_step
            or len(msg.data) != msg.row_step * msg.height):
        raise ValueError('invalid PointCloud2 shape or XYZ fields')
    values = []
    for name in ('x', 'y', 'z'):
        field = axes[name]
        if field.count != 1 or field.datatype not in formats:
            raise ValueError('XYZ must be scalar FLOAT32 or FLOAT64')
        dtype = np.dtype(('>' if msg.is_bigendian else '<') + formats[field.datatype])
        if field.offset < 0 or field.offset + dtype.itemsize > msg.point_step:
            raise ValueError('XYZ field outside point_step')
        values.append(np.ndarray((msg.height, msg.width), dtype, buffer=msg.data,
                                 offset=field.offset, strides=(msg.row_step, msg.point_step)).ravel())
    return values


class Projection:
    def __init__(self, mount, footprint, heights, max_range):
        self.dx, self.dy, self.dz, roll, pitch, yaw = mount
        self.front, self.rear, self.half_width = footprint
        self.low, self.high = heights
        self.max_range = max_range
        if (not all(math.isfinite(v) for v in (*mount, *footprint, *heights, max_range))
                or min(footprint) <= 0 or not 0 < self.low < self.high
                or self.dz <= 0 or max_range <= 0.15):
            raise ValueError('invalid lidar mount, footprint, height band or range')
        self.cr, self.cp, self.cy = map(math.cos, (roll, pitch, yaw))
        self.sr, self.sp, self.sy = map(math.sin, (roll, pitch, yaw))

    def ranges(self, x, y, z):
        valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & ((x != 0) | (y != 0) | (z != 0))
        x, y, z = x[valid], y[valid], z[valid]
        yr = self.cr*y - self.sr*z
        zr = self.sr*y + self.cr*z
        xp = self.cp*x + self.sp*zr
        height = self.dz - self.sp*x + self.cp*zr
        dx, dy = self.cy*xp - self.sy*yr, self.sy*xp + self.cy*yr
        distance = np.hypot(dx, dy)
        bx, by = dx + self.dx, dy + self.dy
        outside = (bx > self.front) | (bx < -self.rear) | (np.abs(by) > self.half_width)
        keep = (outside & (height >= self.low) & (height <= self.high)
                & (distance >= RANGE_MIN) & (distance <= self.max_range))
        angles = np.arctan2(dy[keep], dx[keep])
        bins = np.rint((angles + math.pi) * (BINS / (2*math.pi))).astype(int) % BINS
        nearest = np.full(BINS, np.inf)
        np.minimum.at(nearest, bins, distance[keep])
        if not np.any(keep):
            raise ValueError('no usable obstacle returns in calibrated height band')
        # Zero on the local link represents an unobserved sector, never free space.
        return np.where(np.isfinite(nearest), nearest, 0.).tolist()
