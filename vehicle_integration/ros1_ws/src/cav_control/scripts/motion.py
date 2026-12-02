"""Reference generation in the same metric frame as cav_msgs/VehicleState."""
import math

DT = 0.04
SAMPLES = 46  # cav_control reads nearest + 40 and requires >=20 for lateral control.


def local_arc(x, y, heading, wheelbase, v, yaw_rate, max_speed, max_angle):
    """Return drivable rolling reference, or an empty list requesting a stop."""
    if not all(map(math.isfinite, (x, y, heading, wheelbase, v, yaw_rate, max_speed, max_angle))):
        return []
    if wheelbase <= 0 or not 0.001 < v <= max_speed or not 0 < max_angle < math.pi / 2:
        return []
    k = yaw_rate / v
    if abs(math.atan(wheelbase * k)) > max_angle + 1e-9:
        return []
    points = []
    for i in range(SAMPLES):
        t = i * DT
        delta = yaw_rate * t
        # Midpoint/chord form stays accurate for nearly straight trajectories.
        half = delta / 2
        chord = v * t * (math.sin(half) / half if half else 1.0)
        points.append((t, x + chord * math.cos(heading + half),
                       y + chord * math.sin(heading + half), v,
                       math.atan2(math.sin(heading + delta), math.cos(heading + delta)), k))
    return points


def local_pose(x, y, heading, origin):
    ox, oy, yaw = origin
    dx, dy = x - ox, y - oy
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy, math.remainder(heading - yaw, 2 * math.pi)


def rear_axle(x, y, h, vx, vy, omega, ref_x, ref_y):
    """Offset is the reported point relative to the rear axle, body X forward/Y left."""
    return (x - ref_x * math.cos(h) + ref_y * math.sin(h),
            y - ref_x * math.sin(h) - ref_y * math.cos(h),
            vx + omega * ref_y, vy - omega * ref_x)
