#!/usr/bin/env python3
"""Join two local Nav2/SLAM sessions in a measured, shared world frame."""
from array import array
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage

from world_core import ROBOTS, compose, fuse, observation, pose, qualified_frame


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def valid_quaternion(q):
    return abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) < 1.e-3


class TeamWorld(Node):
    def __init__(self):
        super().__init__('cav_team_world')
        if self.get_parameter('use_sim_time').value:
            raise ValueError('Hybrid nodes must use hardware time')
        scene = json.loads(Path(self.declare_parameter('scene', '').value).read_text())
        self.starts = {ns: pose(scene[ns]) for ns in ROBOTS}
        self.max_cells = self.declare_parameter('max_map_cells', 4_000_000).value
        self.max_cloud_age = self.declare_parameter('max_cloud_age_sec', 1.).value
        if self.max_cells <= 0 or not math.isfinite(self.max_cloud_age) or self.max_cloud_age <= 0:
            raise ValueError('Positive finite map and timestamp limits required')
        points_enabled = self.declare_parameter('relay_points', False).value
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if self.declare_parameter('cloud_only', False).value:
            self.last_cloud = {}
            self.worker = None
            self.cloud_pub = self.create_publisher(PointCloud2, '/team/points', 5)
            for ns in ROBOTS:
                self.create_subscription(PointCloud2, f'/{ns}/points',
                                         lambda m, n=ns: self.on_cloud(n, m), qos_profile_sensor_data)
            return
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', durable)
        self.dynamic = self.create_publisher(TFMessage, '/tf', 100)
        self.static = self.create_publisher(TFMessage, '/tf_static', durable)
        self.cloud_pub = self.create_publisher(PointCloud2, '/team/points', 5) if points_enabled else None
        self.static_by_child = {}
        self.maps = {}
        self.published = None
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.cached_msg = None
        self.last_publish = -math.inf
        self.last_cloud = {}
        for ns in ROBOTS:
            x, y, h = self.starts[ns]
            root = TransformStamped()
            root.header.stamp = self.get_clock().now().to_msg()
            root.header.frame_id, root.child_frame_id = 'world', ns + '/map'
            root.transform.translation.x, root.transform.translation.y = x, y
            root.transform.rotation.z, root.transform.rotation.w = math.sin(h/2), math.cos(h/2)
            self.static_by_child[root.child_frame_id] = root
            self.create_subscription(OccupancyGrid, f'/{ns}/map',
                                     lambda m, n=ns: self.on_map(n, m), durable)
            self.create_subscription(TFMessage, f'/{ns}/tf',
                                     lambda m, n=ns: self.relay_tf(n, m, False), 100)
            self.create_subscription(TFMessage, f'/{ns}/tf_static',
                                     lambda m, n=ns: self.relay_tf(n, m, True), durable)
            if self.cloud_pub is not None:
                self.create_subscription(PointCloud2, f'/{ns}/points',
                                         lambda m, n=ns: self.on_cloud(n, m), qos_profile_sensor_data)
        self.publish_static()
        self.create_timer(.20, self.merge)

    def recent(self, ns, max_age):
        age = (self.get_clock().now().nanoseconds - ns) * 1.e-9
        return ns > 0 and -.1 <= age <= max_age

    def warn(self, message):
        self.get_logger().warning(message, throttle_duration_sec=3.)

    def publish_static(self):
        self.static.publish(TFMessage(transforms=list(self.static_by_child.values())))

    def relay_tf(self, ns, msg, static):
        accepted = []
        for tf in msg.transforms:
            try:
                parent = qualified_frame(ns, tf.header.frame_id)
                child = qualified_frame(ns, tf.child_frame_id)
            except ValueError:
                self.warn('Invalid frame on ' + ns + ' TF')
                continue
            t = tf.transform.translation
            if (parent == child or child == ns + '/map' or
                    not all(map(math.isfinite, (t.x, t.y, t.z))) or not valid_quaternion(tf.transform.rotation)):
                self.warn('Invalid transform on ' + ns)
                continue
            tf.header.frame_id, tf.child_frame_id = parent, child
            accepted.append(tf)
            if static:
                self.static_by_child[child] = tf
        if accepted:
            if static:
                self.publish_static()
            else:
                self.dynamic.publish(TFMessage(transforms=accepted))

    def on_cloud(self, ns, msg):
        stamp = stamp_ns(msg.header.stamp)
        if not self.recent(stamp, self.max_cloud_age) or stamp <= self.last_cloud.get(ns, 0):
            self.warn('Ignoring stale, future-dated or out-of-order point cloud from ' + ns)
            return
        try:
            source = qualified_frame(ns, msg.header.frame_id)
            if source in (ns + '/map', ns + '/odom'):
                raise ValueError('Expected a raw sensor-frame cloud')
        except ValueError as exc:
            self.warn(str(exc))
            return
        # OctoMap uses the cloud header frame as the ray origin. Keep both
        # the acquisition stamp and sensor-frame payload unchanged.
        msg.header.frame_id = source
        self.last_cloud[ns] = stamp
        self.cloud_pub.publish(msg)

    def on_map(self, ns, msg):
        stamp = stamp_ns(msg.header.stamp)
        # slam_toolbox may retain this exact snapshot while the vehicle is parked.
        # The team supervisor monitors current poses/sensors separately.
        if stamp <= 0 or stamp > self.get_clock().now().nanoseconds + 100_000_000:
            self.warn('Ignoring unstamped or future-dated local map from ' + ns)
            return
        if ns in self.maps and stamp < self.maps[ns][0]:
            return
        try:
            if qualified_frame(ns, msg.header.frame_id) != ns + '/map':
                raise ValueError('Expected map frame')
            q, p = msg.info.origin.orientation, msg.info.origin.position
            if not valid_quaternion(q) or abs(q.x) + abs(q.y) > 1.e-4:
                raise ValueError('Invalid planar map orientation')
            local = pose((p.x, p.y, 2 * math.atan2(q.z, q.w)))
            grid = observation(msg.info.width, msg.info.height, msg.info.resolution,
                               compose(self.starts[ns], local), msg.data, self.max_cells)
        except (ValueError, TypeError, OverflowError) as exc:
            self.warn(f'Invalid map on {ns}: {exc}')
            return
        self.maps[ns] = stamp, grid

    def merge(self):
        if len(self.maps) != len(ROBOTS):
            return
        stamps = tuple(self.maps[ns][0] for ns in ROBOTS)
        # Rotated map resampling can take hundreds of milliseconds. Keep it off
        # the executor that forwards time-critical TF/cloud messages to OctoMap.
        if self.pending is not None:
            job_stamps, future = self.pending
            if future.done():
                self.pending = None
                try:
                    self.cached_msg = self.to_message(future.result(), max(job_stamps))
                    self.published = job_stamps
                    self.last_publish = -math.inf
                except (ValueError, OverflowError) as exc:
                    self.cached_msg = None
                    self.warn('Invalid world map: ' + str(exc))
        if self.pending is None and self.published != stamps:
            inputs = [self.maps[ns][1] for ns in ROBOTS]
            self.pending = stamps, self.worker.submit(fuse, inputs, self.max_cells)

        # Volatile subscribers (including the coordinator) must receive a map
        # after late joining. Static-map heartbeats retain the acquisition stamp.
        now = time.monotonic()
        if self.cached_msg is not None and now - self.last_publish >= 1.:
            self.map_pub.publish(self.cached_msg)
            self.last_publish = now

    @staticmethod
    def to_message(result, stamp):
        msg = OccupancyGrid()
        msg.header.frame_id = 'world'
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        msg.info.height, msg.info.width = result.data.shape
        msg.info.resolution = result.resolution
        msg.info.origin.position.x, msg.info.origin.position.y = result.origin[:2]
        msg.info.origin.orientation.w = 1.
        data = array('b')
        data.frombytes(result.data.tobytes())
        msg.data = data
        return msg


if __name__ == '__main__':
    rclpy.init()
    node = TeamWorld()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.worker is not None:
            node.worker.shutdown(wait=True)
        node.destroy_node()
        rclpy.try_shutdown()
