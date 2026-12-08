#!/usr/bin/env python3
"""Join two local Nav2/SLAM sessions in a measured, shared world frame."""
from array import array
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import time

import rospy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage

import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
from world_core import ROBOTS, compose, fuse, observation, pose, qualified_frame


def stamp_ns(stamp):
    return stamp.secs * 1_000_000_000 + stamp.nsecs


def valid_quaternion(q):
    return abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) < 1.e-3


class TeamWorld:
    def __init__(self):
        if rospy.get_param('/use_sim_time', False):
            raise ValueError('Hybrid nodes must use hardware time')
        scene = json.loads(Path(rospy.get_param('~scene', '')).read_text())
        self.starts = {ns: pose(scene[ns]) for ns in ROBOTS}
        self.max_cells = rospy.get_param('~max_map_cells', 4_000_000)
        self.max_cloud_age = rospy.get_param('~max_cloud_age_sec', 1.)
        if self.max_cells <= 0 or not math.isfinite(self.max_cloud_age) or self.max_cloud_age <= 0:
            raise ValueError('Positive finite map and timestamp limits required')
        points_enabled = rospy.get_param('~relay_points', False)

        if rospy.get_param('~cloud_only', False):
            self.last_cloud = {}
            self.worker = None
            self.cloud_pub = rospy.Publisher('/team/points', PointCloud2, queue_size=5)
            for ns in ROBOTS:
                rospy.Subscriber(f'/{ns}/points', PointCloud2, lambda m, n=ns: self.on_cloud(n, m), queue_size=1, buff_size=16 * 1024 * 1024)
            return
        self.map_pub = rospy.Publisher('/map', OccupancyGrid, queue_size=1, latch=True)
        self.dynamic = rospy.Publisher('/tf', TFMessage, queue_size=100)
        self.static = rospy.Publisher('/tf_static', TFMessage, queue_size=1, latch=True)
        self.cloud_pub = rospy.Publisher('/team/points', PointCloud2, queue_size=5) if points_enabled else None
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
            root.header.stamp = rospy.Time.now()
            root.header.frame_id, root.child_frame_id = 'world', ns + '/map'
            root.transform.translation.x, root.transform.translation.y = x, y
            root.transform.rotation.z, root.transform.rotation.w = math.sin(h/2), math.cos(h/2)
            self.static_by_child[root.child_frame_id] = root
            rospy.Subscriber(f'/{ns}/map', OccupancyGrid, lambda m, n=ns: self.on_map(n, m), queue_size=1)
            rospy.Subscriber(f'/{ns}/tf', TFMessage, lambda m, n=ns: self.relay_tf(n, m, False), queue_size=100)
            rospy.Subscriber(f'/{ns}/tf_static', TFMessage, lambda m, n=ns: self.relay_tf(n, m, True), queue_size=1)
            if self.cloud_pub is not None:
                rospy.Subscriber(f'/{ns}/points', PointCloud2, lambda m, n=ns: self.on_cloud(n, m), queue_size=1, buff_size=16 * 1024 * 1024)
        self.publish_static()
        rospy.Timer(rospy.Duration(.20), lambda _event: (self.merge)())

    def recent(self, ns, max_age):
        age = (rospy.Time.now().to_nsec() - ns) * 1.e-9
        return ns > 0 and -.1 <= age <= max_age

    def warn(self, message):
        rospy.logwarn_throttle(3., message)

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
        if stamp <= 0 or stamp > rospy.Time.now().to_nsec() + 100_000_000:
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
        msg.header.stamp.secs, msg.header.stamp.nsecs = divmod(stamp, 10**9)
        msg.info.height, msg.info.width = result.data.shape
        msg.info.resolution = result.resolution
        msg.info.origin.position.x, msg.info.origin.position.y = result.origin[:2]
        msg.info.origin.orientation.w = 1.
        data = array('b')
        data.frombytes(result.data.tobytes())
        msg.data = data
        return msg


def main():
    rospy.init_node("cav_team_world")
    node = TeamWorld()
    rospy.spin()
    if node.worker is not None:
        node.worker.shutdown(wait=True)


if __name__ == "__main__":
    main()
