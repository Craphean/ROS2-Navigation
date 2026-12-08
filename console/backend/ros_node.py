"""ROS Noetic subscriptions, navigation and teleoperation for the web console."""

from __future__ import annotations

import asyncio
import math
import time
from typing import Any

import numpy as np

import rospy
from actionlib_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, LaserScan, PointCloud2
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray

from hier_explore_core.navigation import MoveBaseClient
from std_srvs.srv import SetBool

from .state import StateStore, yaw_from_quaternion
from .cloud import CloudCache
from .config import Settings


class ConsoleNode:
    def __init__(
        self,
        settings: Settings,
        video_hubs: dict[str, Any],
        world_hub: Any = None,
    ):
        self.settings = settings
        self.store = StateStore(settings.robots)
        self.store.sim_meta = {"_path": str(settings.sim_meta_path)}
        self.store.load_sim_meta()
        self.video_hubs = video_hubs
        self.world_hub = world_hub

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer)
        # Last pose taken from TF. Kept across a missed lookup so the map arrow
        # does not jump to the spawn-plus-odometry estimate and back.
        self._tf_pose: dict[str, tuple[tuple[float, float, float], float]] = {}
        self._loop_wall: dict[str, float] = {}

        self.cmd_pubs: dict[str, Any] = {}
        self.nav_clients = {}
        self.toggle_clients = {}
        self._handles = {}
        self.exploration_halted = False
        self.halt_pub = rospy.Publisher("/exploration/halt", Bool, queue_size=1, latch=True)
        for ns in settings.robots:
            self.cmd_pubs[ns] = rospy.Publisher(f"/{ns}/teleop_cmd_vel", Twist, queue_size=1)
            self.nav_clients[ns] = MoveBaseClient(f"/{ns}/move_base")
            self.toggle_clients[ns] = rospy.ServiceProxy(f"/{ns}/velocity_gate/autonomous", SetBool)
            self._subscribe_robot(ns)

        rospy.Subscriber("/map", OccupancyGrid, self._guard(self.store.on_map), queue_size=1)
        rospy.Subscriber("/clock", Clock, self._guard(self._on_clock), queue_size=1)
        rospy.Subscriber("/exploration/markers", MarkerArray, self._guard(self.store.on_markers), queue_size=5)

        self.cloud = CloudCache()
        rospy.Subscriber("/points_merged", PointCloud2, self._guard(self.cloud.update), queue_size=5, buff_size=16 * 1024 * 1024)

        rospy.loginfo(f"console node ready for {list(settings.robots)}; "
            f"sim_meta={settings.sim_meta_path}")

    # ------------------------------------------------------------------
    # Wiring
    # ------------------------------------------------------------------
    def _subscribe_robot(self, ns: str) -> None:
        rospy.Subscriber(f"/{ns}/odom", Odometry, self._guard(lambda msg, n=ns: self.store.on_odom(n, msg)), queue_size=10)
        rospy.Subscriber(f"/{ns}/scan", LaserScan, self._guard(lambda msg, n=ns: self.store.on_scan(n, msg)), queue_size=1)
        rospy.Subscriber(f"/{ns}/move_base/status", GoalStatusArray, self._guard(lambda msg, n=ns: self.store.on_goal_status(n, "to_pose", msg)), queue_size=10)
        hub = self.video_hubs.get(ns)
        if hub is not None:
            rospy.Subscriber(f"/{ns}/camera/image_raw", Image, self._guard(
                    lambda msg, n=ns, h=hub: (h.on_image(msg), self.store.on_image(n))
                ), queue_size=1, buff_size=16 * 1024 * 1024)

        if self.world_hub is not None:
            # The Gazebo world preview camera is bridged in by the console
            # itself, so this subscription is always present and simply sees
            # nothing while the preview is off.
            rospy.Subscriber("/preview_cam/image", Image, self._guard(self.world_hub.on_image), queue_size=1, buff_size=16 * 1024 * 1024)

    def _guard(self, callback: Any) -> Any:
        def wrapper(msg: Any) -> None:
            try:
                callback(msg)
            except Exception as exc:  # noqa: BLE001 - a dead callback kills the spin thread
                rospy.logerr(f"callback failed: {exc!r}")

        return wrapper

    # ------------------------------------------------------------------
    # Poses / transforms
    # ------------------------------------------------------------------
    def _spawn_pose(self, ns: str) -> tuple[float, float, float]:
        entry = self.store.sim_meta.get(ns)
        if isinstance(entry, (list, tuple)) and len(entry) >= 3:
            return float(entry[0]), float(entry[1]), float(entry[2])
        return 0.0, 0.0, 0.0

    def _on_clock(self, msg: Any) -> None:
        """Drop TF when Gazebo restarts and /clock jumps backwards.

        The buffer keeps the newest stamp. A new run's transforms are stamped
        from zero, so they are treated as older than the previous run and the
        map arrows freeze while odometry and the cameras keep moving.
        """
        now = msg.clock.to_sec()
        previous = self.store.clock
        if previous is not None and now < previous - 0.5:
            rospy.logwarn(f"sim clock went backwards ({previous:.1f}s -> {now:.1f}s); "
                "clearing the previous world")
            self.reset_session()
        elif previous is not None and now > previous + 1.0:
            # The merge node already drops scans whose pose jumped. The
            # accumulated cloud stays, so a clock hiccup does not erase the map.
            rospy.logwarn(f"sim clock jumped forward ({previous:.1f}s -> {now:.1f}s); "
                "keeping the accumulated point cloud")
        self.store.on_clock(msg)

    def _pose_from_tf(self, tf: Any) -> tuple[float, float, float]:
        translation = tf.transform.translation
        rotation = tf.transform.rotation
        return (
            float(translation.x),
            float(translation.y),
            yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w),
        )

    def reset_session(self) -> None:
        """Drop the previous world's map, cloud and TF.

        The console process outlives Gazebo. Without this, a mine run keeps
        the house occupancy grid and the accumulated cloud, and TF rejects
        the new run's transforms as older than the house stamps, so the
        coordinate readout freezes while the camera keeps moving.
        """
        self.tf_buffer.clear()
        self._tf_pose.clear()
        self._loop_wall.clear()
        self.cloud.clear()
        self.store.reset_world()
        self.store.load_sim_meta()

    def lookup_world_pose(self, ns: str) -> tuple[float, float, float] | None:
        # Latest TF, not the exact sim-clock instant. The latest sample is
        # usually a few milliseconds behind /clock, and asking for that exact
        # time raises ExtrapolationException. Falling through to the
        # spawn-plus-odometry estimate then paints the arrow ~0.6 m away for
        # one frame.
        try:
            tf = self.tf_buffer.lookup_transform(
                "world", f"{ns}/base_footprint", rospy.Time(0)
            )
        except Exception:  # noqa: BLE001 - TF is expected to be missing at boot
            tf = None
        if tf is not None:
            stamp = float(tf.header.stamp.secs) + float(tf.header.stamp.nsecs) * 1e-9
            clock = self.store.clock or 0.0
            # A second TF publisher can stamp map->odom ahead of /clock.
            # Clearing the buffer and falling through to spawn+odometry made
            # the arrow jump between the two estimates every frame.
            if not (clock > 0.0 and stamp > clock + 1.0):
                pose = self._pose_from_tf(tf)
                self._tf_pose[ns] = (pose, time.monotonic())
                return pose
        held = self._tf_pose.get(ns)
        if held is not None and time.monotonic() - held[1] < 5.0:
            return held[0]
        with self.store.lock:
            local = self.store.robots[ns].local_pose
        if local is None:
            return None
        x0, y0, yaw0 = self._spawn_pose(ns)
        lx, ly, lyaw = local
        cos0, sin0 = math.cos(yaw0), math.sin(yaw0)
        return (
            x0 + cos0 * lx - sin0 * ly,
            y0 + sin0 * lx + cos0 * ly,
            yaw0 + lyaw,
        )

    def world_to_map(
        self, ns: str, x: float, y: float, yaw: float
    ) -> tuple[float, float, float]:
        """SE(2) transform of a world pose into ``<ns>/map``.

        Nav2 only understands its own local map frame; sending world
        coordinates directly makes the robot drive off to infinity.
        """
        try:
            tf = self.tf_buffer.lookup_transform(f"{ns}/map", "world", rospy.Time(0))
            rotation = tf.transform.rotation
            yaw_t = yaw_from_quaternion(
                rotation.x, rotation.y, rotation.z, rotation.w
            )
            tx = float(tf.transform.translation.x)
            ty = float(tf.transform.translation.y)
        except Exception:  # noqa: BLE001
            x0, y0, yaw0 = self._spawn_pose(ns)
            yaw_t = -yaw0
            tx = -(math.cos(yaw_t) * x0 - math.sin(yaw_t) * y0)
            ty = -(math.sin(yaw_t) * x0 + math.cos(yaw_t) * y0)
        cos_t, sin_t = math.cos(yaw_t), math.sin(yaw_t)
        local_x = tx + cos_t * x - sin_t * y
        local_y = ty + sin_t * x + cos_t * y
        return local_x, local_y, yaw + yaw_t

    # ------------------------------------------------------------------
    # Navigation
    # ------------------------------------------------------------------
    async def navigate_world(self, ns: str, x: float, y: float, yaw: float, timeout: float) -> str:
        client = self.nav_clients.get(ns)
        if client is None or not client.ready():
            return "FAILED"
        local_x, local_y, local_yaw = self.world_to_map(ns, x, y, yaw)
        pose = PoseStamped()
        pose.header.frame_id = f"{ns}/map"
        pose.pose.position.x = local_x
        pose.pose.position.y = local_y
        pose.pose.orientation.z = math.sin(local_yaw / 2.)
        pose.pose.orientation.w = math.cos(local_yaw / 2.)
        self.set_goal(ns, x, y, yaw)
        try:
            handle = client.send([pose])
        except Exception as exc:
            rospy.logerr(f"[{ns}] move_base send failed: {exc}")
            return "FAILED"
        self._handles[ns] = handle
        try:
            result = await asyncio.wait_for(asyncio.shield(asyncio.wrap_future(handle.result)), timeout)
            if result.status == GoalStatus.SUCCEEDED:
                return "OK"
            if result.status in (GoalStatus.PREEMPTED, GoalStatus.RECALLED):
                return "CANCELED"
            return "FAILED"
        except asyncio.TimeoutError:
            handle.cancel()
            return "TIMEOUT"
        except asyncio.CancelledError:
            handle.cancel()
            raise
        finally:
            if self._handles.get(ns) is handle:
                self._handles.pop(ns)

    async def cancel_goal(self, ns: str) -> None:
        handle = self._handles.pop(ns, None)
        if handle is not None:
            handle.cancel()

    def set_exploration_halt(self, halted: bool) -> None:
        """Tell the coordinator to stop dispatching. Latched, so a late joiner sees it."""
        self.exploration_halted = bool(halted)
        msg = Bool()
        msg.data = self.exploration_halted
        self.halt_pub.publish(msg)

    async def cancel_all_navigation(self) -> None:
        for client in self.nav_clients.values():
            client.client.cancel_all_goals()

    def set_goal(self, ns: str, x: float, y: float, yaw: float) -> None:
        with self.store.lock:
            self.store.robots[ns].goal_world = (x, y)

    def publish_cmd(self, ns: str, vx: float, wz: float) -> None:
        publisher = self.cmd_pubs.get(ns)
        if publisher is None:
            return
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        publisher.publish(msg)

    def front_clearance(self, ns: str, half_angle: float = 0.44) -> float | None:
        """Minimum range inside a forward cone, in metres."""
        with self.store.lock:
            robot = self.store.robots[ns]
            ranges = robot.scan
            angles = robot.scan_angles
        if ranges is None or angles is None or ranges.size == 0:
            return None
        window = (np.abs(angles) <= half_angle) & (ranges > 0.02)
        if not window.any():
            return None
        return float(ranges[window].min())

    async def set_autonomous(self, ns: str, enable: bool) -> tuple[bool, str]:
        client = self.toggle_clients.get(ns)
        if client is None:
            return False, "no client"
        try:
            loop = asyncio.get_running_loop()
            response = await asyncio.wait_for(loop.run_in_executor(None, client, enable), 2.)
        except Exception as exc:
            return False, str(exc)
        return bool(response.success), str(response.message)

    def safe_stop(self) -> None:
        for ns in self.settings.robots:
            for _ in range(5):
                self.publish_cmd(ns, 0.0, 0.0)
