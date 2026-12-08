"""ROS Noetic move_base client for a single pose or a cancellable tour."""

from concurrent.futures import Future, ThreadPoolExecutor
from copy import deepcopy
from threading import RLock
from time import monotonic, sleep
from types import SimpleNamespace

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal


# Keep application callbacks out of actionlib's connection threads and goal locks.
_callbacks = ThreadPoolExecutor(max_workers=4)


class MoveBaseClient:
    def __init__(self, topic):
        self.client = actionlib.ActionClient(topic, MoveBaseAction)

    def ready(self):
        client = self.client
        status = client.last_status_msg
        if status is None:
            return False
        server = status._connection_header.get('callerid')
        return bool(server and client.pub_goal.impl.has_connection(server)
                    and client.pub_cancel.impl.has_connection(server)
                    and client.status_sub.get_num_connections()
                    and client.result_sub.get_num_connections()
                    and client.feedback_sub.get_num_connections())

    def wait_ready(self, seconds):
        deadline = monotonic() + seconds
        while not (self.ready() or rospy.is_shutdown() or monotonic() >= deadline):
            sleep(0.05)
        return self.ready()

    def send(self, poses, on_waypoint=None):
        return Navigation(self.client, list(poses), on_waypoint)


class Navigation:
    def __init__(self, client, poses, on_waypoint):
        if not poses:
            raise ValueError('A navigation request needs at least one pose')
        self.result = Future()
        self._lock = RLock()
        self._client = client
        self._poses = poses
        self._on_waypoint = on_waypoint
        self._index = 0
        self._cancelling = False
        with self._lock:
            self._send()

    def _send(self):
        pose = deepcopy(self._poses[self._index])
        pose.header.stamp = rospy.Time.now()
        self._handle = self._client.send_goal(
            MoveBaseGoal(target_pose=pose), transition_cb=self._transition)

    def _transition(self, handle):
        if handle.get_comm_state() == actionlib.CommState.DONE:
            _callbacks.submit(self._finished, handle)

    def _finished(self, handle):
        progress = None
        result = None
        with self._lock:
            if handle != self._handle or self.result.done():
                return
            status = handle.get_goal_status()
            if status == GoalStatus.SUCCEEDED and not self._cancelling and self._index + 1 < len(self._poses):
                self._index += 1
                progress = self._index
                try:
                    self._send()
                except Exception as exc:
                    progress = None
                    result = SimpleNamespace(status=GoalStatus.LOST, text=str(exc))
            else:
                result = SimpleNamespace(status=status, text=handle.get_goal_status_text())
        if progress is not None and self._on_waypoint:
            self._on_waypoint(progress)
        if result is not None:
            self.result.set_result(result)

    def cancel(self):
        with self._lock:
            if not self.result.done() and not self._cancelling:
                self._cancelling = True
                self._handle.cancel()
