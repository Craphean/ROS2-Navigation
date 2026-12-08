"""Free-fly inspection camera using Gazebo Classic services."""

from __future__ import annotations

import json
import json
import math
import threading
from typing import Any

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import DeleteModel, SetModelState, SpawnModel
from geometry_msgs.msg import Pose, Point, Quaternion

from .config import Settings

MODEL = "preview_cam"
TOPIC = "/preview_cam/image"

_SDF = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{model}">
    <static>true</static>
    <pose>0 0 2.0 0 0 0</pose>
    <link name="link">
      <sensor name="cam" type="camera">
        <update_rate>{fps:.0f}</update_rate>
        <always_on>true</always_on>
        <visualize>false</visualize>
        <camera>
          <horizontal_fov>{fov:.3f}</horizontal_fov>
          <image>
            <width>{width}</width>
            <height>{height}</height>
            <format>R8G8B8</format>
          </image>
          <clip>
            <near>0.05</near>
            <far>400</far>
          </clip>
        </camera>
        <plugin name="preview_camera_ros" filename="libgazebo_ros_camera.so">
          <cameraName>/preview_cam</cameraName>
          <imageTopicName>image</imageTopicName>
          <frameName>preview_camera</frameName>
        </plugin>
      </sensor>
    </link>
  </model>
</sdf>
"""


class WorldPreview:
    def __init__(self, settings: Settings, node: Any = None) -> None:
        self.settings = settings
        self.node = node
        # Shoulder camera: the eye sits just behind the tracked robot and looks
        # along its heading.  Orbiting a fixed world point put the eye inside
        # walls in every indoor world; the space right behind a robot that got
        # there by driving is the one place guaranteed to be free.
        self.ns = settings.robots[0]
        # Free-fly camera, like the Gazebo viewport: the eye itself is the
        # state.  An orbit camera has to climb above its pivot to look down,
        # and every bundled world has a ceiling slab there, so "look at the
        # floor" was impossible; here pitching down is just a rotation.
        self.pos = [0.0, 0.0, 1.6]
        self.yaw = 0.0      # degrees, direction the camera looks
        self.pitch = -12.0  # degrees, negative looks down
        self.active = False
        self._lock = threading.Lock()

    def _pose(self):
        eye, quat, look = self._eye()
        return Pose(Point(*eye), Quaternion(*quat)), look

    def world_name(self):
        try:
            return json.loads(self.settings.sim_meta_path.read_text()).get("world_name")
        except (OSError, ValueError):
            return None

    def status(self):
        return {"active": self.active, "world": self.world_name(), "ns": self.ns,
                "pos": list(self.pos), "yaw": self.yaw, "pitch": self.pitch, "topic": TOPIC}

    def start(self, **view):
        with self._lock:
            if not self.active:
                self._recenter(view.get("ns") or self.ns)
                try:
                    rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=2.)
                    pose, _ = self._pose()
                    xml = _SDF.format(model=MODEL, fps=12, fov=1.18, width=640, height=360)
                    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
                    resp = spawn(MODEL, xml, "", pose, "world")
                    if not resp.success and "already exists" not in resp.status_message.lower():
                        return {"ok": False, "message": resp.status_message, **self.status()}
                    self.active = True
                except (rospy.ROSException, rospy.ServiceException) as exc:
                    return {"ok": False, "message": str(exc), **self.status()}
        return self.set_view(**view)

    def set_view(self, **view):
        with self._lock:
            if not self.active:
                return {"ok": False, "message": "请先启动预览", **self.status()}
            if view.get("ns") in self.settings.robots and view["ns"] != self.ns:
                self.ns = view["ns"]
                self._recenter(self.ns)
            if view.get("recenter"):
                self._recenter(self.ns)
            if view.get("pos") is not None:
                self.pos = [max(-500., min(500., float(v))) for v in view["pos"]]
                self.pos[2] = max(.1, min(60., self.pos[2]))
            if view.get("yaw") is not None:
                self.yaw = float(view["yaw"]) % 360.
            if view.get("pitch") is not None:
                self.pitch = min(89., max(-89., float(view["pitch"])))
            pose, look = self._pose()
            try:
                service = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
                model = ModelState(model_name=MODEL, pose=pose, reference_frame="world")
                resp = service(model)
                if not resp.success:
                    raise RuntimeError(resp.status_message)
            except (rospy.ServiceException, RuntimeError) as exc:
                self.active = False
                return {"ok": False, "message": str(exc), **self.status()}
            return {"ok": True, "look": list(look), **self.status()}

    def stop(self):
        with self._lock:
            if self.active:
                try:
                    rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)(MODEL)
                except rospy.ServiceException:
                    pass
            self.active = False
            return {"ok": True, **self.status()}

    def _robot_pose(self, ns: str | None = None) -> tuple[float, float, float]:
        """(x, y, yaw) of a robot in world, TF first."""
        name = ns or self.ns
        if self.node is not None:
            pose = self.node.lookup_world_pose(name)
            if pose is not None:
                return (float(pose[0]), float(pose[1]), float(pose[2]))
        try:
            meta = json.loads(self.settings.sim_meta_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return (0.0, 0.0, 0.0)
        pose = meta.get(name) or meta.get("robot1") or [0.0, 0.0, 0.0]
        return (float(pose[0]), float(pose[1]), float(pose[2]))

    def _recenter(self, ns: str) -> None:
        """Stand at the robot's shoulder and look where it is heading."""
        x, y, heading = self._robot_pose(ns)
        self.pos = [x, y, 1.55]
        self.yaw = (math.degrees(heading) + 360.0) % 360.0
        self.pitch = -12.0

    def _eye(
        self,
    ) -> tuple[
        tuple[float, float, float],
        tuple[float, float, float, float],
        tuple[float, float, float],
    ]:
        yaw = math.radians(self.yaw)
        # gz's camera looks along +X and Ry(+) tilts it *down*, so the UI
        # convention (negative pitch = look down) has to be flipped here.
        gp = math.radians(-self.pitch)
        eye = (self.pos[0], self.pos[1], self.pos[2])
        look = (
            eye[0] + 5.0 * math.cos(gp) * math.cos(yaw),
            eye[1] + 5.0 * math.cos(gp) * math.sin(yaw),
            eye[2] - 5.0 * math.sin(gp),
        )
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        cp, sp = math.cos(gp / 2), math.sin(gp / 2)
        quat = (-sy * sp, cy * sp, sy * cp, cy * cp)
        return eye, quat, look
