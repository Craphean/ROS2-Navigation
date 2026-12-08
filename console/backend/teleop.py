"""Manual teleoperation with a lease and a 300 ms deadman switch."""

from __future__ import annotations

import asyncio
import time

import rospy
from typing import Any

from .config import Settings
from .ros_node import ConsoleNode


class TeleopError(RuntimeError):
    pass


class TeleopGate:
    def __init__(self, node: ConsoleNode, settings: Settings):
        self.node = node
        self.settings = settings
        self.owner: str | None = None
        self.ns: str | None = None
        self.vx = 0.0
        self.wz = 0.0
        self.last_cmd = 0.0
        self.estopped = False
        self._lock = asyncio.Lock()
        self._task: asyncio.Task | None = None
        self._releasing = False

    def start(self) -> None:
        if self._task is None:
            self._task = asyncio.create_task(self._pump(), name="teleop-pump")

    async def stop(self) -> None:
        if self._task is not None:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None
        if self.owner:
            await self.release()

    # ------------------------------------------------------------------
    async def acquire(self, ns: str, owner: str) -> dict[str, Any]:
        if ns not in self.settings.robots:
            raise TeleopError(f"未知机器人 {ns}")
        if self.estopped:
            raise TeleopError("急停未解除，无法接管")
        async with self._lock:
            if self.owner and self.owner != owner:
                raise TeleopError("另一名操作员正在控制")
            with self.node.store.lock:
                status = self.node.store.robots[ns].nav_status
            if status in (1, 2, 3):
                raise TeleopError("机器人正在执行导航任务，请先取消")
            ok, message = await self.node.set_autonomous(ns, False)
            if not ok:
                raise TeleopError(f"无法关闭导航速度转发：{message}")
            self.owner = owner
            self.ns = ns
            self.vx = 0.0
            self.wz = 0.0
            self.last_cmd = 0.0
            for _ in range(5):
                self.node.publish_cmd(ns, 0.0, 0.0)
                await asyncio.sleep(0.02)
        return {"ok": True, "ns": ns, "owner": owner}

    async def release(self) -> None:
        async with self._lock:
            if self._releasing:
                return
            self._releasing = True
            ns = self.ns
            try:
                if ns:
                    for _ in range(10):
                        self.node.publish_cmd(ns, 0.0, 0.0)
                        await asyncio.sleep(0.05)
                    # E-stop owns the monitor until it is cleared. Re-arming
                    # here would let move_base's last command through again.
                    if not self.estopped:
                        await self.node.set_autonomous(ns, True)
            finally:
                self.owner = None
                self.ns = None
                self.vx = self.wz = 0.0
                self.last_cmd = 0.0
                self._releasing = False

    def set_cmd(self, ns: str, vx: float, wz: float) -> None:
        if not self.owner or self.ns != ns:
            raise TeleopError("尚未取得该机器人的控制权")
        self.vx = max(-0.15, min(0.35, float(vx)))
        self.wz = max(-0.8, min(0.8, float(wz)))
        self.last_cmd = time.monotonic()

    async def estop(self) -> None:
        """Stop both robots and keep the explorer from sending another goal.

        Publishing zeros on /cmd_vel alone does nothing while move_base is running:
        the velocity gate overwrites them, and the coordinator re-dispatches
        any robot that becomes idle within one cycle. Drop the lease without
        re-enabling the monitor, halt the coordinator, cancel every move_base action,
        and hold zero velocity until clear_estop.
        """
        self.estopped = True
        self.vx = self.wz = 0.0
        self.last_cmd = 0.0
        # release() would turn the velocity gate back on. Just drop the lease.
        self.owner = None
        self.ns = None
        self.node.set_exploration_halt(True)
        for ns in self.settings.robots:
            self.node.publish_cmd(ns, 0.0, 0.0)
        await asyncio.gather(
            *(self._silence(ns) for ns in self.settings.robots),
            self.node.cancel_all_navigation(),
        )

    async def _silence(self, ns: str) -> None:
        await self.node.set_autonomous(ns, False)
        # Zeros have to land after the monitor stops forwarding move_base.
        for _ in range(5):
            self.node.publish_cmd(ns, 0.0, 0.0)
            await asyncio.sleep(0.02)

    async def clear_estop(self) -> None:
        """Allow driving again. Exploration stays halted until it is started."""
        self.estopped = False
        for ns in self.settings.robots:
            ok = False
            message = ""
            for _ in range(3):
                ok, message = await self.node.set_autonomous(ns, True)
                if ok:
                    break
                await asyncio.sleep(0.2)
            if not ok:
                rospy.logerr(
                    f"[{ns}] velocity gate stayed off after estop clear: {message}"
                )

    # ------------------------------------------------------------------
    async def _pump(self) -> None:
        while True:
            try:
                await asyncio.sleep(0.05)
                if self.estopped:
                    for ns in self.settings.robots:
                        self.node.publish_cmd(ns, 0.0, 0.0)
                    continue
                if not self.owner or not self.ns:
                    continue
                age = time.monotonic() - self.last_cmd if self.last_cmd else 1e9
                vx, wz = self.vx, self.wz
                if self.estopped or age > 0.3:
                    vx = wz = 0.0
                if vx > 0.0:
                    clearance = self.node.front_clearance(self.ns)
                    if clearance is not None and clearance < 0.22:
                        vx = 0.0
                self.node.publish_cmd(self.ns, vx, wz)
                if age > 10.0 and not self._releasing:
                    # Long idle: hand control back and re-arm the monitor.  The
                    # 300 ms deadman above already stopped the robot.
                    asyncio.create_task(self.release())
            except asyncio.CancelledError:
                raise
            except Exception:  # noqa: BLE001 - the pump must never die
                await asyncio.sleep(0.2)

    def status(self) -> dict[str, Any]:
        return {
            "owner": self.owner,
            "ns": self.ns,
            "estopped": self.estopped,
            "vx": self.vx,
            "wz": self.wz,
        }
