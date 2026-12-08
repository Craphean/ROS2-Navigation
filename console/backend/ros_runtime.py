"""Manage rospy's process lifetime alongside the FastAPI application."""
import rospy

from .ros_node import ConsoleNode


class RosRuntime:
    def __init__(self, settings, video_hubs, world_hub=None):
        rospy.init_node('mine_inspection_console', disable_signals=True)
        self.node = ConsoleNode(settings, video_hubs, world_hub)

    def shutdown(self):
        try:
            self.node.safe_stop()
        finally:
            rospy.signal_shutdown('console shutdown')
