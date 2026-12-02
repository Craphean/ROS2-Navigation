#!/usr/bin/env python3
"""Single-physical-robot mode: express its local SLAM map in coordinator world."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from tf2_msgs.msg import TFMessage


class SoloWorld(Node):
    def __init__(self):
        super().__init__('cav_solo_world')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.map = self.create_publisher(OccupancyGrid, '/map', latched)
        self.dynamic = self.create_publisher(TFMessage, '/tf', 30)
        self.static = self.create_publisher(TFMessage, '/tf_static', latched)
        self.transforms = {}
        root = TransformStamped()
        root.header.stamp = self.get_clock().now().to_msg()
        root.header.frame_id, root.child_frame_id = 'world', 'robot1/map'
        root.transform.rotation.w = 1.
        self.transforms[root.child_frame_id] = root
        self.static.publish(TFMessage(transforms=[root]))
        self.create_subscription(OccupancyGrid, '/robot1/map', self.on_map, latched)
        self.create_subscription(TFMessage, '/robot1/tf', lambda m: self.relay(m, False), 50)
        self.create_subscription(TFMessage, '/robot1/tf_static', lambda m: self.relay(m, True), latched)

    def on_map(self, msg):
        if msg.header.frame_id.strip('/') == 'map':
            msg.header.frame_id = 'world'
            self.map.publish(msg)

    def relay(self, msg, static):
        for tf in msg.transforms:
            tf.header.frame_id = 'robot1/' + tf.header.frame_id.lstrip('/')
            tf.child_frame_id = 'robot1/' + tf.child_frame_id.lstrip('/')
            if static:
                self.transforms[tf.child_frame_id] = tf
        if static:
            self.static.publish(TFMessage(transforms=list(self.transforms.values())))
        else:
            self.dynamic.publish(msg)


if __name__ == '__main__':
    rclpy.init()
    node = SoloWorld()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
