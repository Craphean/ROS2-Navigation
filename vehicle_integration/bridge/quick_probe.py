"""Collect only fixed vehicle geometry from the live ROS 1 graph."""
import math
import threading
import time

import rospy
import tf2_ros
from tf2_msgs.msg import TFMessage
from tf.transformations import euler_from_quaternion


def snapshot(state, lidar_frame):
    buffer = tf2_ros.Buffer()
    lock = threading.Lock()

    def collect(msg):
        with lock:
            for transform in msg.transforms:
                buffer.set_transform_static(transform, 'quick_start')

    subscriber = rospy.Subscriber('/tf_static', TFMessage, collect, queue_size=100)
    try:
        # Multiple latched publishers may each carry a different fixed joint.
        time.sleep(2.)
    finally:
        subscriber.unregister()

    def pose(target, source):
        try:
            with lock:
                tf = buffer.lookup_transform(target, source, rospy.Time(0)).transform
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None
        p, q = tf.translation, tf.rotation
        rotation = [q.x, q.y, q.z, q.w]
        if not all(map(math.isfinite, [p.x, p.y, p.z] + rotation)) or abs(sum(v*v for v in rotation)-1) > .001:
            raise ValueError('无效的静态变换 ' + target + ' <- ' + source)
        return [p.x, p.y, p.z, *euler_from_quaternion(rotation)]

    # rear_axle_ground explicitly denotes a ground-level, forward/left/up frame.
    brake = rospy.get_param('/cav_hybrid/calibration/braking', {})
    return dict(rear_bumper=pose('rear_axle_ground', 'rear_bumper_edge'), braking=brake,
                length=state.size_x, width=state.size_y, wheelbase=state.wheelbase,
                lidar_frame=lidar_frame, base_lidar=pose('base_link', lidar_frame),
                axle_lidar=pose('rear_axle_ground', lidar_frame),
                axle_center=pose('rear_axle_ground', 'vehicle_center'))
