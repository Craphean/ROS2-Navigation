#!/usr/bin/env python3
"""Read-only field checks. Run each side in its own sourced ROS environment."""
import argparse
import math
import sys
import time


def ros1(args):
    import rospy
    from cav_msgs.msg import VehicleState, Control

    rospy.init_node('cav_preflight', anonymous=True)
    if rospy.get_param('/use_sim_time', False):
        raise ValueError('ROS 1 is using simulated time')
    status, message, graph = rospy.get_master().getSystemState()
    if status != 1:
        raise RuntimeError(message)
    pubs, subs, _ = map(dict, graph)
    if pubs.get(args.output):
        raise ValueError(f'Expected preview-only launch. {args.output} publishers: {pubs[args.output]}')
    if not subs.get(args.output):
        raise ValueError(f'No chassis subscriber on {args.output}')
    if args.driver_node and args.driver_node not in subs[args.output]:
        raise ValueError(f'{args.driver_node} is not subscribed to {args.output}')
    print('Chassis subscribers:', ', '.join(subs[args.output]))
    for topic, cls in [(args.state, VehicleState), ('/robot1/cav/control_preview', Control)]:
        if len(pubs.get(topic, [])) != 1:
            raise ValueError(f'Expected one publisher on {topic}: {pubs.get(topic, [])}')
        previous = None
        for _ in range(3):
            m = rospy.wait_for_message(topic, cls, timeout=4.)
            age = rospy.get_time() - m.timestamp
            if not 0 <= age <= .25 or (previous is not None and m.timestamp <= previous):
                raise ValueError(f'{topic}: stale or non-increasing timestamp')
            previous = m.timestamp
            if cls is Control:
                if m.speed_cmd != 0 or m.steering_cmd_front_wheel != 0:
                    raise ValueError('Cancel navigation and check zero-speed preview first')
            elif (not all(map(math.isfinite, (m.x, m.y, m.heading, m.yaw_rate, m.speed_x,
                                              m.speed_y, m.wheelbase))) or m.wheelbase <= 0
                  or abs(m.speed_x) > .01):
                raise ValueError('Need valid metric state and a stationary vehicle')
        if cls is VehicleState:
            print(f'wheelbase={m.wheelbase} m, mode={m.vehicle_mode}, gear={m.gear_pos}, bywire={m.by_wire_enabled}')
        print(topic, 'OK')


def ros2(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=[])
    node = Node('cav_preflight', cli_args=['--ros-args', '-r', '/tf:=/robot1/tf',
                                          '-r', '/tf_static:=/robot1/tf_static'])
    try:
        if node.get_parameter('use_sim_time').value:
            raise ValueError('ROS 2 is using simulated time')
        buf = Buffer()
        listener = TransformListener(buf, node)
        samples = {}
        counts = {'scan': 0, 'odom': 0}
        def save(key, msg):
            last = samples.get(key)
            if last is None or Time.from_msg(msg.header.stamp) > Time.from_msg(last.header.stamp):
                counts[key] += 1
                samples[key] = msg
        node.create_subscription(LaserScan, args.scan, lambda m: save('scan', m), qos_profile_sensor_data)
        node.create_subscription(Odometry, '/robot1/odom', lambda m: save('odom', m), qos_profile_sensor_data)
        start = time.monotonic()
        reason = 'Waiting for fresh scan, odometry and TF'
        while time.monotonic() - start < 10:
            rclpy.spin_once(node, timeout_sec=.1)
            if min(counts.values()) < 3:
                continue
            scan, odom = samples['scan'], samples['odom']
            now = node.get_clock().now().nanoseconds
            if any(not 0 <= (now - Time.from_msg(msg.header.stamp).nanoseconds) * 1e-9 <= limit
                   for msg, limit in ((scan, 1.), (odom, .25))):
                reason = 'Stale scan or odometry'
                continue
            if not any(math.isfinite(x) and scan.range_min <= x <= scan.range_max for x in scan.ranges):
                reason = 'No valid scan returns'
                continue
            if odom.header.frame_id != 'odom' or odom.child_frame_id != 'base_footprint':
                reason = 'Odometry frame IDs must match the navigation configuration'
                continue
            stamp = Time.from_msg(scan.header.stamp)
            if not all(buf.can_transform(target, source, stamp) for target, source in
                       [('base_footprint', scan.header.frame_id), ('map', 'base_footprint')]):
                reason = 'Missing map/base/laser transform at scan acquisition time'
                continue
            pubs = node.get_publishers_info_by_topic(args.cmd)
            expected = 'geometry_msgs/msg/' + args.cmd_type
            if len(pubs) != 1 or pubs[0].topic_type != expected:
                reason = f'Expected a single {expected} publisher on {args.cmd}'
                continue
            subscribers = node.get_subscriptions_info_by_topic(args.cmd)
            if not any(s.node_name == 'cav_nav' and s.topic_type == expected for s in subscribers):
                reason = f'cav_nav has no matching subscription on {args.cmd}'
                continue
            print(f'{args.scan}, /robot1/odom and TF OK. {args.cmd} publisher: {pubs[0].node_namespace}/{pubs[0].node_name}')
            return
        raise RuntimeError(reason)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    side = parser.add_subparsers(dest='side', required=True)
    first = side.add_parser('ros1')
    first.add_argument('--state', default='/VehicleState')
    first.add_argument('--output', default='/Control')
    first.add_argument('--driver-node')
    second = side.add_parser('ros2')
    second.add_argument('--scan', default='/robot1/scan')
    second.add_argument('--cmd', default='/robot1/cav/cmd_vel')
    second.add_argument('--cmd-type', choices=['TwistStamped', 'Twist'], default='TwistStamped')
    args = parser.parse_args()
    try:
        (ros1 if args.side == 'ros1' else ros2)(args)
    except Exception as error:
        sys.exit(f'CHECK FAILED: {error}')
    print('Preview interfaces checked. Physical braking and takeover still require a vehicle test.')
