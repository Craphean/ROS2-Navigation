#!/usr/bin/env python3
"""Read-only field checks. Use the shared Noetic master."""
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


def navigation(args):
    import rospy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener

    rospy.init_node('cav_navigation_preflight', anonymous=True)
    if rospy.get_param('/use_sim_time', False):
        raise ValueError('Hardware requires Unix time')
    buf = Buffer()
    listener = TransformListener(buf)
    for topic, cls, limit in [(args.scan, LaserScan, 1.), ('/robot1/odom', Odometry, .25)]:
        last = rospy.Time(0)
        for _ in range(3):
            msg = rospy.wait_for_message(topic, cls, timeout=4.)
            if last >= msg.header.stamp or not 0 <= (rospy.Time.now() - msg.header.stamp).to_sec() <= limit:
                raise ValueError(f'{topic} is stale or non-increasing')
            last = msg.header.stamp
        if cls is LaserScan:
            if not msg.ranges or not buf.can_transform('robot1/base_footprint', msg.header.frame_id,
                                                        last, rospy.Duration(1.)):
                raise ValueError('Missing laser transform at scan acquisition time')
        elif (msg.header.frame_id, msg.child_frame_id) != ('robot1/odom', 'robot1/base_footprint'):
            raise ValueError('Unexpected odometry frames')
    if not buf.can_transform('robot1/map', 'robot1/base_footprint', rospy.Time(0), rospy.Duration(3.)):
        raise ValueError('Missing robot1/map to robot1/base_footprint transform')
    code, reason, graph = rospy.get_master().getSystemState()
    if code != 1:
        raise RuntimeError(reason)
    pubs, subs, _ = map(dict, graph)
    if len(pubs.get(args.cmd, [])) != 1 or not subs.get(args.cmd):
        raise ValueError('Expected one gated command publisher and a vehicle bridge subscriber')
    rospy.wait_for_message(args.cmd, TwistStamped, timeout=4.)
    print('Fresh odometry, scan, TF and gated navigation command verified')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    side = parser.add_subparsers(dest='side', required=True)
    first = side.add_parser('ros1')
    first.add_argument('--state', default='/VehicleState')
    first.add_argument('--output', default='/Control')
    first.add_argument('--driver-node')
    second = side.add_parser('nav')
    second.add_argument('--scan', default='/robot1/scan')
    second.add_argument('--cmd', default='/robot1/cav/cmd_vel')
    args = parser.parse_args()
    try:
        (ros1 if args.side == 'ros1' else navigation)(args)
    except Exception as error:
        sys.exit(f'CHECK FAILED: {error}')
    print('Preview interfaces checked. Physical braking and takeover still require a vehicle test.')
