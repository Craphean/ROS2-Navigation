"""Generate a real-vehicle Nav2 parameter file from the course repository."""
import argparse
import json
import math
from pathlib import Path

import yaml


def configure(config, wheelbase, max_angle, speed, front, rear, half_width, stop_margin=0., cmd_type='TwistStamped'):
    if not all(math.isfinite(x) and x > 0 for x in (wheelbase, max_angle, speed, front, rear, half_width)):
        raise ValueError('All dimensions and limits must be positive and finite')
    if max_angle >= math.pi/2 or front < wheelbase:
        raise ValueError('Expected front distance from rear axle >= wheelbase and angle < pi/2')
    if not math.isfinite(stop_margin) or stop_margin < 0:
        raise ValueError('Stop margin must be finite and non-negative')
    if cmd_type not in ('TwistStamped', 'Twist'):
        raise ValueError('Unsupported velocity message type')
    for node in ('controller_server', 'behavior_server', 'velocity_smoother', 'collision_monitor', 'docking_server'):
        if node in config:
            config[node]['ros__parameters']['enable_stamped_cmd_vel'] = cmd_type == 'TwistStamped'
    radius = wheelbase / math.tan(max_angle)
    footprint = json.dumps([[front, half_width], [front, -half_width],
                            [-rear, -half_width], [-rear, half_width]])
    ctrl = config['controller_server']['ros__parameters']['FollowPath']
    ctrl.update(motion_model='ackermann', ackermann={
        'plugin': 'mppi::AckermannMotionModel', 'min_turning_r': radius},
        vx_max=speed, vx_min=0., vy_max=0., wz_max=speed/radius)
    ctrl['TrajectoryValidator']['consider_footprint'] = True
    ctrl['CostCritic']['consider_footprint'] = True
    config['planner_server']['ros__parameters']['GridBased'] = {
        'plugin': 'nav2_smac_planner::SmacPlannerHybrid', 'motion_model_for_search': 'DUBIN',
        'minimum_turning_radius': radius, 'allow_unknown': True}
    for name in ('local_costmap', 'global_costmap'):
        cm = config[name][name]['ros__parameters']
        cm.pop('robot_radius', None)
        cm['footprint'] = footprint
        cm['robot_base_frame'] = 'base_footprint'
    local = config['local_costmap']['local_costmap']['ros__parameters']
    local['width'] = local['height'] = max(local['width'], local['height'],
                                          math.ceil(2 * (max(front, rear, half_width) + radius + 1)))
    # First hardware run requires only LaserScan. 3D mapping is a separate consumer.
    local['voxel_layer']['observation_sources'] = 'scan'
    global_map = config['global_costmap']['global_costmap']['ros__parameters']
    global_map['static_layer']['map_topic'] = 'map'
    if 'points_layer' in global_map['plugins']:
        global_map['plugins'].remove('points_layer')
    smoother = config['velocity_smoother']['ros__parameters']
    smoother.update(max_velocity=[speed, 0., speed/radius], min_velocity=[0., 0., -speed/radius],
                    scale_velocities=True, velocity_timeout=0.2)
    collision = config['collision_monitor']['ros__parameters']
    collision['cmd_vel_out_topic'] = 'cav/cmd_vel'
    # Extend all sides to cover turning sweeps. Keep the approach footprint physical.
    stop = collision['FootprintStop']
    stop.pop('polygon_sub_topic', None)
    stop['points'] = json.dumps([
        [front + stop_margin, half_width + stop_margin], [front + stop_margin, -half_width - stop_margin],
        [-rear - stop_margin, -half_width - stop_margin], [-rear - stop_margin, half_width + stop_margin]])

    collision['FootprintApproach']['points'] = footprint
    config['behavior_server']['ros__parameters']['behavior_plugins'] = ['wait']
    bt = config['bt_navigator']['ros__parameters']
    bt.update(robot_base_frame='base_footprint',
              default_nav_to_pose_bt_xml=str(Path(__file__).with_name('to_pose.xml').resolve()),
              default_nav_through_poses_bt_xml=str(Path(__file__).with_name('through_poses.xml').resolve()))
    return config


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('base', type=Path)
    p.add_argument('output', type=Path)
    for arg in ('wheelbase', 'max-angle', 'speed', 'front', 'rear', 'half-width'):
        p.add_argument('--' + arg, type=float, required=True)
    p.add_argument('--stop-margin', type=float, required=True,
                   help='Positive extra clearance (m) covering measured stopping distance, latency and margin')
    p.add_argument('--cmd-type', choices=['TwistStamped', 'Twist'], default='TwistStamped')
    a = p.parse_args()
    if not math.isfinite(a.stop_margin) or a.stop_margin <= 0:
        p.error('--stop-margin requires a positive measured allowance in metres')
    cfg = configure(yaml.safe_load(a.base.read_text()), a.wheelbase, a.max_angle, a.speed,
                    a.front, a.rear, a.half_width, a.stop_margin, a.cmd_type)
    if a.base.resolve() == a.output.resolve():
        p.error('Choose a separate hardware output file')
    a.output.write_text(yaml.safe_dump(cfg, sort_keys=False))
