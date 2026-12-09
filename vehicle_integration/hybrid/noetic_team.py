#!/usr/bin/env python3
"""Launch a pair of Ackermann robots natively on the same ROS Noetic master."""
import argparse
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
from xml.etree.ElementTree import Element, SubElement, tostring

import yaml

from hier_explore_bringup.simulation import PACKAGE, ROOT, config, include, node
from site_keepout import read_policy, write_mask
from sim_core import Scene

HERE = Path(__file__).resolve().parent


def vehicle_profile(dimensions, keepout, short_trial=False):
    front, rear, half_width = (dimensions[k] for k in ('front', 'rear', 'half_width'))
    footprint = [[front, half_width], [-rear, half_width], [-rear, -half_width], [front, -half_width]]
    # Leave margin below drive_gate's independent 0.22 rad trial cutoff.
    # Other modes still plan with the vehicle's configured steering limit.
    steering = min(dimensions['max_angle'], .18) if short_trial else dimensions['max_angle']
    radius = dimensions['wheelbase'] / math.tan(steering)
    costmap = {'footprint': footprint, 'footprint_padding': dimensions['stop_margin']}
    local = {**costmap, 'width': 9., 'height': 9.}
    if keepout:
        local['plugins'] = [
            {'name': 'site', 'type': 'costmap_2d::StaticLayer'},
            {'name': 'obstacles', 'type': 'costmap_2d::ObstacleLayer'},
            {'name': 'inflation', 'type': 'costmap_2d::InflationLayer'},
        ]
        local['site'] = {'map_topic': 'navigation_map', 'track_unknown_space': True}
    return {
        'global_costmap': costmap, 'local_costmap': local,
        'base_local_planner': 'teb_local_planner/TebLocalPlannerROS',
        'TebLocalPlannerROS': {
            'max_vel_x': dimensions['max_speed'], 'max_vel_x_backwards': .01,
            'penalty_epsilon': .005,
            # The Noetic build can stall initializing alternative paths on a
            # live costmap. Optimize the global path with a single TEB instead.
            'enable_homotopy_class_planning': False,
            'max_vel_theta': min(.7, dimensions['max_speed'] / radius),
            'acc_lim_x': .35, 'acc_lim_theta': .4, 'min_turning_radius': radius,
            'wheelbase': dimensions['wheelbase'], 'cmd_angle_instead_rotvel': False,
            'allow_init_with_backwards_motion': False, 'xy_goal_tolerance': .3,
            'yaw_goal_tolerance': .45, 'min_obstacle_dist': dimensions['stop_margin'],
            'footprint_model': {'type': 'polygon', 'vertices': footprint},
        },
    }


def geometry(live):
    defaults = {'wheelbase': 1., 'max_angle': .4, 'max_speed': .4,
                'front': 1.25, 'rear': .35, 'half_width': .4, 'stop_margin': .1}
    if live:
        defaults.update({name: float(os.environ['SPEED' if name == 'max_speed' else name.upper()])
                         for name in defaults})
    if (not all(math.isfinite(v) and v > 0 for v in defaults.values())
            or defaults['max_angle'] >= math.pi / 2 or defaults['wheelbase'] > defaults['front']):
        raise ValueError('Invalid measured Ackermann geometry')
    return defaults


def graph(args, runtime):
    scene = args.scene.resolve(strict=True) if args.scene else None
    team = args.mode != 'single'
    live = args.mode != 'simulation'
    if team and scene is None:
        raise ValueError('A site scene JSON is required')
    robots = ('robot1', 'robot2') if team else ('robot1',)
    data = json.loads(scene.read_text()) if scene else {}
    if team:
        for robot in robots:
            Scene.read(str(scene), robot)
    bag_scene = data.get('model') == 'bag_observation_2d'
    # A reconstruction from sensor data is the virtual world's geometry,
    # not a surveyed restriction on either robot's navigation.
    site = None if bag_scene else args.site_reference
    if data.get('model') == 'reviewed_site_2d' and not site:
        raise ValueError('Reviewed site requires the matching SITE_REFERENCE')
    if site and args.cloud:
        raise ValueError('The reviewed site uses 2D scan simulation')
    site_data = read_policy(site.resolve(), data, 'reviewed') if site else None
    expected = {}

    launch = Element('launch')
    dimensions = geometry(live)
    lidar_offset = ({'lidar_x': float(os.environ.get('LIDAR_X', '0')),
                     'lidar_y': float(os.environ.get('LIDAR_Y', '0'))} if live else {})
    for ns in robots:
        group = SubElement(launch, 'group', ns=ns)
        virtual = not live or ns == 'robot2'
        if virtual:
            node(group, 'hier_explore_bringup', 'virtual_robot.py', 'virtual_vehicle',
                 {**dimensions, **lidar_offset, 'scene': str(scene), 'scan_range': args.scan_range,
                  'enable_3d': args.cloud}, required='true')
        # In a bag scene each planner uses its own live SLAM map. The merged
        # map still serves team coordination, without giving the real robot
        # traversability evidence synthesized by its virtual teammate.
        maps = 'navigation_map' if site or bag_scene else ('shared_map' if team else 'map')
        vehicle_config = runtime / (ns + '_vehicle.yaml')
        vehicle_config.write_text(yaml.safe_dump(vehicle_profile(
            dimensions, bool(site), short_trial=os.getenv('CAV_FIELD_TRIAL') == '1')))
        if site:
            mask, expected[ns] = write_mask(runtime, ns, site_data, data[ns], dimensions, .05)
            expected[ns]['frame_id'] = ns + '/map'
            node(group, 'map_server', 'map_server', 'keepout_map', {'frame_id': ns + '/map'},
                 {'map': 'keepout_filter_mask', 'map_metadata': 'keepout_metadata',
                  'static_map': 'keepout_static_map'}, args=shlex.quote(str(mask)))
        node(group, 'gmapping', 'slam_gmapping', 'slam_gmapping',
             {'map_frame': ns + '/map', 'base_frame': ns + '/base_footprint',
              'odom_frame': ns + '/odom', 'map_update_interval': 1.,
              # Process a scan before the team freshness check's 0.6 m limit.
              'linearUpdate': .3, 'angularUpdate': .2, 'temporalUpdate': 2.,
              'maxUrange': min(args.scan_range - .5, 10.), 'delta': .05,
              'xmin': -8., 'ymin': -8., 'xmax': 8., 'ymax': 8.})
        include(group, PACKAGE / 'launch/move_base.launch', robot=ns, map_topic=maps,
                cmd_topic='cav/nav_cmd_vel', vehicle_config=vehicle_config, recovery='false')
    if not team:
        node(launch, 'hier_explore_bringup', 'stamp_vehicle_command.py', 'cav_cmd_stamp',
             {'approach_clearance': dimensions['stop_margin'] + dimensions['front']},
             required='true')
        return launch
    initial = {ns + '_init_pose': [float(v) for v in data[ns]] for ns in robots}
    node(launch, 'se2_map_merge', 'se2_map_merge_node', 'se2_map_merge', {
        **config('se2_map_merge_params'), **initial, 'robot_namespaces': list(robots),
        'shared_frames_prefixed': True, 'publish_per_robot_shared_map': True,
        'relay_namespaced_tf': False, 'enable_online_alignment': not (site or bag_scene),
    }, required='true')
    if args.cloud and not live:
        node(launch, 'hier_explore_bringup', 'team_world.py', 'team_cloud',
             {'scene': str(scene), 'relay_points': True, 'cloud_only': True})
        node(launch, 'octomap_server', 'octomap_server_node', 'team_octomap',
             config('octomap_params'), {'cloud_in': '/team/points'})
    mask_contract = ''
    if expected:
        target = runtime / 'site_masks.json'
        target.write_text(json.dumps({'policy': 'reviewed', 'masks': expected}))
        mask_contract = str(target)
    node(launch, 'hier_explore_bringup', 'team_gate.py', 'team_gate', {
        'course': str(ROOT), 'scene': str(scene), 'site_masks': mask_contract,
        'observed_body': [dimensions[k] for k in ('front', 'rear', 'half_width')] if bag_scene else [],
        'coordinator_launch': str(runtime / 'coordinator.launch'), 'require_cav': live,
        'use_3d_gain': args.cloud, 'explore': not args.manual,
        'approach_clearance': dimensions['stop_margin'] + dimensions['front'],
    }, required='true', output='screen')
    return launch


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--mode', choices=('simulation', 'hybrid', 'single'), default='simulation')
    cli.add_argument('--scene', type=Path)
    cli.add_argument('--site-reference', type=Path)
    cli.add_argument('--scan-range', type=float, default=12.)
    cli.add_argument('--manual', action='store_true')
    cli.add_argument('--cloud', action='store_true')
    cli.add_argument('--check-launch', action='store_true',
                     help='Generate the launch graph and list its nodes without starting them')
    args = cli.parse_args()
    if not math.isfinite(args.scan_range) or not .5 < args.scan_range:
        cli.error('--scan-range must exceed 0.5 m')
    if args.cloud and args.mode != 'simulation':
        cli.error('--cloud requires two virtual robots')
    if not args.check_launch:
        import rospy
        if rospy.get_param('/use_sim_time', False):
            cli.error('This ROS master uses simulation time. Start a wall-clock ROS master for the CAV stack.')
    if args.mode == 'simulation' and args.scene is None:
        args.scene = HERE / 'example_scene.json'
    with tempfile.TemporaryDirectory(prefix='cav-noetic-') as directory:
        runtime = Path(directory)
        launch = runtime / 'team.launch'
        launch.write_bytes(tostring(graph(args, runtime), encoding='utf-8'))
        try:
            if args.check_launch:
                return subprocess.call(['roslaunch', '--nodes', str(launch)])
            return subprocess.call(['roslaunch', str(launch)])
        except KeyboardInterrupt:
            return 130


if __name__ == '__main__':
    raise SystemExit(main())
