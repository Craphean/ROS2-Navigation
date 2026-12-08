"""Generate a native roslaunch graph for the selected Gazebo Classic experiment."""
import argparse
import os
import random
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile
from xml.etree.ElementTree import Element, SubElement, tostring

import yaml

from .profiles import resolve_profile
from .worlds import find_repo_root, resolve_world_file, sample_spawn_poses

ROOT = find_repo_root(Path(__file__))
PACKAGE = ROOT / 'src/hier_explore_bringup'


def flag(value):
    return str(value).lower() in ('1', 'true', 'yes', 'on')


def include(parent, path, **args):
    entry = SubElement(parent, 'include', file=str(path))
    for key, value in args.items():
        SubElement(entry, 'arg', name=key, value=str(value))
    return entry


def node(parent, pkg, executable, name, params=None, remaps=None, **attrs):
    entry = SubElement(parent, 'node', pkg=pkg, type=executable, name=name, **attrs)
    if params:
        SubElement(entry, 'rosparam').text = yaml.safe_dump(params)
    for source, target in (remaps or {}).items():
        SubElement(entry, 'remap', {'from': source, 'to': target})
    return entry


def config(name):
    return yaml.safe_load((ROOT / 'config' / (name + '.yaml')).read_text())


def fixed_tf(parent, name, position, orientation, frame, child):
    args = [*position, *orientation, frame, child]
    node(parent, 'tf2_ros', 'static_transform_publisher', name, args=' '.join(map(str, args)))


def simulation(args, temp):
    plan = resolve_profile(args.profile, args.planner, args.odom, args.se2, args.cpp_cloud)
    backend = plan['planner_backend']
    cloud = flag(args.cloud) and args.mode != 'nav'
    if args.mode == 'nav' and args.robots != 1:
        raise ValueError('Known-map navigation supports one robot per launch.')
    source_world = resolve_world_file(args.world, ROOT)
    if not source_world.is_file():
        raise FileNotFoundError(source_world)
    world = temp / 'scene.world'
    if source_world.suffix == '.xacro':
        render_xacro(source_world, world, headless=args.headless)
    else:
        world = source_world

    launch = Element('launch')
    include(launch, '$(find gazebo_ros)/launch/empty_world.launch',
            world_name=world, gui=str(not flag(args.headless)).lower(), use_sim_time='true')
    poses = sample_spawn_poses(args.world, args.robots, args.spawn_seed)
    namespaces = [f'robot{i + 1}' for i in range(args.robots)]
    noise = [float(v) for v in args.init_pose_noise.split(',')]
    if len(noise) != 3 or any(v < 0 for v in noise):
        raise ValueError('--init-pose-noise requires three nonnegative standard deviations')
    rng = random.Random(args.spawn_seed)
    initial = {ns + '_init_pose': [v + rng.gauss(0., sd) for v, sd in zip(pose.as_list(), noise)]
               for ns, pose in zip(namespaces, poses)}
    shared_map = plan['use_se2_merge'] and plan['se2_merge_params'].get('publish_per_robot_shared_map', True)

    if args.ground_truth:
        node(launch, "hier_explore_bringup", "ground_truth.py", "ground_truth", {"robots": namespaces})

    for ns, pose in zip(namespaces, poses):
        group = SubElement(launch, 'group', ns=ns)
        ekf = not plan['use_gt_odom']
        model_file = temp / f'{ns}.sdf'
        render_xacro(PACKAGE / 'launch/mobile_base.sdf.xacro', model_file,
                     robot=ns, cloud=cloud, ekf=ekf, lidar_samples=args.lidar_samples, camera=flag(args.camera))
        node(group, 'gazebo_ros', 'spawn_model', 'spawn',
             args=shlex.join(['-sdf', '-file', str(model_file), '-model', ns, '-x', str(pose.x),
                              '-y', str(pose.y), '-z', '0.008', '-Y', str(pose.yaw)]))
        fixed_tf(group, 'laser_tf', (0, 0, 0.19), (0, 0, 0), ns + '/base_footprint', ns + '/base_scan')
        fixed_tf(group, 'camera_tf', (0.12, 0, 0.21), (-1.570796, 0, -1.570796),
                 ns + '/base_footprint', ns + '/camera_optical')
        if cloud:
            fixed_tf(group, 'cloud_tf', (0, 0, 0.27), (0, 0, 0), ns + '/base_footprint', ns + '/lidar_3d')
            node(group, 'hier_explore_bringup', 'pointcloud_to_cloud2.py', 'lidar_cloud2')
        if ekf:
            params = {**config('ekf_odom'), 'odom_frame': ns + '/odom', 'world_frame': ns + '/odom',
                      'base_link_frame': ns + '/base_footprint', 'map_frame': ns + '/map'}
            node(group, 'robot_localization', 'ekf_localization_node', 'ekf', params,
                 {'odometry/filtered': 'odom'})
        else:
            node(group, 'hier_explore_bringup', 'sim_odom.py', 'sim_odom', {'spawn': pose.as_list()})
        frames = {'map_frame': ns + '/map', 'odom_frame': ns + '/odom', 'base_frame': ns + '/base_footprint'}
        if args.mode == 'nav':
            named_map = {'warehouse': 'warehouse.yaml', 'depot': 'depot.yaml'}
            map_name = named_map.get(args.world, 'tb3_map.yaml')
            map_path = Path(args.map).expanduser().resolve() if args.map else ROOT / 'maps' / map_name
            world_aligned = not args.map and args.world in named_map
            initial_x = pose.x if args.initial_x is None and world_aligned else (args.initial_x or 0.)
            initial_y = pose.y if args.initial_y is None and world_aligned else (args.initial_y or 0.)
            initial_yaw = pose.yaw if args.initial_yaw is None and world_aligned else (args.initial_yaw or 0.)
            if world_aligned:
                initial[ns + '_init_pose'] = [0., 0., 0.]
            if not map_path.is_file():
                raise FileNotFoundError(map_path)
            node(group, 'map_server', 'map_server', 'map_server', {'frame_id': ns + '/map'},
                 args=shlex.quote(str(map_path)))
            # The bundled PGM was created with the original robot1 spawn as its map origin.
            node(group, 'amcl', 'amcl', 'amcl', {
                'global_frame_id': frames['map_frame'], 'odom_frame_id': frames['odom_frame'],
                'base_frame_id': frames['base_frame'], 'use_map_topic': True,
                'initial_pose_x': initial_x, 'initial_pose_y': initial_y,
                'initial_pose_a': initial_yaw,
            })
        else:
            node(group, 'gmapping', 'slam_gmapping', 'slam_gmapping',
                 {**frames, 'maxUrange': 10.0, 'delta': 0.05, 'map_update_interval': 1.0,
                  'xmin': -8.0, 'ymin': -8.0, 'xmax': 8.0, 'ymax': 8.0})
        node(group, 'hier_explore_bringup', 'sim_velocity.py', 'velocity_gate')
        include(group, PACKAGE / 'launch/move_base.launch', robot=ns, cmd_topic='nav_cmd_vel',
                map_topic='shared_map' if shared_map and args.mode != 'nav' else 'map',
                teammates=str(bool(plan['coordinator_params'].get('teammate_deconfliction_enable'))
                              and args.mode == 'explore' and args.robots > 1).lower(),
                cloud=str(cloud).lower())
        if backend == 'legacy' and args.mode == 'explore':
            node(group, 'explore_lite', 'explore', 'explore', {
                **config('explore_params'), 'robot_base_frame': ns + '/base_footprint', 'costmap_topic': 'move_base/global_costmap/costmap',
                'costmap_updates_topic': 'move_base/global_costmap/costmap_updates',
            })
    merge = {**config('se2_map_merge_params'), **plan['se2_merge_params'], **initial,
             'robot_namespaces': namespaces, 'relay_namespaced_tf': False, 'shared_frames_prefixed': True,
             'publish_per_robot_shared_map': shared_map and args.mode != 'nav',
             'enable_online_alignment': plan['use_se2_merge'] and plan['se2_merge_params'].get('enable_online_alignment', True)}
    if args.mode == 'nav':
        merge.update(merged_map_topic='/map')
    elif not plan['use_se2_merge'] and args.robots > 1:
        merge['merged_map_topic'] = '/fixed_alignment_map'
        for ns, pose in zip(namespaces, poses):
            for key, value in zip(('x', 'y', 'yaw'), pose.as_list()):
                SubElement(launch, 'param', name=f'/{ns}/map_merge/init_pose_{key}', value=str(value))
        node(launch, 'multirobot_map_merge', 'map_merge', 'map_merge',
             {'known_init_poses': flag(args.known_initial), 'world_frame': 'world', 'merged_map_topic': '/map'})
    node(launch, 'se2_map_merge', 'se2_map_merge_node', 'se2_map_merge', merge, required='true')
    if cloud:
        if plan['use_cpp_cloud_merger']:
            node(launch, 'se2_map_merge', 'cloud_merger_node', 'cloud_merger',
                 {'robots': namespaces, 'world_frame': 'world', 'output_topic': '/points_merged'})
        else:
            node(launch, 'hier_explore_bringup', 'merge_pointclouds.py', 'merge_pointclouds',
                 {'robots': namespaces})
        node(launch, 'octomap_server', 'octomap_server_node', 'octomap_server',
             {**config('octomap_params'), 'resolution': args.voxel_resolution},
             {'cloud_in': '/octomap_cloud_input'})
    if args.mode == 'explore' and backend == 'coordinator':
        params = {**config('coordinator_params'), **plan['coordinator_params'], **initial,
                  'robot_namespaces': namespaces, 'voxel_index_resolution': args.voxel_resolution}
        if not cloud:
            params.update(use_3d_gain=False, convergence_require_3d=False)
        node(launch, 'hier_explore_core', 'coordinator_node', 'multi_robot_coordinator', params, output='screen')
    if flag(args.rviz):
        node(launch, 'rviz', 'rviz', 'rviz', args='-f world')
    meta = os.getenv('SIM_META_PATH')
    if meta:
        import json
        target = Path(meta)
        target.parent.mkdir(parents=True, exist_ok=True)
        pending = target.with_suffix('.tmp')
        pending.write_text(json.dumps({'world_name': args.world, **{ns: pose.as_list()
                                         for ns, pose in zip(namespaces, poses)}}))
        pending.replace(target)
    return launch


def render_xacro(source, target, **args):
    with target.open('w') as output:
        subprocess.run(['rosrun', 'xacro', 'xacro', str(source)] +
                       [f'{name}:={str(value).lower()}' for name, value in args.items()],
                       check=True, stdout=output)


def parser():
    env = os.environ
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--mode', choices=('slam', 'nav', 'explore'), default='explore')
    cli.add_argument('--world', default=env.get('WORLD', 'sandbox'))
    cli.add_argument('--robots', type=int, choices=range(1, 5), default=int(env.get('NUM_ROBOTS', '2')))
    cli.add_argument('--profile', default=env.get('ABLATION_PROFILE', 'full'))
    cli.add_argument('--planner', default=env.get('EXPLORATION_MODE', 'auto'))
    cli.add_argument('--odom', default=env.get('ODOM_MODE', 'gt' if flag(env.get('USE_GT_ODOM', 'false')) else 'ekf'))
    cli.add_argument('--se2', default=env.get('USE_SE2_MERGE', 'auto'))
    cli.add_argument('--cpp-cloud', default=env.get('USE_CPP_CLOUD_MERGER', 'auto'))
    cli.add_argument('--cloud', default=env.get('USE_3D', 'true'))
    cli.add_argument('--headless', default=env.get('HEADLESS', 'true'))
    cli.add_argument('--rviz', default=env.get('USE_RVIZ', 'false'))
    cli.add_argument('--known-initial', default=env.get('KNOWN_INIT_POSES', 'true'))
    cli.add_argument('--spawn-seed', type=int, default=int(env.get('SPAWN_SEED', '0')))
    cli.add_argument('--random-spawn', action='store_true', default=flag(env.get('RANDOM_SPAWN', 'false')))
    cli.add_argument('--lidar-samples', type=int, default=16)
    cli.add_argument('--camera', default='true')
    cli.add_argument('--ground-truth', action='store_true')
    cli.add_argument('--voxel-resolution', type=float, default=0.10)
    cli.add_argument('--init-pose-noise', default='0,0,0')
    cli.add_argument('--map', default='')
    cli.add_argument('--initial-x', type=float)
    cli.add_argument('--initial-y', type=float)
    cli.add_argument('--initial-yaw', type=float)
    return cli


def main():
    args = parser().parse_args()
    if args.random_spawn and not args.spawn_seed:
        args.spawn_seed = 1
    models = str(ROOT / 'models/gazebo')
    os.environ['GAZEBO_MODEL_PATH'] = os.pathsep.join(filter(None, (models, os.getenv('GAZEBO_MODEL_PATH'))))
    with tempfile.TemporaryDirectory(prefix='hier-explore-') as tmp:
        path = Path(tmp) / 'session.launch'
        path.write_bytes(tostring(simulation(args, Path(tmp)), encoding='utf-8'))
        try:
            command = ['roslaunch', str(path)]
            if flag(args.headless) and flag(args.camera) and not os.getenv('DISPLAY'):
                if not shutil.which('xvfb-run'):
                    raise RuntimeError('Headless camera requires xvfb-run (sudo apt install xvfb)')
                command = ['xvfb-run', '-a', *command]
            return subprocess.call(command)
        except KeyboardInterrupt:
            return 130


if __name__ == '__main__':
    raise SystemExit(main())
