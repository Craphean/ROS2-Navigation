"""Launch both realtime navigation stacks, fusion, the gated coordinator and vehicle edges."""
import atexit
import json
import math
from pathlib import Path
import sys
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from nav_profiles import make_profile
sys.path.insert(0, str(HERE.parent / 'nav2'))
from configure import configure


def boolean(value):
    if value.lower() not in ('true', 'false'):
        raise ValueError('Expected true or false, got ' + value)
    return value.lower() == 'true'


def process(cmd, label):
    # If an edge, merger, or supervisor exits, stop both navigation stacks. The
    # separate ROS 1 controller's wall-time watchdog handles loss of its edge.
    return ExecuteProcess(cmd=cmd, name=label, output='screen', on_exit=[
        EmitEvent(event=Shutdown(reason=f'{label} exited'))])


def python_node(script, params, namespace=None):
    cmd = [sys.executable, str(script), '--ros-args', '-p', 'use_sim_time:=false']
    if namespace:
        cmd += ['-r', '__ns:=/' + namespace]
    for key, value in params.items():
        cmd += ['-p', key + ':=' + json.dumps(value, ensure_ascii=False, allow_nan=False)]
    label = (namespace + '_' if namespace else '') + Path(script).stem
    return process(cmd, label)


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    if mode not in ('simulation', 'hybrid'):
        raise ValueError('mode must be simulation or hybrid')
    explore = boolean(arg('explore'))
    points = boolean(arg('use_3d_gain'))
    course = Path(arg('course')).expanduser().resolve()
    scene = Path(arg('scene')).expanduser().resolve()
    if mode == 'hybrid' and not arg('vehicle_params'):
        raise ValueError('For hybrid mode pass vehicle_params from nav2/configure.py with measured geometry')
    generated = tempfile.TemporaryDirectory(prefix='cav_dual_nav_')
    atexit.register(generated.cleanup)
    if arg('vehicle_params'):
        params = Path(arg('vehicle_params')).expanduser().resolve()
    else:
        base = yaml.safe_load((course / 'config/nav2_multirobot_slam_params.yaml').read_text())
        example = configure(base, wheelbase=1., max_angle=.40, speed=.40,
                            front=1.25, rear=.35, half_width=.40)
        params = Path(generated.name) / 'example.yaml'
        params.write_text(yaml.safe_dump(example, sort_keys=False))
    b_params = Path(arg('robot2_params')).expanduser().resolve() if arg('robot2_params') else params
    for path in [scene, params, b_params, course / 'scripts/multi_robot_coordinator.py',
                 course / 'config/coordinator_params.yaml']:
        if not path.is_file():
            raise FileNotFoundError(path)
    if points and not (course / 'config/octomap_params.yaml').is_file():
        raise FileNotFoundError(course / 'config/octomap_params.yaml')
    scan_range = float(arg('scan_range'))
    if not math.isfinite(scan_range) or scan_range <= 0.15:
        raise ValueError('scan_range must exceed the virtual lidar minimum range')
    ros = Path(get_package_share_directory('nav2_bringup')) / 'launch/bringup_launch.py'
    actions = []
    site = arg('site_reference')
    policy = arg('site_keepout_policy')
    site_params = {}
    site_scene = json.loads(scene.read_text())
    if site_scene.get('model') == 'bag_observation_2d':
        site = site or str(scene.parent)
        policy = 'bag_observed_floor'
    if mode == 'hybrid' and site_scene.get('model') == 'reviewed_site_2d' and not site:
        raise ValueError('Pass site_reference from the reviewed field scene to enable vehicle keepout zones')
    merger = ['ros2', 'run', 'se2_map_merge', 'se2_map_merge_node', '--ros-args',
              '--params-file', str(course / 'config/se2_map_merge_params.yaml'),
              '-p', 'use_sim_time:=false', '-p', 'publish_per_robot_shared_map:=true']
    if site:
        # Keep both local mask frames registered to the recorded site.
        merger += ['-p', 'enable_online_alignment:=false']
    for robot in ('robot1', 'robot2'):
        merger += ['-p', robot + '_init_pose:=' + json.dumps([float(v) for v in site_scene[robot]])]
    actions.append(process(merger, 'se2_map_merge'))
    if points:
        actions.append(python_node(HERE / 'team_world.py', {
            'scene': str(scene), 'relay_points': True, 'cloud_only': True}))
    if site:
        from site_keepout import read_policy, write_mask
        site_data = read_policy(Path(site).expanduser().resolve(), site_scene, policy)
        expected = {}
    for robot, base_params in [('robot1', params), ('robot2', b_params)]:
        output = Path(generated.name) / (robot + '.yaml')
        dims = make_profile(base_params, output, robot, use_keepout=bool(site),
                            use_points=points, use_teammates=mode == 'simulation' and site_scene['robot1'] != site_scene['robot2'])
        mask_args = {'use_keepout_zones': 'False'}
        if site:
            mask_file, expected[robot] = write_mask(Path(generated.name), robot, site_data,
                site_scene[robot], dims, dims.pop('keepout_resolution'))
            mask_args = {'use_keepout_zones':'True', 'keepout_mask':str(mask_file)}
        if robot == 'robot1' and mode == 'hybrid':
            if boolean(arg('projected_scan')):
                actions.append(python_node(HERE.parent / 'bridge/ros2_scan.py', {}))
            actions.append(python_node(HERE.parent / 'bridge/ros2_nav.py', {
                'publish_odom': boolean(arg('publish_odom'))}))
        else:
            wheelbase = float(arg(robot + '_wheelbase'))
            if not math.isfinite(wheelbase) or not 0 < wheelbase <= dims['front']:
                raise ValueError(f'{robot}_wheelbase must fit the vehicle footprint')
            max_angle = math.atan(wheelbase / dims.pop('turn_radius'))
            actions.append(python_node(HERE / 'virtual_robot.py', {
                **dims, 'wheelbase': wheelbase, 'max_angle': max_angle, 'scene': str(scene),
                'enable_3d': points, 'scan_range': scan_range}, robot))
        bringup = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(ros)), launch_arguments={
            'namespace': robot, 'params_file': str(output), 'use_sim_time': 'False',
            'use_speed_zones': 'False', **mask_args,
            'slam': 'True', 'autostart': 'True'}.items())
        actions.append(GroupAction(actions=[bringup], scoped=True))
    if points:
        get_package_share_directory('octomap_server')
        actions.append(process([
            'ros2', 'run', 'octomap_server', 'octomap_server_node', '--ros-args',
            '--params-file', str(course / 'config/octomap_params.yaml'),
            '-p', 'frame_id:=world', '-p', 'use_sim_time:=false',
            '-p', 'filter_ground_plane:=false', '-p', 'sensor_model.max_range:=' + str(scan_range),
            '-r', 'cloud_in:=/team/points'], 'team_octomap'))
    if site:
        expectation_file = Path(generated.name)/'site_masks.json'
        expectation_file.write_text(json.dumps({'policy':policy,'masks':expected}))
        site_params['site_masks'] = str(expectation_file)
    actions.append(python_node(HERE / 'team_gate.py', {**site_params,
        'course': str(course), 'scene': str(scene), 'explore': explore, 'use_3d_gain': points, 'require_cav': mode == 'hybrid'}))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('course', default_value=str(HERE.parent / 'course'), description='Root of the course ROS2-Navigation checkout'),
        DeclareLaunchArgument('vehicle_params', default_value='', description='Output of nav2/configure.py for robot1'),
        DeclareLaunchArgument('robot2_params', default_value='',
                              description='Optional separate hardware profile for virtual B'),
        DeclareLaunchArgument('scene', default_value=str(HERE / 'example_scene.json')),
        DeclareLaunchArgument('site_reference', default_value='',
                              description='Optional field-reviewed finalize_site.py output for both Nav2 costmaps'),
        DeclareLaunchArgument('site_keepout_policy', default_value='reviewed',
                              description='reviewed uses only surveyed zones; known_floor also restricts to evidenced floor'),
        DeclareLaunchArgument('mode', default_value='simulation',
                              description='simulation: two virtual robots; hybrid: A physical, B virtual'),
        DeclareLaunchArgument('robot1_wheelbase', default_value='1.0',
                              description='Axle spacing used only when A is virtual (m)'),
        DeclareLaunchArgument('robot2_wheelbase', default_value='1.0'),
        DeclareLaunchArgument('projected_scan', default_value='false'),
        DeclareLaunchArgument('publish_odom', default_value='true',
                              description='Use ROS 1 VehicleState as the physical A odometry source'),
        DeclareLaunchArgument('use_3d_gain', default_value='false'),
        DeclareLaunchArgument('scan_range', default_value='12.0'),
        DeclareLaunchArgument('explore', default_value='true'),
        OpaqueFunction(function=start)])
