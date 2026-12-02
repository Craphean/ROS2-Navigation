"""Start ROS 2 SLAM, Nav2 and the course coordinator for physical robot1."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def start(context):
    course = Path(LaunchConfiguration('course').perform(context)).resolve()
    params = Path(LaunchConfiguration('vehicle_params').perform(context)).resolve()
    coord = course / 'scripts/multi_robot_coordinator.py'
    coord_params = course / 'config/coordinator_params.yaml'
    for path in (params, coord, coord_params):
        if not path.is_file():
            raise FileNotFoundError(path)
    ros = Path(get_package_share_directory('nav2_bringup')) / 'launch/bringup_launch.py'
    bridge = Path(__file__).resolve().parents[1] / 'bridge'
    actions = [
        ExecuteProcess(cmd=['python3', str(bridge / 'ros2_nav.py'), '--ros-args',
                            '-p', 'cmd_type:=' + LaunchConfiguration('cmd_type').perform(context),
                            '-p', 'cmd_topic:=' + LaunchConfiguration('cmd_topic').perform(context),
                            '-p', 'publish_odom:=' + LaunchConfiguration('publish_odom').perform(context)],
                       output='screen'),
        ExecuteProcess(cmd=['python3', str(bridge / 'solo_world.py')], output='screen'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(ros)), launch_arguments={
            'namespace': 'robot1', 'slam': 'True', 'use_sim_time': 'False',
            'use_keepout_zones': 'False', 'use_speed_zones': 'False',
            'params_file': str(params), 'autostart': 'True'}.items()),
        ExecuteProcess(cmd=['python3', str(coord), '--ros-args', '--params-file', str(coord_params),
                            '-p', 'use_sim_time:=false', '-p', "robot_namespaces:=['robot1']",
                            '-p', 'robot1_init_pose:=[0.0,0.0,0.0]',
                            '-p', 'backup_recovery_enable:=false', '-p', 'use_3d_gain:=' +
                            LaunchConfiguration('use_3d_gain').perform(context)], output='screen',
                       condition=IfCondition(LaunchConfiguration('explore'))),
    ]
    if IfCondition(LaunchConfiguration('use_3d_gain')).evaluate(context):
        # Feed native sensor-frame points, so ray casting starts at the laser.
        # In solo mode the coordinate values of local map and world coincide.
        actions.append(ExecuteProcess(cmd=[
            'ros2', 'run', 'octomap_server', 'octomap_server_node', '--ros-args',
            '--params-file', str(course / 'config/octomap_params.yaml'),
            '-p', 'use_sim_time:=false', '-p', 'frame_id:=map',
            '-p', 'sensor_model.max_range:=' + LaunchConfiguration('cloud_range').perform(context),
            '-r', 'cloud_in:=/robot1/points', '-r', '/tf:=/robot1/tf',
            '-r', '/tf_static:=/robot1/tf_static'], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('course'), DeclareLaunchArgument('vehicle_params'),
        DeclareLaunchArgument('explore', default_value='false'),
        DeclareLaunchArgument('cmd_type', default_value='TwistStamped'),
        DeclareLaunchArgument('cmd_topic', default_value='cav/cmd_vel'),
        DeclareLaunchArgument('publish_odom', default_value='true'),
        DeclareLaunchArgument('use_3d_gain', default_value='false'),
        DeclareLaunchArgument('cloud_range', default_value='12.0'),
        OpaqueFunction(function=start),
    ])
