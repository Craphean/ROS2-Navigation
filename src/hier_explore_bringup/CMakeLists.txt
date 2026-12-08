cmake_minimum_required(VERSION 3.16)
project(hier_explore_bringup)
find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
catkin_install_python(PROGRAMS scripts/ground_truth.py scripts/merge_pointclouds.py scripts/pointcloud_to_cloud2.py scripts/sim_odom.py scripts/sim_velocity.py scripts/stamp_vehicle_command.py
  scripts/team_gate.py scripts/team_world.py scripts/virtual_robot.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
