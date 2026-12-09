cmake_minimum_required(VERSION 3.16)
project(hier_explore_bringup)
find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
# Noetic can copy relative symlinks into its install staging directory and
# then fail to rewrite their shebangs. Pass the resolved files to catkin.
set(node_scripts
  scripts/ground_truth.py
  scripts/merge_pointclouds.py
  scripts/pointcloud_to_cloud2.py
  scripts/sim_odom.py
  scripts/sim_velocity.py
  scripts/stamp_vehicle_command.py
  scripts/team_gate.py
  scripts/team_world.py
  scripts/virtual_robot.py)
set(node_sources)
foreach(node_script IN LISTS node_scripts)
  get_filename_component(node_source "${node_script}" REALPATH)
  list(APPEND node_sources "${node_source}")
endforeach()
catkin_install_python(PROGRAMS ${node_sources}
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
