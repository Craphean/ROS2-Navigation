#!/usr/bin/env bash
# Source this file from a Bash entrypoint.
ROS_NAV_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
ROS_NAV_SETUP="${ROS1_SETUP:-/opt/ros/noetic/setup.bash}"
if [[ ! -r "$ROS_NAV_SETUP" ]]; then
    echo "ROS Noetic setup not found: $ROS_NAV_SETUP" >&2
    return 2
fi
source "$ROS_NAV_SETUP"
if [[ "${ROS_DISTRO:-}" != noetic || "${ROS_VERSION:-}" != 1 ]]; then
    echo "This workspace requires ROS Noetic" >&2
    return 2
fi
if [[ ! -r "$ROS_NAV_ROOT/devel/setup.bash" ]]; then
    echo "Build the workspace first: cd '$ROS_NAV_ROOT' && catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3" >&2
    return 2
fi
source "$ROS_NAV_ROOT/devel/setup.bash"
