#!/usr/bin/env bash
# Internal worker. Each ROS distribution gets its own shell and Python environment.
set -e
cd "$KIT"
case "$1" in
  inputs|edge|controller)
    source "${ROS1_SETUP:-/opt/ros/noetic/setup.bash}"
    car_setup="${CAR_SETUP:-$HOME/catkin_ws/devel/setup.bash}"
    if [[ -f "$car_setup" ]]; then source "$car_setup"; fi
    if ! python3 -c 'from cav_msgs.msg import VehicleState, Point, PlanedPath' 2>/dev/null; then
      if [[ -f ros1_ws/devel/setup.bash ]]; then source ros1_ws/devel/setup.bash; fi
    fi
    if ! python3 -c 'from cav_msgs.msg import VehicleState, Point, PlanedPath' 2>/dev/null; then
      msg_ws="$HOME/.cache/cav-hybrid-msgs"
      mkdir -p "$msg_ws/src"
      if [[ ! -e "$msg_ws/src/cav_msgs" ]]; then ln -sfn "$KIT/ros1_ws/src/cav_msgs" "$msg_ws/src/cav_msgs"; fi
      catkin_make -C "$msg_ws"
      source "$msg_ws/devel/setup.bash"
    fi
    if [[ "${CAV_HYBRID_AUTO:-}" == 1 ]]; then
      if [[ "$1" == inputs ]]; then catkin_make -C "$KIT/ros1_ws" -DCATKIN_ENABLE_TESTING=OFF; fi
      source "$KIT/ros1_ws/devel/setup.bash"
      [[ "$(realpath "$(rospack find cav_control)")" == "$(realpath "$KIT/ros1_ws/src/cav_control")" ]] || {
        echo 'ROS 1 当前加载的控制器与本实验包不一致' >&2; exit 2; }

    fi
    if [[ "$1" == controller ]]; then
      exec roslaunch cav_control nav2_vehicle.launch vehicle_bridge:=false \
        "control_topic:=$CONTROL_TOPIC" "driver_node:=$DRIVER_NODE" "state_topic:=$STATE_TOPIC" \
        "max_speed:=$SPEED" "max_angle:=$MAX_ANGLE"
    fi
    if [[ "$1" == inputs ]]; then exec python3 bridge/check_hybrid_inputs.py; fi
    exec python3 bridge/ros1_hybrid.py "/VehicleState:=$STATE_TOPIC" "/robot1/cav/PlanedPath:=$PATH_OUTPUT" \
      "_max_speed:=$SPEED" "_max_angle:=$MAX_ANGLE" "_ref_x:=$REF_X" "_ref_y:=$REF_Y" ;;
  team)
    source "${ROS2_SETUP:-/opt/ros/lyrical/setup.bash}"
    source "$KIT/hybrid/mine_setup.bash"
    python3 nav2/configure.py course/config/nav2_multirobot_slam_params.yaml "$CAV_LINK_DIR/nav.yaml" \
      --wheelbase "$WHEELBASE" --max-angle "$MAX_ANGLE" --speed "$SPEED" --front "$FRONT" \
      --rear "$REAR" --half-width "$HALF_WIDTH" --stop-margin "$STOP_MARGIN"
    exec ros2 launch "$KIT/hybrid/hybrid.launch.py" mode:=hybrid explore:=true projected_scan:=true \
      vehicle_params:="$CAV_LINK_DIR/nav.yaml" scene:="$SCENE" site_reference:="${SITE_REFERENCE:-}" \
      robot2_wheelbase:="$WHEELBASE" scan_range:="$SCAN_RANGE" use_3d_gain:=false ;;
  *) exit 2 ;;
esac
