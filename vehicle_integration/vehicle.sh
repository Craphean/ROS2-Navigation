#!/usr/bin/env bash
set -eu
kit="$(cd -- "$(dirname -- "$0")" && pwd)"
action="${1:-help}"
if [[ "$action" == help || "$action" == --help ]]; then
    echo "Usage: $0 {build|preview|path|nav|check-ros1|check-ros2|drive} [vehicle.env]"
    echo "Source the matching ROS environment in each terminal. drive starts disarmed."
    exit 0
fi
case "$action" in
    build|preview|path|check-ros1|drive) want=1 ;;
    nav|check-ros2) want=2 ;;
    *) echo "Unknown command: $action" >&2; exit 2 ;;
esac
[[ "${ROS_VERSION:-}" == "$want" ]] || { echo "Source ROS $want in this terminal first" >&2; exit 2; }
if [[ "$action" == build ]]; then
    cd "$kit/ros1_ws"
    exec catkin_make
fi
settings="${2:-$kit/vehicle.env}"
[[ -r "$settings" ]] || { echo "Copy vehicle.env.example to vehicle.env and fill in the field values" >&2; exit 2; }
source "$settings"
state="${STATE_TOPIC:-/VehicleState}"
output="${CONTROL_TOPIC:-/Control}"
cmd="${CMD_TOPIC:-/robot1/cav/cmd_vel}"
type="${CMD_TYPE:-TwistStamped}"
if [[ "$want" == 1 ]]; then
    [[ -r "$kit/ros1_ws/devel/setup.bash" ]] || { echo "Build the ROS 1 workspace first" >&2; exit 2; }
    set +u
    source "$kit/ros1_ws/devel/setup.bash"
    set -u
fi
case "$action" in
    preview|path|drive)
        args=("state_topic:=$state" "max_speed:=${SPEED:?}" "max_angle:=${MAX_ANGLE:?}"
              "ref_x:=${REF_X:?}" "ref_y:=${REF_Y:?}")
        if [[ "$action" == path ]]; then
            args+=("path_only:=true")
        elif [[ "$action" == drive ]]; then
            [[ "$output" != /robot1/cav/control_preview ]] || { echo "Set the actual chassis command topic" >&2; exit 2; }
            args+=("control_topic:=$output" "driver_node:=${DRIVER_NODE:?}")
        fi
        exec roslaunch cav_control nav2_vehicle.launch "${args[@]}" ;;
    nav)
        course="${COURSE_REPO:-$kit/course}"
        params="${VEHICLE_PARAMS_OUT:-$HOME/cav-vehicle.yaml}"
        [[ "$cmd" == /robot1/cav/cmd_vel || "$cmd" == cav/cmd_vel ]] || {
            echo "The bundled Nav2 publishes /robot1/cav/cmd_vel. For an existing stack see 首次上车.md." >&2; exit 2; }
        python3 "$kit/nav2/configure.py" "$course/config/nav2_multirobot_slam_params.yaml" "$params" \
            --wheelbase "${WHEELBASE:?}" --max-angle "${MAX_ANGLE:?}" --speed "${SPEED:?}" \
            --front "${FRONT:?}" --rear "${REAR:?}" --half-width "${HALF_WIDTH:?}" --stop-margin "${STOP_MARGIN:?}" --cmd-type "$type"
        exec ros2 launch "$kit/nav2/single_vehicle.launch.py" "course:=$course" "vehicle_params:=$params" \
            "cmd_type:=$type" "cmd_topic:=$cmd" explore:=false ;;
    check-ros1)
        exec python3 "$kit/preflight.py" ros1 --state "$state" --output "$output" --driver-node "${DRIVER_NODE:?}" ;;
    check-ros2)
        exec python3 "$kit/preflight.py" ros2 --cmd "$cmd" --cmd-type "$type" ;;
esac
