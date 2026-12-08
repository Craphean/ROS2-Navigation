#!/usr/bin/env bash
set -eo pipefail
kit="$(cd -- "$(dirname -- "$0")" && pwd)"
action="${1:-help}"
case "$action" in
    -h|--help|help)
        echo "Usage: $0 {build|preview|path|nav|check-ros1|check-nav|drive} [vehicle.env]"
        exit 0 ;;
esac
source "$kit/../scripts/noetic_env.sh"
if [[ "$action" == build ]]; then
    cd "$kit/ros1_ws"
    exec catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3
fi
settings="${2:-$kit/vehicle.env}"
[[ -r "$settings" ]] || { echo "Copy vehicle.env.example and fill in the measured values" >&2; exit 2; }
set -a
source "$settings"
set +a
[[ -r "$kit/ros1_ws/devel/setup.bash" ]] || { echo "Run ./vehicle.sh build first" >&2; exit 2; }
source "$kit/ros1_ws/devel/setup.bash" --extend
state="${STATE_TOPIC:-/VehicleState}"
output="${CONTROL_TOPIC:-/Control}"
case "$action" in
    preview|path|drive)
        args=("state_topic:=$state" "max_speed:=${SPEED:?}" "max_angle:=${MAX_ANGLE:?}"
              "ref_x:=${REF_X:?}" "ref_y:=${REF_Y:?}" "publish_odom:=true")
        if [[ "$action" == path ]]; then
            args+=("path_only:=true")
        elif [[ "$action" == drive ]]; then
            [[ "$output" != /robot1/cav/control_preview ]] || { echo "Set the actual chassis command topic" >&2; exit 2; }
            args+=("control_topic:=$output" "driver_node:=${DRIVER_NODE:?}")
        fi
        exec roslaunch cav_control vehicle.launch "${args[@]}" ;;
    nav)
        exec /usr/bin/python3 "$kit/hybrid/noetic_team.py" --mode single --scan-range "${SCAN_RANGE:-12}" ;;
    check-ros1)
        exec /usr/bin/python3 "$kit/preflight.py" ros1 --state "$state" --output "$output" --driver-node "${DRIVER_NODE:?}" ;;
    check-nav)
        exec /usr/bin/python3 "$kit/preflight.py" nav ;;
    *) echo "Unknown command: $action" >&2; exit 2 ;;
esac
