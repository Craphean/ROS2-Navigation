#!/usr/bin/env bash
set -eo pipefail
cd "$KIT"
source "$KIT/../scripts/noetic_env.sh"
if [[ -n "${CAR_SETUP:-}" && -r "$CAR_SETUP" ]]; then source "$CAR_SETUP"; fi
if [[ ! -r "$KIT/ros1_ws/devel/setup.bash" ]]; then
    echo "Build the vehicle workspace with ./vehicle.sh build first" >&2
    exit 2
fi
source "$KIT/ros1_ws/devel/setup.bash"
# Load both workspaces. The vehicle workspace may have been built independently.
source "$KIT/../devel/setup.bash" --extend
case "$1" in
    controller)
        exec roslaunch cav_control vehicle.launch vehicle_bridge:=false \
            "control_topic:=$CONTROL_TOPIC" "driver_node:=$DRIVER_NODE" "state_topic:=$STATE_TOPIC" \
            "max_speed:=$SPEED" "max_angle:=$MAX_ANGLE" ;;
    inputs) exec /usr/bin/python3 bridge/check_hybrid_inputs.py ;;
    edge)
        exec /usr/bin/python3 bridge/ros1_hybrid.py "/VehicleState:=$STATE_TOPIC" \
            "/robot1/cav/PlanedPath:=$PATH_OUTPUT" "_max_speed:=$SPEED" "_max_angle:=$MAX_ANGLE" \
            "_ref_x:=$REF_X" "_ref_y:=$REF_Y" ;;
    team)
        args=(--mode hybrid --scene "$SCENE" --scan-range "$SCAN_RANGE")
        if [[ -n "${SITE_REFERENCE:-}" ]]; then args+=(--site-reference "$SITE_REFERENCE"); fi
        if [[ "${CAV_HYBRID_MANUAL:-}" == 1 ]]; then args+=(--manual); fi
        exec /usr/bin/python3 hybrid/noetic_team.py "${args[@]}" ;;
    *) exit 2 ;;
esac
