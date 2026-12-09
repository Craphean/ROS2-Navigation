#!/usr/bin/env bash
set -eo pipefail
cd "$KIT"
source "$KIT/../scripts/noetic_env.sh"
case "$1" in
    inputs|controller)
        # Only these workers need the vendor CAN feedback message. The
        # vendor overlay can also shadow Noetic's navigation executables.
        if [[ -n "${CAR_SETUP:-}" && -r "$CAR_SETUP" ]]; then source "$CAR_SETUP" --extend; fi
        ;;
esac
if [[ ! -r "$KIT/ros1_ws/devel/setup.bash" ]]; then
    echo '缺少实车工作区，请先运行 bash vehicle_field.sh build。' >&2
    exit 2
fi
# Keep the vendor messages when loading the two independently built workspaces.
source "$KIT/ros1_ws/devel/setup.bash" --extend
source "$KIT/../devel/setup.bash" --extend
case "$1" in
    record)
        shift
        exec rosbag record "$@" ;;
    controller)
        exec roslaunch cav_control vehicle.launch vehicle_bridge:=false \
            "control_topic:=$CONTROL_TOPIC" "driver_node:=$DRIVER_NODE" "state_topic:=$STATE_TOPIC" \
            "max_speed:=$SPEED" "max_angle:=$MAX_ANGLE" ;;
    inputs) exec /usr/bin/python3 bridge/check_hybrid_inputs.py ;;
    edge)
        exec /usr/bin/python3 bridge/ros1_hybrid.py "/VehicleState:=$STATE_TOPIC" \
            "/robot1/cav/PlanedPath:=$PATH_OUTPUT" "_max_speed:=$SPEED" "_max_angle:=$MAX_ANGLE" \
            "_ref_x:=$REF_X" "_ref_y:=$REF_Y" ;;
    team|verify)
        args=(--mode hybrid --scene "$SCENE" --scan-range "$SCAN_RANGE")
        if [[ -n "${SITE_REFERENCE:-}" ]]; then args+=(--site-reference "$SITE_REFERENCE"); fi
        if [[ "${CAV_HYBRID_MANUAL:-}" == 1 ]]; then args+=(--manual); fi
        if [[ "$1" == verify ]]; then
            args+=(--check-launch)
            /usr/bin/python3 - <<'PYVERIFY'
import sys
from roslib.packages import find_node

nodes = {
    'gmapping': ('slam_gmapping',),
    'move_base': ('move_base',),
    'map_server': ('map_server',),
    'se2_map_merge': ('se2_map_merge_node',),
    'hier_explore_bringup': ('virtual_robot.py', 'team_gate.py'),
}
from rospkg import ResourceNotFound

missing = []
for package, names in nodes.items():
    for name in names:
        try:
            if find_node(package, name):
                continue
        except ResourceNotFound:
            pass
        missing.append(f'{package}/{name}')
if missing:
    sys.exit('找不到可执行节点 ' + '、'.join(missing) +
             '。安装 README 中的依赖后运行 bash vehicle_field.sh build。')
PYVERIFY
            rospack find teb_local_planner >/dev/null
            /usr/bin/python3 -c 'from cav_msgs.msg import VehicleState, PlanedPath'
        fi
        exec /usr/bin/python3 hybrid/noetic_team.py "${args[@]}" ;;
    *) exit 2 ;;
esac
