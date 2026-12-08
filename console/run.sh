#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../scripts/noetic_env.sh"
cd "$ROS_NAV_ROOT"
venv="$ROS_NAV_ROOT/console/.venv"
if [[ ! -x "$venv/bin/python" ]]; then
    /usr/bin/python3 -m venv --system-site-packages "$venv"
fi
if ! "$venv/bin/python" -c 'import fastapi, uvicorn, websockets, rospy, gazebo_msgs'; then
    "$venv/bin/pip" install -r console/requirements.txt
fi
mkdir -p console/run/missions console/missions
echo "巡检控制台 http://127.0.0.1:${CONSOLE_PORT:-8080}"
exec "$venv/bin/python" -m console.backend
