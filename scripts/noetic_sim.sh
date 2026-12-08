#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/noetic_env.sh"
cd "$ROS_NAV_ROOT"
if command -v lspci >/dev/null && lspci | grep -qi VMware; then
    export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
fi
exec /usr/bin/python3 -m hier_explore_bringup.simulation "$@"
