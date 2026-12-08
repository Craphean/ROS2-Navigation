#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/noetic_env.sh"
exec roslaunch foxglove_bridge foxglove_bridge.launch "port:=${PORT:-8765}" "address:=${ADDRESS:-127.0.0.1}"
