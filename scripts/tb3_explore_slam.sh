#!/usr/bin/env bash
set -e
base="$(dirname -- "${BASH_SOURCE[0]}")"
exec "$base/noetic_sim.sh" --mode explore --robots 1 "$@"
