#!/usr/bin/env bash
set -e
base="$(dirname -- "${BASH_SOURCE[0]}")"
export WORLD="${WORLD:-warehouse}"
exec "$base/noetic_sim.sh" --mode explore --robots 1 "$@"
