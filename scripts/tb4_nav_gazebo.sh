#!/usr/bin/env bash
set -e
base="$(dirname -- "${BASH_SOURCE[0]}")"
export WORLD="${WORLD:-warehouse}"
if [[ $# -gt 0 && "$1" != --* ]]; then set -- --map "$@"; fi
exec "$base/noetic_sim.sh" --mode nav --robots 1 "$@"
