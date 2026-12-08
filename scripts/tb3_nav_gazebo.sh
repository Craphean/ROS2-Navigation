#!/usr/bin/env bash
set -e
base="$(dirname -- "${BASH_SOURCE[0]}")"
if [[ $# -gt 0 && "$1" != --* ]]; then set -- --map "$@"; fi
exec "$base/noetic_sim.sh" --mode nav --robots 1 "$@"
