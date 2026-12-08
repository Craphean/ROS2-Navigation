#!/usr/bin/env bash
# Backward-compatible filename. Stop the Noetic simulation's roslaunch owner.
set -e
pids="$(pgrep -f 'roslaunch /[^ ]*/hier-explore-[^ ]*/session\.launch' || true)"
if [[ -n "$pids" ]]; then
    while IFS= read -r pid; do
        kill -INT "$pid" 2>/dev/null || true
    done <<< "$pids"
fi
