#!/usr/bin/env bash
set -eu
image=${1:-mrp-moveit:local}
run() {
    docker run --rm --pull never --network none "$image" "$@"
}
run test ! -e /opt/mrp/workspaces/mathematical
run test ! -e /opt/mrp/main.py
result=$(run)
echo "$result"
grep -Fxq 'PASS loaded ompl_interface/OMPLPlanner' <<< "$result"
