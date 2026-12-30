#!/usr/bin/env bash
set -euo pipefail
image=${1:-mrp-moveit:local}
run() {
    docker run --rm --pull never --network none "$image" "$@"
}
run test ! -e /opt/mrp/workspaces/mathematical
run test ! -e /opt/mrp/main.py
result=$(run pixi run --locked ./build/check_planner)
echo "$result"
grep -Fxq 'PASS loaded ompl_interface/OMPLPlanner' <<< "$result"
run | grep -Fx 'PASS panda_arm home -> inspection'
run bash plan.sh inspection home | grep -Fx 'PASS panda_arm inspection -> home'
if result=$(run bash plan.sh home invalid 2>&1); then
    echo 'Unexpected success for invalid target' >&2
    exit 1
fi
grep -F 'Unknown Panda state invalid' <<< "$result"
