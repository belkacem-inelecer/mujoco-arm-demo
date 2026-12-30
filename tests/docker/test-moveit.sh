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
docker run --rm --pull never --network none \
    -v "$PWD/tests/ros2:/opt/mrp/tests/ros2:ro" "$image" bash ../../tests/ros2/check-moveit.sh
