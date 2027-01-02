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
docker run --rm --pull never --network none \
    -v "$PWD/tests/ros2:/opt/mrp/tests/ros2:ro" -w /opt/mrp/ros2 \
    -e PYTHONPATH=/opt/mrp/ros2 -e ROS_DOMAIN_ID=86 \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST "$image" \
    pixi run --locked python -m unittest discover -s ../tests/ros2 -p test_control.py -k moveit_execution

docker run --rm --pull never --network none \
    -v "$PWD/tests/ros2:/opt/mrp/tests/ros2:ro" -w /opt/mrp/ros2 \
    -e PYTHONPATH=/opt/mrp/ros2 -e ROS_DOMAIN_ID=93 \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST "$image" \
    pixi run --locked bash -c 'source install/setup.bash && python -m unittest discover -s ../tests/ros2 -p test_inspection.py'
