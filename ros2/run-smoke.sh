#!/usr/bin/env bash
set -e
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
bin="$(ros2 pkg prefix mrp_smoke)/lib/mrp_smoke"
# Keep concurrent tests and any previously running listener on separate topics.
namespace="/mrp/smoke/run_$$"
"$bin/reply" --ros-args -r "__ns:=$namespace" &
peer=$!
cleanup() {
    kill "$peer" 2>/dev/null || true
    wait "$peer" || true
}
trap cleanup EXIT
"$bin/check_exchange" --ros-args -r "__ns:=$namespace"
