#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
workspace=$PWD
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-31}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
if [[ ${1:-} == --rviz ]]; then
    viewer=true
    shift
else
    viewer=false
fi
if (( $# != 0 && $# != 2 )); then
    echo 'Usage: bash plan.sh [--rviz] [START GOAL]' >&2
    exit 2
fi
start=${1-home}
goal=${2-inspection}
shared() {
    (cd ../../ros2 && pixi run --locked python "$workspace/launch/preview_plan.py" "$tmp" "$@")
}
shared prepare "$start" "$goal"
pixi run --locked ./build/planner "$tmp" "$start" "$goal" --ros-args --params-file config/ompl.yaml
if "$viewer"; then
    shared display
fi
