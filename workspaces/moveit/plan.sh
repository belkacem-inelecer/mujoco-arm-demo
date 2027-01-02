#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
workspace=$PWD
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-31}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
shared() {
    local script=$1
    shift
    (
        cd ../../ros2
        PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}" \
            pixi run --locked python "$workspace/launch/$script.py" "$tmp" "$@"
    )
}
mode=plan
case ${1:-} in
    --execute|--rviz) mode=$1; shift ;;
esac
if [[ $mode == --execute ]]; then
    shared execute_plan measure "$@"
    start=measured
    goal=$1
    if [[ $goal == --joints ]]; then goal=requested; fi
else
    if (( $# != 0 && $# != 2 )); then
        echo 'Usage: bash plan.sh [--rviz] [START GOAL] or --execute GOAL' >&2
        exit 2
    fi
    start=${1-home}
    goal=${2-inspection}
    shared preview_plan prepare "$start" "$goal"
fi
pixi run --locked ./build/planner "$tmp" "$start" "$goal" --ros-args --params-file config/ompl.yaml
case $mode in
    --rviz) shared preview_plan display ;;
    --execute) shared execute_plan dispatch ;;
esac
