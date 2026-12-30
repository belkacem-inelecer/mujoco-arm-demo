#!/usr/bin/env bash
# From workspaces/moveit, with both locked environments installed.
set -euo pipefail
for pair in 'home inspection' 'inspection home'; do
    read -r start goal <<< "$pair"
    bash plan.sh "$start" "$goal" | grep -Fx "PASS panda_arm $start -> $goal"
done
if output=$(bash plan.sh home invalid 2>&1); then
    echo "Unexpected success for invalid target" >&2
    exit 1
fi
grep -F 'Unknown Panda state invalid' <<< "$output"

# Exercise temporary obstacles without modifying the production scene.
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
workspace=$PWD
(cd ../../ros2 && pixi run --locked python "$workspace/launch/preview_plan.py" "$tmp" prepare home inspection)
pixi run --locked python ../../tests/ros2/check_blocked.py "$tmp"
if [[ -f "$tmp/detour.txt" ]]; then
    (cd ../../ros2 && pixi run --locked python ../tests/ros2/check_detour.py "$tmp/detour.txt")
fi
