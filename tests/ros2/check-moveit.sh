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
