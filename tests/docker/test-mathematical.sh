#!/usr/bin/env bash
# Exercise the packaged image without a display, GPU or external network.
set -eu
image=${1:-mrp-mathematical:local}
run() {
    docker run --pull never --network none --rm "$image" "$@"
}
check_verdict() {
    local expected=$1 actual
    shift
    actual=$(run "$@")
    if [[ "$actual" != "$expected" ]]; then
        echo "Expected '$expected', got '$actual'" >&2
        exit 1
    fi
    echo "$actual"
}
check_verdict "8/8 marks PASS"
check_verdict "7/8 marks REVIEW" python /opt/mrp/main.py --snapshot --missing-mark
run pixi run --manifest-path /opt/mrp/ros2/pixi.toml --locked bash -ec '
    test ! -e /opt/mrp/workspaces/moveit
    source /opt/mrp/ros2/install/setup.bash
    test "$ROS_DISTRO" = jazzy
    packages=$(ros2 pkg list)
    if grep -i moveit <<< "$packages"; then exit 1; fi
    cd /opt/mrp/ros2
    bash ../tests/ros2/run-smoke.sh
'
echo "PASS mathematical image"
