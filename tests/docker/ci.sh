#!/usr/bin/env bash
set -euo pipefail
target=${1:?Specify mathematical or moveit}
docker compose build "$target"
bash tests/docker/test-compose.sh "$target"
image="mrp-$target:local"
docker run --rm --user root --network none -w /opt/mrp/ros2 "$image" pixi run --locked test-installed
bash "tests/docker/test-$target.sh" "$image"

if [[ $target == mathematical ]]; then
    # Avoid writing Pixi task metadata into the root-owned workspace.
    docker run --rm --network none -v "$PWD/tests:/opt/mrp/tests:ro" \
        -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e MRP_SIM_PYTHON=/opt/simulation/bin/python -w /opt/mrp/ros2 "$image" \
        pixi run --locked bash -c 'source install/setup.bash && python -m unittest discover -s ../tests/ros2'
    mounts=()
    for file in external/mujoco_menagerie/robotiq_2f85 tests; do
        mounts+=(-v "$PWD/$file:/opt/mrp/$file:ro")
    done
    docker run --rm --network none "${mounts[@]}" -w /opt/mrp "$image" python -m unittest discover -v
else
    docker run --rm --network none -w /opt/mrp/ros2 "$image" pixi run --locked bash ../tests/ros2/run-smoke.sh
fi
