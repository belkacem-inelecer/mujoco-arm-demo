#!/usr/bin/env bash
set -euo pipefail
target=${1:?Specify mathematical or moveit}
docker compose build "$target"
bash docker/test-compose.sh "$target"
image="mrp-$target:local"
bash "docker/test-$target.sh" "$image"

if [[ $target == mathematical ]]; then
    # Avoid writing Pixi task metadata into the root-owned workspace.
    docker run --rm --network none -w /opt/mrp/ros2 "$image" \
        pixi run --locked python -m unittest discover -s description
    mounts=()
    for file in bench.py external/mujoco_menagerie/robotiq_2f85 test_*.py; do
        mounts+=(-v "$PWD/$file:/opt/mrp/$file:ro")
    done
    docker run --rm --network none "${mounts[@]}" -w /opt/mrp "$image" python -m unittest discover -v
else
    docker run --rm --network none -w /opt/mrp/ros2 "$image" pixi run --locked bash run-smoke.sh
fi
