# MoveIt 2 planner check

The `moveit` Docker target verifies that MoveIt 2 on ROS 2 Jazzy can discover, load and instantiate the OMPL planner plugin. The check runs once without a display, GPU, robot description or running ROS graph. It does not plan or execute a Panda trajectory. Those steps belong to T20–T22.

## Build and run

From the repository root on Linux x86-64 or WSL2 with Docker running, fetch the pinned model for the common stage. Then build and start the MoveIt target.

```bash
git submodule update --init external/mujoco_menagerie
docker build --target moveit -f docker/Dockerfile -t mrp-moveit:local .
docker run --rm --network none mrp-moveit:local
```

Expect `PASS loaded ompl_interface/OMPLPlanner` and exit code zero. Run `bash tests/docker/test-moveit.sh` to check that the mathematical workspace and its launcher are absent and verify the plugin offline. The [mathematical image](../../docs/DOCKER_MATHEMATICAL.md) remains the default Dockerfile target. [Compose](../../docs/COMPOSE.md) offers the same check and a graphical scene preview.

## How the check works

The [C++17 probe](check_planner.cpp) asks pluginlib for a MoveIt planner manager by its registered name. Loading the shared library and constructing the manager tests the plugin registration and runtime dependencies. A missing class or failed load prints a diagnostic and exits with status 1.

The common image supplies Ubuntu, the shared simulation assets and the original ROS connectivity test. A separate [locked Pixi environment](pixi.lock) in this target adds MoveIt core and the OMPL plugin (2.12.4). The additional environment increases disk use but keeps the mathematical image free of MoveIt packages.

For local development with [Pixi](../../docs/ROS2_JAZZY.md), run these commands from this directory.

```bash
pixi install --locked
pixi run --locked build
pixi run --locked ./build/check_planner
```
