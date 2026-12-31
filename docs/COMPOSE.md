# Run the robot workspaces with Compose

Run from the repository root with Docker Compose v2, Linux x86-64 containers and the pinned Panda submodule. Select one service explicitly. On the first launch, include `--build` to build the image locally.

| Command | What to expect |
| --- | --- |
| `docker compose up --build mathematical` | MuJoCo viewer with a repeating preset inspection |
| `docker compose up --build mathematical-headless` | One CPU snapshot and a verdict, then exit |
| `docker compose up --build moveit` | Plan home to inspection and replay the path with static obstacles in RViz2 |
| `docker compose up --build moveit-headless` | Plan home to inspection, check collisions, endpoints and limits, then exit |

The MoveIt viewer repeats the geometric path. For physical simulation use the [two-terminal execution instructions](../workspaces/moveit/README.md#docker-execution). See [MoveIt details](../workspaces/moveit/README.md) and [mathematical image details](DOCKER_MATHEMATICAL.md).

## Display and processing

The GUI services use GLFW, the host DISPLAY (default :0) and the read-only X11 socket directory. Use a WSLg session or a Linux desktop that permits the container user to connect. Grant access only to trusted images. If no display is available, select a headless service. No display socket is mounted for headless runs.

Software rendering is the default. Headless snapshots use OSMesa. GPU acceleration is optional and untested. For an Intel or AMD Linux desktop with Mesa, a local Compose override can map /dev/dri into a GUI service, grant its render group and set LIBGL_ALWAYS_SOFTWARE to "0". NVIDIA and WSL GPU setups require compatible host drivers and container runtime support. No GPU device is passed by default.

## Isolation and logs

All services run with networking disabled. MATH_ROS_DOMAIN_ID defaults to 30 and MOVEIT_ROS_DOMAIN_ID defaults to 31. Override them in your shell before launching. For example, `MOVEIT_ROS_DOMAIN_ID=32 docker compose up moveit-headless` sets the container's ROS_DOMAIN_ID. Keep the preview domain separate from running simulations.

Close a viewer or use `docker compose stop moveit` to stop only that service. Use `docker compose down` to remove the project's containers. Each service appends its output to a separate named volume. Use `docker compose logs moveit` while its container exists. After removal, read the retained log with

```bash
docker compose run --rm --entrypoint cat moveit /output/moveit.log
```

Substitute the same service name in both places to inspect another log. Volumes also retain mathematical snapshots and recorded settings. Logs accumulate across runs. Removing volumes deletes these records.

## Test without a display

```bash
docker compose build mathematical moveit
bash tests/docker/test-compose.sh
```

The test checks both one-shot outputs and reads the logs in replacement containers.

## Automated inspection

The [task guide](TASKS.md#docker) shows how to launch a task-enabled container
and send the same YAML task through either planner.

## Pull request checks

GitHub Actions runs two independent CPU jobs on Ubuntu 24.04. Reproduce them
from the repository root with Docker Compose and the pinned model submodule.

```bash
git submodule update --init external/mujoco_menagerie
bash tests/docker/ci.sh mathematical
bash tests/docker/ci.sh moveit
```

Both jobs build their image, check the headless verdict and its persisted copy,
and run the ROS 2 exchange offline. The mathematical job also runs unittest
discovery with the gripper fixtures mounted read-only. MoveIt checks plugin
loading, both named planning directions and rejection of unknown poses. Add future suites to the target matrix and dispatch them in
`tests/docker/ci.sh` when they need separate jobs.

Download `logs-mathematical` or `logs-moveit` from the Actions run for 14 days.
To verify failure propagation in a disposable checkout, add a file named
`tests/test_ci_failure.py` containing `raise RuntimeError("CI failure fixture")`.
Run `set -o pipefail` in Bash followed by
`bash tests/docker/ci.sh mathematical 2>&1 | tee ci.log`. Expect a nonzero exit
and the fixture error in the log. Discard the fixture before submitting.
