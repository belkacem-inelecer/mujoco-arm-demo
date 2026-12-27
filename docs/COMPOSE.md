# Run the robot workspaces with Compose

Run from the repository root with Docker Compose v2, Linux x86-64 containers and the pinned Panda submodule. Select one service explicitly. On the first launch, include `--build` to build the image locally.

| Command | What to expect |
| --- | --- |
| `docker compose up --build mathematical` | MuJoCo viewer with a repeating preset inspection |
| `docker compose up --build mathematical-headless` | One CPU snapshot and a verdict, then exit |
| `docker compose up --build moveit` | OMPL plugin check followed by a stationary MuJoCo scene preview |
| `docker compose up --build moveit-headless` | OMPL plugin check and exit |

The MoveIt preview shows the Panda at home. It does not execute a planned trajectory or run RViz. T20–T22 cover planning and execution. See [MoveIt details](../workspaces/moveit/README.md) and [mathematical image details](DOCKER_MATHEMATICAL.md).

## Display and processing

The GUI services use GLFW, the host DISPLAY (default :0) and the read-only X11 socket directory. Use a WSLg session or a Linux desktop that permits the container user to connect. Grant access only to trusted images. If no display is available, select a headless service. No display socket is mounted for headless runs.

Software rendering is the default. Headless snapshots use OSMesa. GPU acceleration is optional and untested. For an Intel or AMD Linux desktop with Mesa, a local Compose override can map /dev/dri into a GUI service, grant its render group and set LIBGL_ALWAYS_SOFTWARE to "0". NVIDIA and WSL GPU setups require compatible host drivers and container runtime support. No GPU device is passed by default.

## Isolation and logs

All services run with networking disabled. MATH_ROS_DOMAIN_ID defaults to 30 and MOVEIT_ROS_DOMAIN_ID defaults to 31. Override them in your shell before launching. For example, `MOVEIT_ROS_DOMAIN_ID=32 docker compose up moveit-headless` sets the container's ROS_DOMAIN_ID. The plugin check alone does not start a ROS graph.

Close a viewer or use `docker compose stop moveit` to stop only that service. Use `docker compose down` to remove the project's containers. Each service appends its output to a separate named volume. Use `docker compose logs moveit` while its container exists. After removal, read the retained log with

```bash
docker compose run --rm --entrypoint cat moveit /output/moveit.log
```

Substitute the same service name in both places to inspect another log. Volumes also retain mathematical snapshots and recorded settings. Logs accumulate across runs. Removing volumes deletes these records.

## Test without a display

```bash
docker compose build mathematical moveit
bash docker/test-compose.sh
```

The test checks both one-shot outputs and reads the logs in replacement containers.
