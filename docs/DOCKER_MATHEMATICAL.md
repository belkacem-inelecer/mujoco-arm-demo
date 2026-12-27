# Mathematical image with GUI and headless modes

Build on a Linux x86-64 Docker Engine or Docker Desktop with Linux containers and WSL2 integration. Use the repository root as the build context. Docker and BuildKit are required. The host does not need ROS, Python, a GPU or a graphical session.

## Build and verify

```bash
git submodule update --init external/mujoco_menagerie
docker build --no-cache --target mathematical -f docker/Dockerfile -t mrp-mathematical:local .
bash tests/docker/test-mathematical.sh
```

The image uses the checked-out Panda model. Run the submodule command before building to select the project revision. The build needs network access for Ubuntu packages, the verified Pixi binary, locked ROS packages and pinned Python requirements. Omit `--no-cache` for incremental builds.

The verification script runs offline. It checks the normal and missing-mark verdicts, verifies the absence of the MoveIt workspace and ROS packages, then runs the Python and C++ message exchange. A nonzero exit means a failed check.

## Choose a Compose service

From a WSL2 terminal with WSLg, run the graphical service from the repository root.

```bash
docker compose up --build mathematical
```

The MuJoCo viewer opens on your desktop and repeats the inspection until you close the window or stop the service. Docker logs show the verdicts. The service uses GLFW, software OpenGL, the host DISPLAY (default :0) and the read-only X11 socket at /tmp/.X11-unix. Only grant display access to a trusted local image. If the window cannot open, check that WSLg is enabled and the X11 socket exists in your WSL distribution. Run the command from the WSL terminal rather than a Windows shell.

For a single snapshot with no display access, run

```bash
docker compose up --build mathematical-headless
```

Both services use the same image. Select one explicitly. The graphical service overrides the image command and renderer. The headless service keeps the original OSMesa defaults and exits after one verdict. Neither service needs host networking. Compose does not export image archives.

## Run a single inspection

```bash
docker run --rm mrp-mathematical:local
docker run --rm mrp-mathematical:local python /opt/mrp/main.py --snapshot --missing-mark
```

Expect `8/8 marks PASS` and `7/8 marks REVIEW`. The default command renders one snapshot on the CPU with OSMesa and exits. To keep both PNGs and the resolved YAML on Linux, launch from a directory where you can create a new output folder.

```bash
out=$(mktemp -d)
docker run --rm --user "$(id -u):$(id -g)" --mount "type=bind,src=$out,dst=/output" mrp-mathematical:local
ls "$out"
```

The generated files stay inside the disposable container unless you mount the output directory. Use a fresh directory for each capture to avoid overwriting images. Pass [configuration overrides](CONFIGURATION.md) after `python /opt/mrp/main.py --snapshot`.

## Boundaries

The common stage contains the [locked Jazzy workspace](ROS2_JAZZY.md), simulation environment, model, shared code and defaults. The mathematical target adds only its planner and entry point. The ROS connectivity check runs separately from the standalone inspection. See [Compose](COMPOSE.md) for the separate MoveIt services. The ROS simulation bridge belongs to a later ticket. The optional OpenCV camera windows and GPU rendering are outside this CPU smoke check.
