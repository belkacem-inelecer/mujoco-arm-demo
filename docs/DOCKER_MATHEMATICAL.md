# Headless mathematical image

Build on a Linux x86-64 Docker Engine or Docker Desktop with Linux containers and WSL2 integration. Use the repository root as the build context. Docker and BuildKit are required. The host does not need ROS, Python, a GPU or a graphical session.

## Build and verify

```bash
git submodule update --init external/mujoco_menagerie
docker build --no-cache --target mathematical -f docker/Dockerfile -t mrp-mathematical:local .
bash docker/test-mathematical.sh
```

The image uses the checked-out Panda model. Run the submodule command before building to select the project revision. The build needs network access for Ubuntu packages, the verified Pixi binary, locked ROS packages and pinned Python requirements. Omit `--no-cache` for incremental builds.

The verification script runs offline. It checks the normal and missing-mark verdicts, verifies the absence of the MoveIt workspace and ROS packages, then runs the Python and C++ message exchange. A nonzero exit means a failed check.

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

The common stage contains the [locked Jazzy workspace](ROS2_JAZZY.md), simulation environment, model, shared code and defaults. The mathematical target adds only its planner and entry point. The ROS connectivity check runs separately from the standalone inspection. The ROS simulation bridge, MoveIt target and Compose launcher belong to later tickets. Interactive camera windows and GPU rendering are outside this CPU smoke check.
