# Panda planning with MoveIt 2 and ROS 2 Jazzy

Plan between the named poses `home` and `inspection`. This workspace uses
OMPL's RRTConnect planner and displays the computed joint path in RViz2.
It operates independently of the mathematical workspace and sends no
trajectory commands to MuJoCo.

## Try it with Docker

From the repository root, initialize the model and choose a service.

```bash
git submodule update --init external/mujoco_menagerie
docker compose up --build moveit-headless
docker compose up --build moveit
```

The first command after setup exits with `PASS panda_arm home -> inspection`.
The second opens RViz2 on the host display. Watch the hand approach the
inspection pose, pause, then jump back to replay the same path. Close RViz2
to stop. To preview a separately planned return, run

```bash
docker compose run --rm moveit bash plan.sh --rviz inspection home
```

See [Compose](../../docs/COMPOSE.md) for display and logging requirements.
Keep the preview on its own ROS domain (default 31) because it publishes
synthetic joint states. Never share this domain with a live simulator.

## Try it locally

Use a fresh shell with Pixi on PATH and the model submodule initialized.
Run from the repository root. The shared ROS environment provides Xacro,
robot_state_publisher and RViz2. The second environment provides MoveIt.

```bash
(cd ros2 && pixi install --locked)
cd workspaces/moveit
pixi install --locked
pixi run --locked build
bash plan.sh home inspection
bash plan.sh --rviz inspection home
```

## Follow a plan through the code

1. [plan.sh](plan.sh) creates a temporary directory. The
   [Python helper](launch/preview_plan.py) expands the shared
   [URDF](../../ros2/description/panda.urdf.xacro) and
   [SRDF](../../ros2/description/panda.srdf.xacro) and checks both pose
   names. The URDF supplies joint bounds, meshes and velocities. The SRDF
   defines the seven-joint `panda_arm` chain from `link0` to `hand`.
2. [planner.cpp](src/planner.cpp) loads those files into MoveIt, sets the
   start state with open fingers and requests the target joint angles.
   The named poses already supply angles, so this path needs no inverse
   kinematics solver. The planner runs in process without a move_group server.
3. [ompl.yaml](config/ompl.yaml) selects RRTConnect. It grows trees from
   the start and goal to find a connecting path. MoveIt checks robot
   self-collision with the supplied meshes. The external workcell obstacles
   belong to issue #22. A successful plan here cannot establish clearance
   from the table or fixtures.
4. The planner checks the endpoints and position limits before writing
   joint names and waypoint angles in radians. MoveIt interpolates between waypoints for
   smoother playback. The viewer reads those
   samples and publishes `/joint_states`. The state publisher computes TF
   for the [RViz view](config/plan.rviz). The four-second playback is a
   visualization speed. The path has no execution timing or velocity
   guarantees. Issue #23 covers execution.

## Verify issue #21

From `workspaces/moveit`, run `bash ../../tests/ros2/check-moveit.sh`.
The local checks produced these results with the locked environments.

```text
PASS panda_arm home -> inspection
PASS panda_arm inspection -> home
Unknown Panda state invalid
```

The invalid target must exit with a nonzero status. The script checks that
failure explicitly. Endpoints must be within 0.001 of the requested poses
using MoveIt's joint group distance. Paths can differ between runs.

For the image check, run `bash tests/docker/ci.sh moveit` from the repository root.
The [Docker test](../../tests/docker/test-moveit.sh) also retains the
[plugin-only check](../../tests/ros2/check_planner.cpp) to distinguish installation failures
from model or planning errors.

To check the local RViz replay, keep `bash plan.sh --rviz` running. From
`ros2/` in another terminal, run

```bash
ROS_DOMAIN_ID=31 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST pixi run --locked python ../tests/ros2/check_moveit_preview.py
```

The check observes joint 6 for ten seconds. It requires at least 30
distinct angles and both endpoint angles within 0.001 rad.

The local reverse replay reached both reference angles with 162 distinct
joint 6 samples in one run. The sample count can vary. RViz2 also rendered
the Panda with global status OK during the forward preview.

![Panda in RViz2 during the MoveIt preview](../../docs/images/moveit-plan.png)
