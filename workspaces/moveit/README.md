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
   self-collision and the [static workcell](#static-workcell).
4. The planner checks both endpoints and rejects exported samples that
   collide or violate joint limits before writing
   joint names and waypoint angles in radians. MoveIt interpolates between waypoints for
   smoother playback. The viewer reads those
   samples and publishes `/joint_states`. The state publisher computes TF
   for the [RViz view](config/plan.rviz). The four-second playback is a
   visualization speed. The path has no execution timing or velocity
   guarantees. Issue #23 covers execution.

## Static workcell

![RViz showing the Panda, fixture, flange, table and roller lane](../../docs/images/moveit-workcell.png)

Each planning run compiles the default MuJoCo scene and takes one snapshot.
[Extraction](../../shared/scenes/collision.py) reads the world and fixed nest
geometries. The default snapshot contains 71 primitives, including the table,
fixture, flange, guards and 20 rollers. It excludes the floor plane and
robot-mounted geometry. Robot collision checking uses the URDF meshes.
The camera housing is outside those meshes. Dynamic obstacles and live
simulation updates are outside this static planning step.

[Scene loading](src/planning_scene.cpp) places the primitives in the
MoveIt collision world before RRTConnect runs. RViz uses the same temporary
`cell.json` through the transient-local `/mrp/workcell` MarkerArray.
The planner checks the moving arm group at the endpoints and at each
exported sample. Discrete checks cannot guarantee continuous clearance
between samples.

### Geometry conventions

MuJoCo supplies a world rotation $R_B$ and origin $p_B$ for the base
`link0`. Applying the inverse rigid transform to each world pose gives
$p_{local}=R_B^T(p_{world}-p_B)$ and $R_{local}=R_B^T R_{world}$.
Using compiled world poses includes the nest translation exactly once.
The [executable frame check](../../docs/STATIC_CELL.ipynb) reconstructs
world coordinates from these local values.

| MuJoCo input in metres | Snapshot and RViz | MoveIt |
| --- | --- | --- |
| Box half sizes | Full side lengths | Full side lengths |
| Cylinder radius and half length | Diameter, diameter, full length | Radius and full length |
| Rotation matrix | Quaternion x, y, z, w | Eigen quaternion w, x, y, z |

### Verify issue #22

From the root, run `.venv/bin/python -m unittest tests.test_collision`.
The reference checks cover a displaced, rotated base and the default
tabletop, nest, flange and all roller orientations. From `workspaces/moveit`,
run `bash ../../tests/ros2/check-moveit.sh`. The test changes only a
temporary scene. Both clear paths passed locally. A box around the target
caused rejection. A 2 cm cube at (0.675, 0, 0.5) m blocked the joint-space
midpoint. RRTConnect found an alternative in the Docker check.
[Independent verification](../../tests/ros2/check_detour.py) loaded the
Panda in MuJoCo with the test cube, confirmed contact at the direct
midpoint and found no contact at any of the 1,025 exported samples.
The number of samples varies with the path. A planning
failure or explicit collision rejection is also acceptable for that route.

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

The check verifies 71 workcell markers in link0 and observes joint 6 for ten seconds. It requires at least 30
distinct angles and both endpoint angles within 0.001 rad.

The local reverse replay reached both reference angles with 162 distinct
joint 6 samples in one run. The sample count can vary. RViz2 also rendered
the Panda with global status OK during the forward preview.

![Panda in RViz2 during the MoveIt preview](../../docs/images/moveit-plan.png)
