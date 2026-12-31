# Native ROS 2 Jazzy workspace

This workspace builds the smoke test and hardware plugin packages with colcon and runs a Python 3.12 node and a C++17 node on Ubuntu 24.04 x86-64. The nodes run directly on Linux, including WSL2. No containers, display, robot, system ROS installation or Python virtual environment are required.

## Clean installation

Use a fresh Bash terminal with Git, curl, tar and standard Ubuntu command-line utilities. Keep other ROS and Conda environments, including the standalone simulation virtual environment, deactivated. In WSL, work inside the Linux filesystem. Allow several GB for the environment, cache and compiler.

Install Pixi if needed. This pins the Linux x86-64 executable used for the reference build.

```bash
(
  set -e
  cd "$(mktemp -d)"
  curl -fL https://github.com/prefix-dev/pixi/releases/download/v0.87.0/pixi-x86_64-unknown-linux-musl.tar.gz -o pixi.tar.gz
  echo "8b101f60fcd7a3792e5788f92477f9e5d77ab7aa57f30ab25e244fbf7bac6aa7  pixi.tar.gz" | sha256sum -c -
  tar -xzf pixi.tar.gz pixi
  install -Dm755 pixi "$HOME/.local/bin/pixi"
)
export PATH="$HOME/.local/bin:$PATH"
pixi --version
```

From the root of a checkout containing this workspace, run

```bash
cd ros2
pixi install --locked
pixi run --locked smoke
```

The smoke task builds the package, sources the overlay and starts both installed executables. Expect a zero exit code and `PASS Python 3.12 -> C++17 -> Python 3.12`. Stop here for the standard verification. To rebuild from scratch, repeat in a new checkout without the generated directories.

If CMake still references the old smoke-test location after updating an
existing checkout, refresh just that package from `ros2/` and retry.

```bash
pixi run --locked colcon build --base-paths ../tests/ros2/mrp_smoke --cmake-clean-cache
pixi run --locked smoke
```

## What passes

Each invocation uses its own namespace under `/mrp/smoke`. Python publishes a fresh UUID on the relative request topic. C++ returns the same payload with the prefix `cpp17:` on the reply topic. Both messages are `std_msgs/msg/String`. Python retries during discovery. A missing or unrelated reply fails after ten seconds of wall time. The launcher stops the responder on exit.

To check the failure path from the same ros2 directory, run the installed Python node without a responder. Expect exit status 1 and a timeout diagnostic.

```bash
pixi run --locked bash -c 'source install/setup.bash && ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 run mrp_smoke check_exchange --timeout 1'
```

To inspect the workspace interactively, run `pixi shell`, then `source install/setup.bash` and `ros2 pkg executables mrp_smoke`. Use `exit` to leave the shell. If discovery fails, confirm local DDS traffic is permitted and remove conflicting middleware settings from the shell. Fast DDS uses localhost discovery for this check.

## Reproducibility

The [manifest](../ros2/pixi.toml) selects RoboStack Jazzy and conda-forge. The [lockfile](../ros2/pixi.lock) records the exact Linux package builds and hashes, including Python 3.12.16, GCC 15.3.0, rclcpp 28.1.22 and rclpy 7.1.12. ROS dependencies are declared in the [package manifest](../tests/ros2/mrp_smoke/package.xml). Review any lockfile update separately and repeat the clean build. Use the locked Pixi environment for this package instead of mixing binary distributions. It does not populate /opt/ros.

The simulation uses its existing pinned Python requirements separately. The repository pins MuJoCo Menagerie to `c78175e250ba36b0c131b8886bdce64eb77bb22a` for both Panda and Robotiq. From the repository root, inspect the authoritative revision with `git ls-tree HEAD external/mujoco_menagerie`. Fetch it with `git submodule update --init external/mujoco_menagerie` before running simulation regressions. Models are unnecessary for the message exchange. ROS integration with MuJoCo belongs to M04.

## View the Panda in RViz2

From the repository root, initialize the pinned model assets and open one pose
at a time. Close the first window before starting the next command.

```bash
git submodule update --init external/mujoco_menagerie
cd ros2
pixi install --locked
pixi run --locked display home
pixi run --locked display inspection
```

Both views use localhost discovery on ROS domain 68. On WSLg, prefix a display
command with `LIBGL_ALWAYS_SOFTWARE=1` if accelerated rendering fails.
The grid stays fixed to `link0`. TF is enabled by default to show
`hand`, `wrist` and `front`. The cameras follow MuJoCo conventions with
positive Y up and negative Z forward.

The [URDF macro](../ros2/description/panda.urdf.xacro) uses the installed
Panda profile and Menagerie meshes. The [SRDF macro](../ros2/description/panda.srdf.xacro)
defines the `panda_arm` chain from `link0` to `hand`. Home uses the pinned
MJCF keyframe values. Inspection adds the default controller offsets.
The fingers stay open. This static viewer publishes `/joint_states` and
exposes `robot_description_semantic` on `/mrp_pose`.
`robot_state_publisher` provides `/robot_description`, `/tf` and `/tf_static`.
It sends no actuator commands. Collision planning and live simulation
synchronization are outside this viewer.

From `ros2/`, run `pixi run --locked test-description` without a display.
The tests use domain 69, parse both descriptions and require all links to
resolve from `link0` in both states within 15 seconds per state.

| Home | Inspection |
| --- | --- |
| ![Panda at home in RViz2](images/panda-home.png) | ![Panda at inspection in RViz2](images/panda-inspection.png) |

See [model consistency](MODEL_CONSISTENCY.md) for simulation interpreter requirements and quantitative checks.

## Launch the MuJoCo cell

Run one simulation per ROS domain. From the repository root, select either
headless or graphical mode. Stop the first process with Ctrl+C before switching.

```bash
cd ros2
pixi install --locked
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pixi run --locked ros2 launch simulation.launch.py
pixi run --locked ros2 launch simulation.launch.py gui:=true
```

Append `config:=/absolute/path/to/scene.yaml` to either command. The existing
[configuration rules](CONFIGURATION.md) apply. For example, this partial file
loads the flange cell with six pads and one missing paint mark.

```yaml
scene:
  marks: 6
  missing_mark: true
```

From another terminal in `ros2/` on the same machine, inspect time and reset.

```bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pixi run --locked ros2 topic echo /clock --once
pixi run --locked ros2 service call /mrp/reset std_srvs/srv/Trigger '{}'
pixi run --locked ros2 topic echo /mrp/epoch --once --qos-durability transient_local
```

The simulation starts at the home keyframe. It runs physics without a planner.
The node publishes `rosgraph_msgs/msg/Clock` after each step using MuJoCo time
and uses the monotonic host clock only for pacing. Set `use_sim_time=true`
on consumers. Rendering can slow wall-time progress without skipping steps.

Reset clears MuJoCo state, restores home, increments the transient-local
`std_msgs/msg/UInt64` epoch and publishes zero time before stepping again.
Epochs start at 1 per process. Clear cached state on epoch changes, clock
rewinds or process restarts. Separate topics have no cross-topic ordering guarantee.

Run `pixi run --locked test-description` for headless integration tests.
Prefix it with `MRP_TEST_GUI=true` to exercise the graphical launch.

## Observe measured motion in RViz2

Run from the repository root with the locked Jazzy environment. Use one launch
per ROS domain. Leave the static pose demo closed in that domain.

```bash
cd ros2
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pixi run --locked ros2 launch simulation.launch.py gui:=true rviz:=true
```

Omit `gui:=true` for RViz alone. Both viewers are optional. With both open,
use MuJoCo's Control panel to change a joint target slightly and watch the arm
respond in RViz. No inspection trajectory or planner starts automatically.
TF is enabled by default. Use the Displays panel to hide it if needed.

- The simulation publishes one `sensor_msgs/msg/JointState` on `/joint_states`
  after initialization, reset and each step. Its stamp equals the corresponding
  `/clock` sample. In a second terminal with the same environment, run
  `pixi run --locked ros2 topic echo /joint_states --once` from `ros2/`.
- The configured arm order precedes `finger_joint1` and `finger_joint2`.
  Position and velocity come from MuJoCo qpos and qvel. Effort comes from
  generalized actuator force (qfrc_actuator), excluding contact and constraint
  forces. Arm units are rad, rad/s and N·m. Finger units are m, m/s and N.
- One robot_state_publisher owns `/tf` and `/tf_static`. It uses simulation time
  and accepts joint samples across clock resets. RViz consumes the live tree.
  `hand` is the tool frame. `front` and `wrist` retain MuJoCo camera axes.
  Their `front_optical` and `wrist_optical` children share the same origins
  with X right, Y down and Z forward. The change flips local Y and Z, a
  half-turn around camera X. Camera images are a separate feature.

## View the front and wrist cameras

The live RViz layout shows **Front image** and **Wrist image** by default.
Add `gui:=true` to see MuJoCo too.

```bash
cd ros2
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pixi run --locked ros2 launch simulation.launch.py rviz:=true
```

| Image topic | Optical frame | View |
| --- | --- | --- |
| `/front/image_raw` | `front_optical` | Fixed external view, 38° vertical field of view |
| `/wrist/image_raw` | `wrist_optical` | Hand-mounted view, 78° vertical field of view |

Both cameras publish RGB only. MuJoCo's scene state gives an object's
world height (Z). Neither image provides per-pixel depth along the camera's
optical axis. A future RGB-D stream could use MuJoCo's depth renderer.

Each subscribed camera publishes `sensor_msgs/msg/Image` at 10 Hz of simulation
time, using reliable, volatile delivery with a one-frame queue. Images are
640 × 480 RGB8 with 1,920 bytes per row. Both views use the same physics
timestamp as the corresponding joint state and clock sample. Rendering is
synchronous and may slow wall-time playback. Reset restarts the capture schedule.

To inspect a message in a second terminal, use the same directory and exports.

```bash
pixi run --locked ros2 topic echo /wrist/image_raw sensor_msgs/msg/Image --once --no-arr
```

Run `pixi run --locked test-description` to verify both streams. The camera
test places the arm at the inspection pose and checks the received wrist
pixels for eight marks or seven with the missing-mark fixture. The live
cell starts at home. This test does not command an inspection trajectory.
Without a display, the launch uses EGL unless MUJOCO_GL is already set.
The Docker images use OSMesa.

The **Camera planes** display subscribes to `/mrp/camera_planes` and draws
both views in 3D. Cyan lines show the fields of view. The image planes sit
1.35 m ahead of the front camera and 0.28 m ahead of the wrist camera along
their optical axes. These are display distances, not measured scene depths.
Uncheck **Camera planes** to hide the projections while keeping the image panels.
The 3D display requests both streams and adds PNG encoding work while active.

## Command a simulated joint with ros2_control

From the repository root, build the C++17 hardware plugin before running the
ROS tests or using the controller manager. Stop other simulations on this domain.

```bash
cd ros2
pixi install --locked
pixi run --locked build
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pixi run --locked ros2 launch simulation.launch.py control:=true rviz:=true
```

In a second terminal in `ros2/`, use the same domain. Wait for both controllers
to become active. The example commands joint1 to 0.12 rad near home.

```bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pixi run --locked ros2 control list_controllers
pixi run --locked ros2 topic pub --once /arm/commands std_msgs/msg/Float64MultiArray '{data: [0.12, 0, 0, -1.57079, 0, 1.57079, -0.7853]}'
pixi run --locked ros2 topic echo /feedback/joint_states --once
```

The simulation owns /joint_states. The hardware plugin reads the seven arm
measurements and the local feedback broadcaster reports those measurements
on /feedback/joint_states. Only one active controller may claim the position
interfaces. The forward controller passes absolute targets in joint1 through
joint7 order. The internal /mrp/position_targets bridge checks the whole array
before updating actuator controls. MuJoCo alone applies the model PD gains.
This simulation bridge is asynchronous and has no real-time guarantees.
Use `pixi run --locked test-description` for motion and conflicting claim tests.

## Execute a timed arm trajectory

### Why use JointTrajectoryController?

Use the forward controller (`arm`) when your code supplies each position
command directly. Use `JointTrajectoryController` (`trajectory_driver`) when
you know where each joint should be at specific times. It fills in the
positions between waypoints, monitors tracking error and reports whether
the arm reached its goal. A future MoveIt 2 planner can supply those
waypoints. Today a ROS 2 action client supplies them.

### From a goal to simulated motion

```mermaid
flowchart TD
    A[ROS 2 action client] -->|/trajectory/follow_joint_trajectory| B[Validation and cancellation gate]
    B -->|/trajectory_driver/follow_joint_trajectory| C[JointTrajectoryController]
    C -->|Seven position targets in radians| D[C++ hardware interface]
    D -->|/mrp/position_targets| E[Python simulation bridge]
    E -->|data.ctrl| F[MuJoCo Panda actuators]
    F -->|Joint torques| G[Simulated Panda]
    G -->|Measured joint states| E
    E -->|/joint_states| D
    D -->|Position and velocity| C
    C -->|Feedback and result| B
    B -->|Feedback and result| A
```

- **Input** — Send all seven joint names, the measured starting positions (rad) and at least one target. Start
  at zero seconds and increase `time_from_start` at each waypoint. Supply
  velocities (rad/s) and optionally accelerations (rad/s²) consistently
  across the trajectory. The [gate](../ros2/description/trajectory.py)
  checks the starting pose, timing and joint limits before execution.
- **Output** — At a configured 250 Hz, the controller manager updates
  [the controller](../ros2/description/controllers.yaml). The
  [C++ interface](../ros2/src/mrp_control/system.cpp) sends position
  commands to the [simulation bridge](../shared/simulation/ros_cell.py).
  The client receives desired, actual and error samples plus a final result.

### How the controller fills in positions

For one joint between times $t_0$ and $t_1$, let $s=t-t_0$ be elapsed
seconds and $T=t_1-t_0$ be the segment duration. The values supplied at
both ends determine the polynomial for the desired position $q_d$.

| Endpoint data | Interpolation | Desired position |
| --- | --- | --- |
| Position | Linear | $q_d=q_0+(q_1-q_0)s/T$ |
| Position and velocity | Cubic | $q_d=a_0+a_1s+a_2s^2+a_3s^3$ |
| Position, velocity and acceleration | Quintic | $q_d=a_0+a_1s+a_2s^2+a_3s^3+a_4s^4+a_5s^5$ |

The controller chooses the coefficients to match both endpoint positions
and every supplied derivative. For example, a linear move from 0 to 0.4 rad
in 2 seconds commands 0.2 rad after 1 second. The measured angle may lag.

### How MuJoCo turns position into torque

The Panda model supplies proportional position feedback and velocity
damping. For each arm joint, before torque limits apply,

$$
\tau = K_p(q_d-q)-K_d\dot{q}
$$

Here $q_d$ is the actuator target after input limits, $q$ is the measured
angle and $\dot{q}$ is the measured angular velocity. The first term pulls
toward the target. The second opposes motion, even at the target.

| Joints | $K_p$ (N·m/rad) | $K_d$ (N·m·s/rad) | Torque limit (N·m) |
| --- | ---: | ---: | ---: |
| 1–2 | 4500 | 450 | ±87 |
| 3–4 | 3500 | 350 | ±87 |
| 5–7 | 2000 | 200 | ±12 |

These gains come from `gainprm` and `biasprm` on actuators 1–7 in
`external/mujoco_menagerie/franka_emika_panda/panda.xml`. For example,
joint 1 at rest with a 0.01 rad position error produces 45 N·m.

### Run the trajectory controller

Build the hardware plugin as above. Select the trajectory controller in place
of the forward controller. Both command the same seven position interfaces.

```bash
cd ros2
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pixi run --locked ros2 launch simulation.launch.py control:=true controller:=trajectory rviz:=true
```

The Jazzy joint trajectory controller serves
`control_msgs/action/FollowJointTrajectory` on
`/trajectory/follow_joint_trajectory`. Supply all seven joint names and timed
samples. Position-only samples interpolate linearly on simulation time.
Feedback reports desired, actual and error samples. Check both action status
and result error_code. A successful motion must meet the per-joint tolerances
in [controllers.yaml](../ros2/description/controllers.yaml) and stop within
1.5 seconds of the final sample. A path tolerance violation aborts the action.

With the interactive simulation stopped, run the reproducible test from `ros2/`.

```bash
ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST pixi run --locked python -m unittest discover -s ../tests/ros2 -p test_control.py -k timed
```

The test moves joint1 by 0.12 rad over two simulation seconds, checks the
interpolated feedback slope against `/clock`, then exercises separate path
and final goal tolerance failures.

### Validation and cancellation

Use the public `/trajectory/follow_joint_trajectory` action. The internal
`/trajectory_driver` controller is the execution backend. Sending goals
directly to its action or topic bypasses validation.

Submit a complete seven-joint trajectory in any consistent joint order.
The first sample must be at zero and within 0.04 rad of measured positions.
Use increasing times, finite full position arrays and either no derivatives
or consistent full arrays across all points. Accelerations require velocities.
The gate checks position limits, sample velocities and average segment speed
against the URDF before sending any points. It also checks position and
velocity extrema between derivative samples using the [spline check](SPLINE_CHECK.ipynb). It rejects overlapping goals,
missing feedback, future starts and effort commands. This checks the supplied
samples and does not certify continuous collision clearance.

Cancellation asks the driver to hold, then waits for measured speeds below
0.04 for 100 ms of simulation time before accepting cancellation. If the hold cannot be confirmed
within five seconds the cancellation is rejected. Wait for the terminal action
result before submitting another goal. The integration test exercises malformed
goals, reversed joint order, mid-motion cancellation and reuse.

## Run an inspection task

The [task guide](TASKS.md) documents `task:=true`, the shared inspection
action, configuration, progress and cancellation. Rebuild the ROS workspace
and source `install/setup.bash` when using the new custom action type.

## Execute MoveIt goals

Use the [MoveIt execution guide](../workspaces/moveit/README.md#execute-in-mujoco) to run approach and retreat with the same trajectory action and feedback as mathematical mode.

## Execute mathematical goals

Start at the repository root in each terminal. In terminal 1, launch the
trajectory controller and wait for `trajectory_driver` to become active.

```bash
cd ros2
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pixi run --locked build
pixi run --locked ros2 launch simulation.launch.py control:=true controller:=trajectory gui:=true rviz:=true
```

In terminal 2, enter the Jazzy environment with `cd ros2` and `pixi shell`.
Then return to the repository root and send one move at a time.

```bash
cd ..
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python -m workspaces.mathematical.execute inspection
python -m workspaces.mathematical.execute home
```

Each command waits for the shared action result. The arm holds the last
target between commands. To send the default inspection pose explicitly
in radians, ordered joint1 through joint7, run

```bash
python -m workspaces.mathematical.execute --joints 0 0.15 0 -1.93079 0 2.08079 -0.7853
```

Use the same YAML path for launch `config:=/absolute/path.yaml` and client
`--config /absolute/path.yaml` when overriding the defaults. The planner
reads fresh `/joint_states` before every move. Named targets are absolute
offsets from model home. Both endpoints carry zero velocity and acceleration,
so the shared spline controller reconstructs the [quintic](QUINTIC.ipynb).
The planner checks the configured inspection hand rotation against model home
and rejects offsets that tilt the wrist. Arbitrary joint goals can
rotate the wrist. Cartesian targets and collision planning are unsupported.
An invalid target, rejection or execution failure returns a nonzero exit
code. Closing the client does not guarantee cancellation.

### Reproduce the mathematical motion test

From `ros2/`, use an isolated domain with the plugin built.

```bash
ROS_DOMAIN_ID=82 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MUJOCO_GL=egl pixi run --locked python -m unittest discover -s ../tests/ros2 -p test_control.py -k mathematical
```

The headless test passed for a named approach and explicit joint retreat.
Both measured endpoints matched the SRDF poses within 0.03 rad per joint.
Joint 6 moved over 0.45 rad each way. Every sampled hand rotation matrix
entry stayed within 0.05 of its home value. The wrist is fixed to the hand.
