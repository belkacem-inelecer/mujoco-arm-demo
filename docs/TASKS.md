# Configurable inspection task

The same [YAML task](../config/inspection.yaml) runs through the mathematical
or MoveIt planner. The server owns one inspection goal at a time and reports
each state through the shared ROS action.

```mermaid
stateDiagram-v2
    [*] --> initialization
    initialization --> home
    home --> approach
    approach --> settling
    settling --> inspection
    inspection --> retreat
    retreat --> done
    done --> [*]
```

## Build and launch

From the repository root in a fresh terminal, install and build the locked
ROS workspace. MoveIt mode also needs its workspace built.

```bash
cd ros2
pixi install --locked
pixi run --locked build
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pixi run --locked ros2 launch simulation.launch.py task:=true gui:=true rviz:=true
```

The task flag selects the trajectory controller and starts the inspection
server. Use one launch per ROS domain. Close any MoveIt preview on that
domain because preview joint states are synthetic.

In a second terminal, run one action at a time. Source the overlay so the
custom action type is discoverable.

```bash
cd ~/mujoco-arm-demo/ros2
pixi shell
source install/setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 action send_goal /mrp/inspect mrp_interfaces/action/Inspect '{task: flange_inspection, mode: mathematical}' --feedback
```

For MoveIt, use the same command with `mode: moveit`. Build the MoveIt planner
first from `workspaces/moveit/` with `pixi install --locked` and
`pixi run --locked build`. A mathematical-only image rejects MoveIt goals.

## Action contract

| Field | Meaning |
| --- | --- |
| Endpoint | `/mrp/inspect`, type `mrp_interfaces/action/Inspect` |
| Goal task | `flange_inspection` |
| Goal mode | `mathematical` or `moveit` |
| Feedback state | initialization, home, approach, settling, inspection, retreat |
| Feedback detail | The operation being executed |
| Result success | True only after every state, including retreat, completes |
| Result outcome | PASS, REVIEW, CANCELLED, TIMEOUT or FAILED |
| Result marks | Detected count, or -1 if capture has not completed |
| Result message | Completion text or the failed state, diagnostic and hold confirmation |

PASS requires exactly the configured eight marks. A valid frame with a missing
or extra mark returns REVIEW and still follows the configured retreat state.
Image acquisition retries twice after the first attempt. Each retry requires a fresh wrist frame after 0.5 continuous simulation
seconds of stability. Each attempt has a share of the capture wall-time budget. If all
three frames are invalid, the action returns FAILED with marks -1, includes
the acquisition errors in its result message, and attempts a safe hold. If
retreat fails after a valid capture, the result message retains the verdict. A
failed hold latches the task server until operator restart. State timeouts use monotonic wall time, so pausing the
simulation still produces a bounded failure.

Both planner commands use the shared trajectory action. Movement feedback
remains on `/trajectory/follow_joint_trajectory`; inspection feedback reports
the task's phases. The task server does not add a second controller.

## Measured stability

After approach, the server calls `/mrp/start_dwell` with the configured duration
in seconds. The simulator checks every 2 ms physics tick. The wrist optical
centre must be within 2 mm of the configured inspection pose in world
coordinates, its rotation within 1 degree, and each of the seven arm joint
speeds at most 0.01 rad/s (joint1 through joint7). The renderer must be ready and the cell must have
zero contacts. A disturbance or missing tick restarts the dwell. Reset
disarms the gate. The minimum duration is 0.5 simulation seconds.

The simulator publishes eligible RGB8 frames on `/mrp/stable_wrist` at the
normal camera cadence. The server accepts a frame only after the requested
interval and within 250 ms of the current simulation clock. It counts marks
from that exact frame. The raw stream continues independently. The legacy
standalone capture timer has no role in this action.

Task launches use MuJoCo gravity compensation on the Panda and its payload.
Without it the static wrist position missed the target by 6.45 mm. The
[stability notebook](STABILITY.ipynb) derives the pose tests and reproduces
the static comparison. Run `python -m unittest tests.test_stability` from
the project root to exercise disturbances and delayed approach.

## Configuration

Pass an absolute path with `task_config:=/path/to/inspection.yaml`. The six
states and transitions above are required. YAML may change the home,
approach and retreat targets to either supported named pose, each state's
positive finite timeout in seconds, and the settling duration. Unknown
operations, missing states, cycles, skipped states, duplicate keys and waits
greater than or equal to their timeout are rejected before motion.

The existing simulation `config:=/path/to/settings.yaml` also supplies the
mathematical planner, camera topic and expected mark count. MoveIt currently
plans against the default scene. The task server explicitly rejects MoveIt
goals when those settings differ from the defaults.

An invalid task file prevents the server from starting. The simulation may
still launch and hold position. Read the startup diagnostic and fix the
file before submitting goals.

## Cancellation and ownership

Cancel the inspection goal through a ROS action client using its goal handle.
Since the server permits only one owner, the CLI can request cancellation
of the active inspection goal with

```bash
ros2 service call /mrp/inspect/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
```
The server terminates the active planner process, requests cancellation on
the trajectory action, checks the cancellation response and waits for each
affected goal to reach a terminal status. It then verifies valid, fresh
feedback from all seven arm joints with measured speeds below 0.04 rad/s for
100 ms of simulation time. It reports a canceled goal only after holding
is confirmed. If holding cannot be confirmed, it aborts with the diagnostic and rejects
subsequent inspection goals until an operator restores the controller and
restarts the task server.

A second inspection goal is rejected until the first finishes or its
cancellation cleanup completes. Ownership applies to this inspection action.
Direct planner clients must not issue commands on the same domain during a
task. The stop request targets all goals on the shared trajectory action.
A task failure stops execution at the failed state and does not automatically
retreat. Recovery policies will be developed separately.

The ROS entry point keeps the `/mrp/inspect` contract and ROS connections in
`ros2/description/inspection.py`. `InspectionRunner` owns task progression,
retry evidence, cancellation, and safe-hold ordering. The Mathematical and
MoveIt process lifecycles are handled by separate adapters in
`ros2/description/planner_adapters.py`. Integration tests exercise the public
action in `tests/ros2/test_inspection.py`.

## Docker

Both images contain the task server. The MoveIt image can execute its own
planner. Use two terminals against the same container because networking is
disabled in Compose.

```bash
docker compose run --rm --name mrp-task moveit bash -c 'cd /opt/mrp/ros2 && exec pixi run --locked ros2 launch simulation.launch.py task:=true gui:=true rviz:=true'
```

In the other terminal, request the task.

```bash
docker exec -w /opt/mrp/ros2 mrp-task pixi run --locked bash -c "source install/setup.bash && ros2 action send_goal /mrp/inspect mrp_interfaces/action/Inspect '{task: flange_inspection, mode: moveit}' --feedback"
```

For a mathematical-only container, substitute the `mathematical` Compose
service and request `mode: mathematical`.

## Reproduce the checks

```bash
.venv/bin/python -m unittest tests.test_task_machine
cd ros2
ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MUJOCO_GL=egl pixi run --locked bash -c 'source install/setup.bash && python -m unittest discover -s ../tests/ros2 -p test_inspection.py'
```

The action test verifies all six feedback states, each installed planner,
rejection of a planner absent from the image,
return home, observable capture results, rejection of an overlapping owner,
an invalid mode, cancellation during approach followed by reuse, a planner
failure with confirmed holding, and an approach timeout with confirmed
holding. Controlled ROS fixtures also verify
rejected trajectory cancellation, malformed feedback and stale feedback.
Each causes an aborted task and prevents a new owner after an unconfirmed stop. Transition checks independently
reject cycles, invalid timeouts and duplicate YAML keys. All test files
remain under `tests/`.

The integration tests first send an empty, invalid inspection goal and wait
for its rejection. This confirms the DDS goal request and reply paths are both
ready before the test submits its first motion command.

## Measured joint feedback

The Mathematical and MoveIt execution paths use the same measured-state
validator before planning. It checks matching joint-name, position, and
velocity arrays; required arm joints; finite positions and velocities; and
the joint-state timestamp against `/clock`. A sample is fresh when it is no
more than 0.25 simulated seconds old. Missing, duplicated, malformed, future,
or stale feedback is rejected. Each caller waits for a fresh sample or reports
failure at its existing deadline; neither caller substitutes a partial or
previous sample. Inspection-specific stop-service readiness and safe-hold
checks remain in the inspection server.

Run the measured-state behavior tests in the locked Jazzy environment from
`ros2/`:

```bash
pixi run --locked bash -c 'source install/setup.bash && python -m unittest discover -s ../tests/ros2 -p test_measured_state.py'
```
