# Panda model consistency

Run from the repository root after installing the [simulation dependencies](REGRESSION_BASELINE.md)
and [Jazzy environment](ROS2_JAZZY.md). The check requires the pinned model submodule.
It runs headlessly using localhost domain 69. Stop other publishers on that domain first.

```bash
cd ros2
pixi run --locked test-description
```

The default simulation interpreter is `.venv/bin/python` in the repository root.
Set `MRP_SIM_PYTHON` to an absolute path for another environment.
The mathematical CI job runs the same tests with the container's simulation interpreter.

## What is checked

- Compare the ordered arm joints, local axes, joint origin translations and angular
  limits with the compiled model. Check the configured bindings and frame inventory.
- Compare SRDF disabled pairs with explicit MuJoCo exclusions, welded bodies and
  welded parent filtering, body masks and explicit geometry pairs. The world-welded base has an explicit exclusion with link1.
  This checks robot self-contact policy. It does not verify mesh shapes, environment
  collisions or collision-free planning.
- Read live transforms from ROS robot_state_publisher and independently call
  MuJoCo forward kinematics at the same joint positions. Compare every non-base
  robot frame including the open fingers and both cameras. In this cell link0
  coincides with the MuJoCo world. States include home, inspection and five
  joint-limit samples from Python Random seed 1207. Samples are never executed.
- Inject a 1 mm hand displacement into the ROS description in memory. The test
  requires a failure at home/hand. Other tests change an axis, a limit, a link
  dimension and a contact exclusion. Source assets remain unchanged.

## Error calculation

Subtract the two positions in the base frame. The Euclidean length of that
difference in metres multiplied by 1000 gives the error in millimetres.
MuJoCo's mju_mat2Quat converts its rotation matrix into a unit quaternion.
mju_subQuat returns the relative rotation vector, whose length is the shortest
rotation angle in radians. Multiplying by 180/π converts that angle to degrees.
Each frame must satisfy both limits, 0.1 mm and 0.1 degrees, inclusively.

[Run the verification notebook](MODEL_CONSISTENCY.ipynb) to reproduce the maxima.
