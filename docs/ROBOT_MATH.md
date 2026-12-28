# Robot math and camera frames

The equations use `W` for the MuJoCo world frame, `H` for the robot hand, `C` for the camera, and `I` for the pixel image. `q` is the joint position vector, `M` is the mass matrix, `h` collects gravity and velocity effects, and `τ` is generalized joint force.

## Planning the inspection motion

The [quintic generator](../workspaces/mathematical/trajectories/quintic.py) takes seven home angles in radians and the controller settings. Each segment uses its own clock from zero to `travel` seconds. Start the retreat only after inspection. The caller controls the wait between segments. ROS execution belongs to issue #20.

Open [the derivation and numerical checks](QUINTIC.ipynb) with a Python kernel using the project requirements and run all cells. From the repository root, run `python -m unittest tests.test_quintic` to repeat the endpoint and derivative tests.

With the default three-second travel and 1 ms sampling, both directions passed the notebook threshold of 1e-6. Maximum absolute differences were 1.89e-7 rad/s for velocity and 3.78e-7 rad/s² for acceleration.

## Robot and camera equations

| Topic | Equation or operation | Where it is in this project |
| --- | --- | --- |
| Forward kinematics | `T_WH = FK(q)` gives hand pose from joint positions. | MuJoCo updates poses through `mj_forward()` in [shared/models/panda.py](../shared/models/panda.py) and [camera utilities](../shared/vision/camera.py). Geometry and joints come from [panda.xml](https://github.com/google-deepmind/mujoco_menagerie/blob/c78175e250ba36b0c131b8886bdce64eb77bb22a/franka_emika_panda/panda.xml). |
| Inverse kinematics | Solve `FK(q) ≈ T_WH_target` for joint positions. | The [mathematical controller](../workspaces/mathematical/controllers/panda.py) uses preset joint targets. |
| Forward dynamics | `M(q) q̈ + h(q, q̇) = τ`. Given applied controls and forces, compute motion. | MuJoCo runs this during `mj_step()` in [shared/simulation/stepping.py](../shared/simulation/stepping.py). Actuators are defined in [panda.xml](https://github.com/google-deepmind/mujoco_menagerie/blob/c78175e250ba36b0c131b8886bdce64eb77bb22a/franka_emika_panda/panda.xml). |
| Inverse dynamics | `τ = M(q) q̈ + h(q, q̇)`. Given desired motion, compute required forces. | **Not used.** MuJoCo provides `mj_inverse()`. |
| Hand to wrist camera | `T_WC = T_WH T_HC`. Compose the hand pose with the camera mount pose. | The mount transform `T_HC` is specified in [scene builder](../shared/scenes/cell.py). MuJoCo updates the camera world pose. |
| World point to camera point | `p_C = R_WCᵀ (p_W − t_WC)`. | **No explicit conversion function.** MuJoCo provides camera position and rotation in `data.cam_xpos` and `data.cam_xmat`. |
| Camera point to pixel | In a conventional vision frame, `u = f_x X_C/Z_C + c_x` and `v = f_y Y_C/Z_C + c_y`. | MuJoCo renders the images in [camera utilities](../shared/vision/camera.py). The wrist field of view is in [scene builder](../shared/scenes/cell.py) and the external camera field of view is in [workcell geometry](../shared/scenes/cell_assets.xml). |
| Pixel and depth to world point | `p_W = R_WC [z K⁻¹ (u, v, 1)ᵀ] + t_WC`. Depth `z` or a known surface plane is required. | **Not implemented.** The current detector counts colored image regions only. |

## Symbol guide

- `W` means the MuJoCo world frame.
- `H` means the robot hand frame.
- `C` means the camera frame. The image frame uses pixel coordinates `(u, v)`.
- `A` and `B` are any two frames. `T_AB` transforms coordinates from frame B into frame A.
- `T` is a 3D pose transform containing rotation and translation. `T_WH_target` is the desired hand pose.
- `R_WC` is the camera orientation in the world frame. `R_WCᵀ` is its transpose, which reverses that rotation.
- `t_WC` is the camera position in the world frame.
- `p_W` is a point expressed in world coordinates. `p_C` is the same point expressed in camera coordinates.
- `X_C`, `Y_C`, and `Z_C` are the point's three camera coordinates. In the pixel equations, `Z_C` is depth along the optical axis.
- `u` and `v` are the horizontal and vertical pixel coordinates.
- `f_x` and `f_y` are focal lengths measured in pixels. `c_x` and `c_y` are the principal point coordinates, usually near the image center.
- `K` is the 3 × 3 camera intrinsic matrix built from `f_x`, `f_y`, `c_x`, and `c_y`. `K⁻¹` is its inverse.
- `z` is the measured or assumed depth of a pixel in the conventional camera frame.
- `q` is the vector of joint positions. `q̇` is joint velocity, and `q̈` is joint acceleration.
- `FK(q)` is the forward kinematics function that gives the hand pose from `q`.
- `M(q)` is the robot's mass matrix at joint position `q`.
- `h(q, q̇)` collects gravity and velocity dependent forces in the simplified dynamics equation.
- `τ` is the vector of generalized joint forces or torques, including effects of the actuators and contacts.

For a future grasp in this known scene, we can get the object’s 3D position (including height) from its MuJoCo geometry, or estimate depth `z` by intersecting an image ray with a known surface plane. The current RGB camera does not measure depth.

MuJoCo cameras use a graphics axis convention, so code that applies the pixel equations must also convert to the conventional vision axes. The dynamics equations are simplified summaries of MuJoCo's full model.
