# Project notebooks

Use the MRP — ROS 2 Jazzy kernel in VS Code. The notebooks combine equations,
explanations and executable checks of the robot mathematics.

| Notebook | Purpose |
| --- | --- |
| [STABILITY](STABILITY.ipynb) | Verify wrist pose tolerances and gravity compensation |
| [QUINTIC](QUINTIC.ipynb) | Derive smooth trajectories and verify their derivatives |
| [STATIC_CELL](STATIC_CELL.ipynb) | Verify obstacle positions and frame transforms |
| [SPLINE_CHECK](SPLINE_CHECK.ipynb) | Verify trajectory limit rejection |
| [MODEL_CONSISTENCY](MODEL_CONSISTENCY.ipynb) | Run the ROS model consistency and regression suite |

From the repository root, install the locked environment and register the kernel.

```bash
pixi install --manifest-path ros2/pixi.toml --locked
pixi run --manifest-path ros2/pixi.toml --locked python -m ipykernel install --user --name mrp-jazzy --display-name "MRP — ROS 2 Jazzy"
```

Open a notebook in VS Code, choose Select Kernel, then MRP — ROS 2 Jazzy
and Run All. The model consistency notebook launches the full ROS test suite
and takes longer. Keep its ROS domain 69 free of other simulations.

If VS Code asks to install ipykernel or cannot import rclpy, check the selected
interpreter. Use `ros2/.pixi/envs/default/bin/python` from this checkout.
The standalone `.venv` and system Python do not include the ROS dependencies.
The locked ROS environment includes ipykernel, so the installation command
above restores notebook support after recreating the environment.

The kernel uses the project ROS environment, which supplies MuJoCo, NumPy,
ROS message types and ipykernel. Register it again if you move the checkout.
