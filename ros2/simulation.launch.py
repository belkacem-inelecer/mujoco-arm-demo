"""Launch one MuJoCo cell with the selected YAML configuration."""
import os
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    env = {}
    if not os.environ.get("DISPLAY") and "MUJOCO_GL" not in os.environ:
        env["MUJOCO_GL"] = "egl"
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("config", default_value=str(root / "config/defaults.yaml"),
                              description="Absolute path to a full or partial YAML configuration"),
        ExecuteProcess(cmd=[sys.executable, "-m", "shared.simulation.ros_cell",
                            "--config", LaunchConfiguration("config"),
                            "--gui", LaunchConfiguration("gui"),
                            "--rviz", LaunchConfiguration("rviz")],
                       cwd=str(root), additional_env=env, output="screen"),
    ])
