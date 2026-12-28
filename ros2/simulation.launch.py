"""Launch one MuJoCo cell with the selected YAML configuration."""
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("config", default_value=str(root / "config/defaults.yaml"),
                              description="Absolute path to a full or partial YAML configuration"),
        ExecuteProcess(cmd=[sys.executable, "-m", "shared.simulation.ros_cell",
                            "--config", LaunchConfiguration("config"),
                            "--gui", LaunchConfiguration("gui"),
                            "--rviz", LaunchConfiguration("rviz")],
                       cwd=str(root), output="screen"),
    ])
