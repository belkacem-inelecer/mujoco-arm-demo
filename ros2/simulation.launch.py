"""Launch one MuJoCo cell with the selected YAML configuration."""
import os
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.substitutions import AndSubstitution, EqualsSubstitution, IfElseSubstitution, LaunchConfiguration


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    env = {}
    if not os.environ.get("DISPLAY") and "MUJOCO_GL" not in os.environ:
        env["MUJOCO_GL"] = "egl"
    control = IfCondition(LaunchConfiguration("control"))
    trajectory = EqualsSubstitution(LaunchConfiguration("controller"), "trajectory")
    driver = IfElseSubstitution(trajectory, "trajectory_driver", "arm")
    params = str(root / "ros2/description/controllers.yaml")
    prefix = root / "ros2/install/mrp_control"
    overlay = {"AMENT_PREFIX_PATH": str(prefix) + ":" + os.environ["AMENT_PREFIX_PATH"]}
    return LaunchDescription([
        DeclareLaunchArgument("control", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("controller", default_value="arm", choices=["arm", "trajectory"]),
        Node(package="controller_manager", executable="ros2_control_node", condition=control,
             additional_env=overlay, parameters=[params], output="screen"),
        Node(package="controller_manager", executable="spawner", condition=control,
             arguments=["feedback", driver, "--param-file", params], output="screen"),
        ExecuteProcess(cmd=[sys.executable, "-m", "description.trajectory"],
                       condition=IfCondition(AndSubstitution(LaunchConfiguration("control"), trajectory)),
                       cwd=str(root / "ros2"), output="screen"),
        DeclareLaunchArgument("gui", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("config", default_value=str(root / "config/defaults.yaml"),
                              description="Absolute path to a full or partial YAML configuration"),
        ExecuteProcess(cmd=[sys.executable, "-m", "shared.simulation.ros_cell",
                            "--control", LaunchConfiguration("control"),
                            "--config", LaunchConfiguration("config"),
                            "--gui", LaunchConfiguration("gui"),
                            "--rviz", LaunchConfiguration("rviz")],
                       cwd=str(root), additional_env=env, output="screen"),
    ])
