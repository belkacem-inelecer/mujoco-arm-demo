"""Launch one MuJoCo cell with the selected YAML configuration."""

import os
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import (
    AndSubstitution,
    EqualsSubstitution,
    IfElseSubstitution,
    LaunchConfiguration,
)
from launch_ros.actions import Node


def generate_launch_description():
    """Launch the simulated cell and its configured ros2_control components."""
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
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=str(root / "config/defaults.yaml"),
                description="Absolute path to a full or partial YAML configuration",
            ),
            DeclareLaunchArgument("task", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument(
                "task_config", default_value=str(root / "config/inspection.yaml")
            ),
            ExecuteProcess(
                cmd=[
                    "bash",
                    "-c",
                    'source install/setup.bash && exec python -m description.inspection --task "$1" --config "$2"',
                    "inspection",
                    LaunchConfiguration("task_config"),
                    LaunchConfiguration("config"),
                ],
                condition=IfCondition(LaunchConfiguration("task")),
                cwd=str(root / "ros2"),
                output="screen",
            ),
            DeclareLaunchArgument(
                "control", default_value=LaunchConfiguration("task"), choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "controller",
                default_value=IfElseSubstitution(
                    EqualsSubstitution(LaunchConfiguration("task"), "true"), "trajectory", "arm"
                ),
                choices=["arm", "trajectory"],
            ),
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                condition=control,
                additional_env=overlay,
                parameters=[params],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                condition=control,
                arguments=["feedback", driver, "--param-file", params],
                output="screen",
            ),
            ExecuteProcess(
                cmd=[sys.executable, "-m", "description.trajectory"],
                condition=IfCondition(AndSubstitution(LaunchConfiguration("control"), trajectory)),
                cwd=str(root / "ros2"),
                output="screen",
            ),
            DeclareLaunchArgument("gui", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
            ExecuteProcess(
                cmd=[
                    "bash",
                    "-c",
                    'if [ "$1" = true ]; then source "$2/install/setup.bash" || exit 1; fi; shift 2; exec "$@"',
                    "cell",
                    LaunchConfiguration("task"),
                    str(root / "ros2"),
                    sys.executable,
                    "-m",
                    "shared.simulation.ros_cell",
                    "--task",
                    LaunchConfiguration("task"),
                    "--control",
                    LaunchConfiguration("control"),
                    "--config",
                    LaunchConfiguration("config"),
                    "--gui",
                    LaunchConfiguration("gui"),
                    "--rviz",
                    LaunchConfiguration("rviz"),
                ],
                cwd=str(root),
                additional_env=env,
                output="screen",
            ),
        ]
    )
