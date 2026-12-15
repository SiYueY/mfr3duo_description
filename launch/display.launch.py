"""Display a selected, pre-generated MFR3Duo robot description."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription


def setup(context):
    root = Path(get_package_share_directory("mfr3duo_description"))
    configuration = LaunchConfiguration("configuration").perform(context)
    if configuration not in ("base", "vision_kit"):
        raise ValueError(f"Unsupported configuration: {configuration}")
    description = (root / "urdf" / f"mfr3duo_{configuration}.urdf").read_text()
    gui = LaunchConfiguration("gui")
    state = yaml.safe_load((root / "config/reference_state.yaml").read_text())[
        "reference_state"
    ][configuration]
    zeros = {"zeros." + name: float(value) for name, value in state.items()}
    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": description}],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(root / "rviz/mfr3duo.rviz")],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ]
    if LaunchConfiguration("publish_joint_states").perform(context) == "true":
        nodes.extend(
            [
                Node(
                    package="joint_state_publisher_gui",
                    executable="joint_state_publisher_gui",
                    condition=IfCondition(gui),
                    parameters=[zeros],
                    output="screen",
                ),
                Node(
                    package="joint_state_publisher",
                    executable="joint_state_publisher",
                    condition=UnlessCondition(gui),
                    parameters=[zeros],
                    output="screen",
                ),
            ]
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "configuration",
                default_value="vision_kit",
                choices=["base", "vision_kit"],
            ),
            DeclareLaunchArgument(
                "gui", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "rviz", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "publish_joint_states",
                default_value="true",
                choices=["true", "false"],
                description="Publish local joint states; disable for an external source",
            ),
            OpaqueFunction(function=setup),
        ]
    )
