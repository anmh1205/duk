"""Publish one geometrically closed cut-loop pose to TF and optionally RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from duk_description.kinematic_description import build_kinematic_description
from duk_description.preview import DEFAULT_PREVIEW_ANGLE_DEG


def start(context):
    geometry = LaunchConfiguration("geometry").perform(context)
    q_deg = float(LaunchConfiguration("q_deg").perform(context))
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    urdf = build_kinematic_description(geometry, q_deg)
    actions = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace="duk/kinematics",
            parameters=[
                {
                    "robot_description": ParameterValue(urdf, value_type=str),
                    "use_sim_time": False,
                }
            ],
            output="screen",
        ),
    ]
    if gui:
        share = Path(get_package_share_directory("duk_description"))
        viewer = Node(
            package="rviz2",
            executable="rviz2",
            name="kinematic_rviz",
            arguments=["-d", str(share / "config/kinematics.rviz")],
            output="screen",
        )
        actions.extend(
            [
                viewer,
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=viewer, on_exit=[Shutdown(reason="RViz closed")]
                    )
                ),
            ]
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "geometry",
                default_value="/workspace/robot/config/physical/duk_leg_geometry.json",
            ),
            DeclareLaunchArgument(
                "q_deg", default_value=str(DEFAULT_PREVIEW_ANGLE_DEG)
            ),
            DeclareLaunchArgument("gui", default_value="true"),
            OpaqueFunction(function=start),
        ]
    )
