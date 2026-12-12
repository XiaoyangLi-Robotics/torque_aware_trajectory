"""Times every recorded query both ways and writes out what the plots
are drawn from. No robot, no RViz, no controllers: this is the
measurement, not the demonstration.

    ros2 launch torque_aware_demo compare.launch.py output_dir:=/tmp/out
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402


def setup(context, *args, **kwargs):
    output_dir = LaunchConfiguration("output_dir").perform(context)
    parameters = {
        "robot_description": common.robot_description(),
        "robot_description_semantic": common.robot_description_semantic(),
        "scenarios_yaml": common.config("scenarios.yaml"),
        "queries_yaml": common.config("queries.yaml"),
        "output_dir": output_dir,
        "selection_payload_kg": 7.0,
        "plot_payloads_kg": [0.0, 7.0],
        "ompl_seed": int(LaunchConfiguration("ompl_seed").perform(context)),
        "allowed_planning_time": 5.0,
        "planning_attempts": 1,
    }
    parameters.update(common.torque_parameters("torque_aware"))
    parameters.update(common.torque_parameters("torque_aware_plain"))
    return [
        Node(
            package="torque_aware_demo",
            executable="compare_time_parameterization",
            output="screen",
            parameters=[
                parameters,
                common.config("ompl_raw.yaml"),
                common.config("joint_limits.yaml"),
                common.config("kinematics.yaml"),
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("output_dir", default_value="/tmp/torque_aware_demo"),
            # Fixed, so that which query the rule picks is a property of
            # the rule and not of the clock.
            DeclareLaunchArgument("ompl_seed", default_value="20261212"),
            OpaqueFunction(function=setup),
        ]
    )
