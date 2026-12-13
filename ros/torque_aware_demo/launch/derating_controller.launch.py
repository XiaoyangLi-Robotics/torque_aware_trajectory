"""The derating comparison judged on the controller's interpolation;
see docs/derating_controller_preregistration.md.

    ros2 launch torque_aware_demo derating_controller.launch.py mode:=tune output_dir:=/tmp/d
    ros2 launch torque_aware_demo derating_controller.launch.py mode:=test \
        coefficients_yaml:=/tmp/d/coefficients.yaml run_tag:=run_1 output_dir:=/tmp/d

Tuning reads the 60 recorded challenging queries; testing reads the
held-out ones in config/test_queries.yaml.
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
    mode = LaunchConfiguration("mode").perform(context)
    queries = "queries.yaml" if mode == "tune" else "test_queries.yaml"
    # Exploratory, not pre-registered: lets mode:=test time a different
    # query file, e.g. the tuning set replanned, with the frozen factors.
    queries = LaunchConfiguration("queries").perform(context) or queries
    parameters = {
        "robot_description": common.robot_description(),
        "robot_description_semantic": common.robot_description_semantic(),
        "mode": mode,
        "scenarios_yaml": common.config("scenarios.yaml"),
        "queries_yaml": common.config(queries),
        "coefficients_yaml": LaunchConfiguration("coefficients_yaml").perform(context),
        "output_dir": LaunchConfiguration("output_dir").perform(context),
        "run_tag": LaunchConfiguration("run_tag").perform(context),
        "ompl_seed": int(LaunchConfiguration("ompl_seed").perform(context)),
        "allowed_planning_time": 5.0,
        "planning_attempts": 1,
    }
    parameters.update(common.torque_parameters("torque_aware"))
    return [
        Node(
            package="torque_aware_demo",
            executable="derating_controller",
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
            DeclareLaunchArgument("mode"),
            DeclareLaunchArgument("output_dir", default_value="/tmp/torque_aware_derating_controller"),
            DeclareLaunchArgument("coefficients_yaml", default_value=""),
            DeclareLaunchArgument("run_tag", default_value="run"),
            DeclareLaunchArgument("queries", default_value=""),
            DeclareLaunchArgument("ompl_seed", default_value="20261212"),
            OpaqueFunction(function=setup),
        ]
    )
