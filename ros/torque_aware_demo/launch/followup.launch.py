"""The grid, the dense torque check and the timing on the held-out test
queries (see docs/grid_preregistration.md); with tool:=interpolation_diagnosis,
the comparison of output variants under the controller's interpolation;
with tool:=probing_comparison, how the controller recheck should probe;
with tool:=overhead_decomposition, where the plugin's duration over
TOTG comes from, factor by factor.

    ros2 launch torque_aware_demo followup.launch.py run_tag:=run_1 output_dir:=/tmp/f

Needs joint_trajectory_controller installed at build time: the dense
check calls its interpolation code.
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
    parameters = {
        "robot_description": common.robot_description(),
        "robot_description_semantic": common.robot_description_semantic(),
        "scenarios_yaml": common.config("scenarios.yaml"),
        "queries_yaml": common.config("test_queries.yaml"),
        "output_dir": LaunchConfiguration("output_dir").perform(context),
        "run_tag": LaunchConfiguration("run_tag").perform(context),
        "dump_dir": LaunchConfiguration("dump_dir").perform(context),
        "ompl_seed": int(LaunchConfiguration("ompl_seed").perform(context)),
        "allowed_planning_time": 5.0,
        "planning_attempts": 1,
    }
    parameters.update(common.torque_parameters("torque_aware"))
    return [
        Node(
            package="torque_aware_demo",
            executable=LaunchConfiguration("tool").perform(context),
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
            DeclareLaunchArgument("output_dir", default_value="/tmp/torque_aware_followup"),
            DeclareLaunchArgument("run_tag", default_value="run"),
            DeclareLaunchArgument("dump_dir", default_value=""),
            DeclareLaunchArgument("tool", default_value="followup_experiments"),
            DeclareLaunchArgument("ompl_seed", default_value="20261212"),
            OpaqueFunction(function=setup),
        ]
    )
