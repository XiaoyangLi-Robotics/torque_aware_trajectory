"""The whole thing running at once: move_group with OMPL RRTConnect and
the torque-aware time parameterization in its pipeline, a planning
scene with the recorded obstacles, ros2_control driving mock hardware,
and RViz.

    ros2 launch torque_aware_demo demo.launch.py
    ros2 launch torque_aware_demo demo.launch.py rviz:=false run:=true

With run:=true the driver starts too, and the arm moves through each
scene unloaded and then carrying 7 kg. Without it, move_group sits
there and you can drive it yourself.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
import common  # noqa: E402


def setup(context, *args, **kwargs):
    urdf = common.robot_description()
    srdf = common.robot_description_semantic()
    description = {"robot_description": urdf}
    semantic = {"robot_description_semantic": srdf}

    move_group_parameters = {
        **description,
        **semantic,
        **common.torque_parameters("ompl"),
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "publish_robot_description_semantic": True,
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "allow_trajectory_execution": True,
        "trajectory_execution.allowed_execution_duration_scaling": 2.0,
        "trajectory_execution.allowed_goal_duration_margin": 1.0,
        "trajectory_execution.allowed_start_tolerance": 0.02,
    }

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            move_group_parameters,
            common.config("ompl_planning.yaml"),
            common.config("joint_limits.yaml"),
            common.config("kinematics.yaml"),
            common.config("moveit_controllers.yaml"),
        ],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="log",
        parameters=[description],
    )

    # The URDF carries the ros2_control block, so the controller
    # manager reads the same description as everything else.
    controllers = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[description, common.config("ros2_controllers.yaml")],
    )

    def spawner(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager"],
            output="screen",
        )

    broadcaster = spawner("joint_state_broadcaster")
    arm_controller = spawner("manipulator_controller")

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", os.path.join(common.DEMO, "rviz", "demo.rviz")],
        parameters=[description, semantic,
                    common.config("kinematics.yaml")],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    driver = Node(
        package="torque_aware_demo",
        executable="run_demo",
        output="screen",
        parameters=[
            # MoveGroupInterface builds its own RobotModel rather than
            # asking move_group for one, so the driver needs the same
            # description, SRDF and solver as everybody else.
            description,
            semantic,
            common.config("kinematics.yaml"),
            common.config("joint_limits.yaml"),
            {
                "scenarios_yaml": common.config("scenarios.yaml"),
                "demo_queries_yaml": common.config("demo_queries.yaml"),
                "payloads_kg": [0.0, 7.0],
                "dwell_s": float(LaunchConfiguration("dwell").perform(context)),
                "allowed_planning_time": 5.0,
                "planning_attempts": 1,
            }
        ],
        condition=IfCondition(LaunchConfiguration("run")),
    )

    return [
        robot_state_publisher,
        controllers,
        move_group,
        rviz,
        broadcaster,
        # The arm controller only loads once the broadcaster is up,
        # otherwise it claims interfaces nobody is publishing yet.
        RegisterEventHandler(
            OnProcessExit(target_action=broadcaster,
                          on_exit=[arm_controller])),
        # And the driver only once everything is listening. A race here
        # shows up as "move_group is not answering", which looks like a
        # bug in the node rather than in the launch order.
        RegisterEventHandler(
            OnProcessExit(target_action=arm_controller,
                          on_exit=[TimerAction(period=4.0,
                                               actions=[driver])])),
        # With run:=true the whole thing is a one-shot: when the driver
        # is finished there is nothing left to wait for, so bring the
        # rest down rather than leaving move_group and RViz running.
        RegisterEventHandler(
            OnProcessExit(target_action=driver,
                          on_exit=[EmitEvent(event=Shutdown(
                              reason="the demo has finished"))])),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("run", default_value="false"),
            DeclareLaunchArgument("dwell", default_value="1.5"),
            OpaqueFunction(function=setup),
        ]
    )
