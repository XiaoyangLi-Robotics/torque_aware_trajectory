"""The certification service on its own, with the demo arm.

    ros2 launch torque_aware_trajectory_ros certify_trajectory.launch.py

Nothing here is specific to the KUKA: point robot_description at
another URDF and give that arm's limits, and the service certifies
that one. The defaults are the arm the library was aligned against.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def read(path):
    with open(path, encoding="utf-8") as handle:
        return handle.read()


def generate_launch_description():
    package = get_package_share_directory("torque_aware_trajectory_ros")
    # The model travels with the library, not with this package: the
    # library installs it under share/torque_aware.
    library_share = os.path.join(
        os.path.dirname(os.path.dirname(package)), "torque_aware")
    default_urdf = os.path.join(
        library_share, "models", "kuka_iiwa", "model.urdf")

    urdf = DeclareLaunchArgument(
        "urdf", default_value=default_urdf,
        description="the arm to certify against")
    payload = DeclareLaunchArgument(
        "payload_kg", default_value="7.0",
        description="mass at the end effector, in kg")

    return LaunchDescription([
        urdf,
        payload,
        Node(
            package="torque_aware_trajectory_ros",
            executable="certify_trajectory_node",
            name="torque_certifier",
            output="screen",
            parameters=[
                os.path.join(package, "config", "torque_certification.yaml"),
                {
                    "robot_description": read(default_urdf),
                    "payload_kg": LaunchConfiguration("payload_kg"),
                },
            ],
        ),
    ])
