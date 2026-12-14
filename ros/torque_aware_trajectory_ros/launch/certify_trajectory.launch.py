"""The certification service on its own, with the demo arm.

    ros2 launch torque_aware_trajectory_ros certify_trajectory.launch.py

Nothing here is specific to the KUKA: point urdf at another arm's URDF,
give that arm's limits, and the service certifies that one. The
defaults are the arm the library was aligned against: the library's own
URDF and its per-link inertia file, the same two the MoveIt plugin uses
in the demo.

Parameters other than payload_kg, controller_recheck included, are read
when the node starts; change them here, or in
config/torque_certification.yaml, and start it again.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def read(path):
    with open(path, encoding="utf-8") as handle:
        return handle.read()


def library_share(package):
    """Where the library installed its model and configuration.

    The library is a plain CMake project installed in a prefix of its
    own, not beside this package, so it cannot be found from this
    package's share directory. The build records where it found it."""
    with open(os.path.join(package, "torque_aware_share.txt"),
              encoding="utf-8") as handle:
        return handle.read().strip()


def setup(context, *args, **kwargs):
    package = get_package_share_directory("torque_aware_trajectory_ros")
    urdf = LaunchConfiguration("urdf").perform(context)
    inertia = LaunchConfiguration("inertia_yaml").perform(context)
    for name, path in (("urdf", urdf), ("inertia_yaml", inertia)):
        if path and not os.path.isfile(path):
            raise RuntimeError(f"{name}: no such file: {path}")
    return [
        Node(
            package="torque_aware_trajectory_ros",
            executable="certify_trajectory_node",
            name="torque_certifier",
            output="screen",
            parameters=[
                os.path.join(package, "config", "torque_certification.yaml"),
                {
                    "robot_description": read(urdf),
                    "inertia_yaml": inertia,
                    "payload_kg": float(
                        LaunchConfiguration("payload_kg").perform(context)),
                    "controller_recheck": LaunchConfiguration(
                        "controller_recheck").perform(context) == "true",
                },
            ],
        )
    ]


def generate_launch_description():
    package = get_package_share_directory("torque_aware_trajectory_ros")
    share = library_share(package)
    return LaunchDescription([
        DeclareLaunchArgument(
            "urdf",
            default_value=os.path.join(share, "models", "kuka_iiwa",
                                       "model.urdf"),
            description="the arm to certify against"),
        DeclareLaunchArgument(
            "inertia_yaml",
            default_value=os.path.join(share, "config",
                                       "kuka_iiwa_pybullet_inertia.yaml"),
            description="per-link inertias to use instead of the URDF's; "
                        "empty to trust the URDF"),
        DeclareLaunchArgument(
            "payload_kg", default_value="7.0",
            description="mass at the end effector, in kg"),
        DeclareLaunchArgument(
            "controller_recheck", default_value="true",
            description="also judge the motion joint_trajectory_controller "
                        "executes between the points; read at startup"),
        OpaqueFunction(function=setup),
    ])
