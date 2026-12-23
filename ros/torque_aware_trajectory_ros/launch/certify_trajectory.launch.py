"""The certification service on its own, with the demo arm.

    ros2 launch torque_aware_trajectory_ros certify_trajectory.launch.py

The defaults are the arm the library was aligned against: the library's
own URDF, its limits file and its per-link inertia file, the same three the
MoveIt plugin uses in the demo.

For another arm, give urdf and limits_yaml together. An urdf without
limits is refused here, before anything starts: the limits would be the
KUKA's, and joint names alone do not always give that away -- another
arm of the same family can use the same names and be a different robot.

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


def kuka_limits(package):
    return os.path.join(library_share(package), "config",
                        "kuka_iiwa_limits.yaml")


def kuka_urdf(package):
    return os.path.join(library_share(package), "models", "kuka_iiwa",
                        "model.urdf")


def setup(context, *args, **kwargs):
    package = get_package_share_directory("torque_aware_trajectory_ros")
    urdf = LaunchConfiguration("urdf").perform(context)
    limits = LaunchConfiguration("limits_yaml").perform(context)
    inertia = LaunchConfiguration("inertia_yaml").perform(context)
    for name, path in (("urdf", urdf), ("limits_yaml", limits),
                       ("inertia_yaml", inertia)):
        if path and not os.path.isfile(path):
            raise RuntimeError(f"{name}: no such file: {path}")
    if not limits:
        if os.path.samefile(urdf, kuka_urdf(package)):
            limits = kuka_limits(package)
        else:
            raise RuntimeError(
                f"urdf is {urdf}, but no limits_yaml was given for it. The "
                "default limits are the KUKA LBR iiwa 7 R800's; give this "
                "arm's own as limits_yaml:=<file>")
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
                    "limits_yaml": limits,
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
            default_value=kuka_urdf(package),
            description="the arm to certify against; another arm's needs "
                        "limits_yaml too"),
        DeclareLaunchArgument(
            "limits_yaml", default_value="",
            description="the arm's torque and velocity limits by joint "
                        "name, in the format of the library's "
                        "config/kuka_iiwa_limits.yaml, which is the default "
                        "for the default urdf"),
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
