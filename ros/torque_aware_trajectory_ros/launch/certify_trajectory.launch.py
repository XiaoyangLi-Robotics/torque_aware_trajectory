"""The certification service on its own, with the demo arm.

    ros2 launch torque_aware_trajectory_ros certify_trajectory.launch.py

The defaults are the arm the library was aligned against: the library's
own URDF, its limits file and its per-link inertia file, the same three the
MoveIt plugin uses in the demo.

For another arm, give urdf, limits_yaml and inertia_yaml together, and
end_effector_link if it carries anything:

    ros2 launch torque_aware_trajectory_ros certify_trajectory.launch.py \\
      urdf:=my_arm.urdf limits_yaml:=my_limits.yaml inertia_yaml:=urdf \\
      end_effector_link:=tool0 payload_kg:=3.0

inertia_yaml:=urdf means the inertias in the URDF. An urdf without limits
or without an inertia source is refused here, before anything starts:
the defaults are the KUKA's, and names alone do not always give that
away -- another arm of the same family can use the same names and be a
different robot.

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
import yaml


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


def kuka_config(package, name):
    return os.path.join(library_share(package), "config", name)


def kuka_urdf(package):
    return os.path.join(library_share(package), "models", "kuka_iiwa",
                        "model.urdf")


def numbers(context, name, count):
    """A list argument as a parameter, or nothing if it was not given."""
    text = LaunchConfiguration(name).perform(context)
    if not text:
        return {}
    try:
        values = [float(value) for value in yaml.safe_load(text)]
    except (TypeError, ValueError, yaml.YAMLError):
        values = []
    if len(values) != count:
        raise RuntimeError(f"{name} has to be a list of {count} numbers, "
                           f"such as [{', '.join(['0.0'] * count)}], not "
                           f"{text}")
    return {name: values}


def setup(context, *args, **kwargs):
    package = get_package_share_directory("torque_aware_trajectory_ros")
    urdf = LaunchConfiguration("urdf").perform(context)
    limits = LaunchConfiguration("limits_yaml").perform(context)
    inertia = LaunchConfiguration("inertia_yaml").perform(context)
    link = LaunchConfiguration("end_effector_link").perform(context)
    for name, path in (("urdf", urdf), ("limits_yaml", limits),
                       ("inertia_yaml", "" if inertia == "urdf" else inertia)):
        if path and not os.path.isfile(path):
            raise RuntimeError(f"{name}: no such file: {path}")
    if os.path.samefile(urdf, kuka_urdf(package)):
        limits = limits or kuka_config(package, "kuka_iiwa_limits.yaml")
        inertia = inertia or kuka_config(package,
                                         "kuka_iiwa_pybullet_inertia.yaml")
        link = link or "lbr_iiwa_link_7"
    elif not limits:
        raise RuntimeError(
            f"urdf is {urdf}, but no limits_yaml was given for it. The "
            "default limits are the KUKA LBR iiwa 7 R800's; give this arm's "
            "own as limits_yaml:=<file>")
    elif not inertia:
        raise RuntimeError(
            f"urdf is {urdf}, but nothing says where its inertias come from. "
            "The default file is the KUKA LBR iiwa 7 R800's; give "
            "inertia_yaml:=urdf to use the ones in the URDF, or "
            "inertia_yaml:=<file> for this arm's own")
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
                    "end_effector_link": link,
                    "payload_kg": float(
                        LaunchConfiguration("payload_kg").perform(context)),
                    **numbers(context, "payload_offset_m", 3),
                    **numbers(context, "payload_inertia_per_kg_m2", 6),
                    "controller_recheck": LaunchConfiguration(
                        "controller_recheck").perform(context) == "true",
                },
            ],
        )
    ]


def generate_launch_description():
    package = get_package_share_directory("torque_aware_trajectory_ros")
    return LaunchDescription([
        DeclareLaunchArgument(
            "urdf",
            default_value=kuka_urdf(package),
            description="the arm to certify against; another arm's needs "
                        "limits_yaml and inertia_yaml too"),
        DeclareLaunchArgument(
            "limits_yaml", default_value="",
            description="the arm's torque and velocity limits by joint "
                        "name, in the format of the library's "
                        "config/kuka_iiwa_limits.yaml, which is the default "
                        "for the default urdf"),
        DeclareLaunchArgument(
            "inertia_yaml", default_value="",
            description="where the arm's inertias come from: the word urdf "
                        "for the ones in the URDF, or a file of per-link "
                        "inertias, of which the library's "
                        "config/kuka_iiwa_pybullet_inertia.yaml is the "
                        "default for the default urdf"),
        DeclareLaunchArgument(
            "end_effector_link", default_value="",
            description="the link the payload is fixed to; lbr_iiwa_link_7 "
                        "for the default urdf"),
        DeclareLaunchArgument(
            "payload_kg", default_value="7.0",
            description="mass at the end effector, in kg"),
        DeclareLaunchArgument(
            "payload_offset_m", default_value="",
            description="the payload's centre of mass in the frame of "
                        "end_effector_link; [0.0, 0.0, 0.05] if not given"),
        DeclareLaunchArgument(
            "payload_inertia_per_kg_m2", default_value="",
            description="the payload's inertia about that point for each "
                        "kilogram, as [ixx, iyy, izz, ixy, ixz, iyz]; a "
                        "point mass if not given"),
        DeclareLaunchArgument(
            "controller_recheck", default_value="true",
            description="also judge the motion joint_trajectory_controller "
                        "executes between the points; read at startup"),
        OpaqueFunction(function=setup),
    ])
