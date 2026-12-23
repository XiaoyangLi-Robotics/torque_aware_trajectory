"""What both launch files need: the URDF, the SRDF, and where the
library's own configuration files ended up.

Kept out of the launch files themselves so that the demo and the
comparison tool cannot drift into describing two different robots.
"""
import os

from ament_index_python.packages import get_package_share_directory

DEMO = get_package_share_directory("torque_aware_demo")
WRAPPER = get_package_share_directory("torque_aware_trajectory_ros")


def read(path):
    with open(path, "r", encoding="utf-8") as handle:
        return handle.read()


def config(name):
    return os.path.join(DEMO, "config", name)


def robot_description():
    """The generated URDF: package:// meshes, the published joint
    limits, and a mock ros2_control system. See
    cmake/generate_demo_inputs.cmake for what was changed and why."""
    return read(os.path.join(DEMO, "models", "kuka_iiwa", "model.urdf"))


def robot_description_semantic():
    # The wrapper package's SRDF, not a second copy: one definition of
    # what "manipulator" means.
    return read(os.path.join(WRAPPER, "config", "kuka_iiwa.srdf"))


def torque_parameters(namespace):
    """Which arm it is: the two paths the YAML cannot know, because they
    depend on where the library was installed, and the link the payload
    is fixed to."""
    return {
        f"{namespace}.limits_yaml": config("kuka_iiwa_limits.yaml"),
        f"{namespace}.inertia_yaml": config("kuka_iiwa_pybullet_inertia.yaml"),
        f"{namespace}.end_effector_link": "lbr_iiwa_link_7",
    }
