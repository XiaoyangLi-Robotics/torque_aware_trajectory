"""The launch file's own rules, by launching it.

What the node refuses is test_service's subject. The launch file has
rules of its own, because its defaults are one particular arm's: another
arm's URDF must not be paired with the KUKA's limits or inertias, and
names alone do not always show that it is another arm.

ci/test.sh fails when this file did not run, so a machine without
launch_ros cannot pass by leaving it out.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import (EmitEvent, IncludeLaunchDescription,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
import pytest

# Nothing beyond this machine, and a domain of its own.
os.environ["ROS_DOMAIN_ID"] = str(1 + os.getpid() % 100)
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

PACKAGE = get_package_share_directory("torque_aware_trajectory_ros")
with open(os.path.join(PACKAGE, "torque_aware_share.txt"),
          encoding="utf-8") as handle:
    LIBRARY = handle.read().strip()
KUKA_URDF = os.path.join(LIBRARY, "models", "kuka_iiwa", "model.urdf")
KUKA_LIMITS = os.path.join(LIBRARY, "config", "kuka_iiwa_limits.yaml")
READY = "certify_trajectory ready"


class Outcome:
    """What came of one launch."""

    def __init__(self):
        self.ready = False
        self.exit_code = None  # the node's, when it left by itself
        self.started = False
        self.text = ""


@pytest.fixture
def launch(capfd):
    """Launch with these arguments; stop once the node is ready or gone."""

    def run(**arguments):
        outcome = Outcome()

        def on_output(event):
            outcome.started = True
            outcome.text += event.text.decode(errors="replace")
            if READY in outcome.text and not outcome.ready:
                outcome.ready = True
                return [EmitEvent(event=Shutdown(reason="ready"))]
            return None

        def on_exit(event, _context):
            outcome.started = True
            if not outcome.ready:
                outcome.exit_code = event.returncode
                return [EmitEvent(event=Shutdown(reason="the node left"))]
            return None

        service = LaunchService(argv=[])
        service.include_launch_description(LaunchDescription([
            RegisterEventHandler(OnProcessIO(on_stdout=on_output,
                                             on_stderr=on_output)),
            RegisterEventHandler(OnProcessExit(on_exit=on_exit)),
            TimerAction(period=30.0, actions=[
                EmitEvent(event=Shutdown(reason="neither ready nor gone"))]),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    PACKAGE, "launch", "certify_trajectory.launch.py")),
                launch_arguments=[(name, str(value))
                                  for name, value in arguments.items()]),
        ]))
        service.run()
        captured = capfd.readouterr()
        outcome.text += captured.out + captured.err
        return outcome

    return run


@pytest.fixture
def same_names(tmp_path):
    """Another robot, for all anyone can tell from the names in it."""
    path = tmp_path / "same_names.urdf"
    with open(KUKA_URDF, encoding="utf-8") as source:
        path.write_text(source.read(), encoding="utf-8")
    return path


def refused_before_starting(outcome, word):
    assert not outcome.started, outcome.text
    assert word in outcome.text


def test_the_default_arm_starts(launch):
    outcome = launch()
    assert outcome.ready, outcome.text
    assert "default payload 7.000 kg" in outcome.text
    assert "centre of mass at (0, 0, 0.05) m" in outcome.text


def test_a_ur5_starts_with_what_belongs_to_it(launch):
    outcome = launch(
        urdf=os.path.join(LIBRARY, "models", "ur5", "ur5.urdf"),
        limits_yaml=os.path.join(LIBRARY, "config", "ur5_limits.yaml"),
        inertia_yaml="urdf", end_effector_link="tool0", payload_kg=3.0,
        payload_offset_m="[0, 0, 0.05]")
    assert outcome.ready, outcome.text
    assert "default payload 3.000 kg" in outcome.text
    assert "Universal Robots" in outcome.text
    assert "KUKA" not in outcome.text


def test_another_urdf_needs_limits(launch, same_names):
    refused_before_starting(
        launch(urdf=same_names, inertia_yaml="urdf", payload_kg=0.0),
        "limits_yaml")


def test_another_urdf_needs_an_inertia_source(launch, same_names):
    refused_before_starting(
        launch(urdf=same_names, limits_yaml=KUKA_LIMITS, payload_kg=0.0),
        "inertia_yaml")


def test_another_urdf_needs_its_payload_stated(launch, same_names):
    arm = {"urdf": same_names, "limits_yaml": KUKA_LIMITS,
           "inertia_yaml": "urdf", "end_effector_link": "lbr_iiwa_link_7"}
    refused_before_starting(launch(**arm), "payload_kg")
    refused_before_starting(launch(payload_kg=3.0, **arm), "payload_offset_m")
    empty = launch(payload_kg=0.0, **arm)
    assert empty.ready, empty.text
    assert "default payload 0.000 kg" in empty.text
    assert "0.05" not in empty.text  # the KUKA's load is not this arm's
    loaded = launch(payload_kg=3.0, payload_offset_m="[0, 0, 0.12]", **arm)
    assert loaded.ready, loaded.text
    assert "centre of mass at (0, 0, 0.12) m" in loaded.text


def test_the_urdfs_own_inertias_can_be_chosen(launch, same_names):
    outcome = launch(urdf=same_names, limits_yaml=KUKA_LIMITS,
                     inertia_yaml="urdf", end_effector_link="lbr_iiwa_link_7",
                     payload_kg=0.0)
    assert outcome.ready, outcome.text
    assert "inertias from: the URDF" in outcome.text


def test_a_payload_needs_an_end_effector_link(launch, same_names):
    outcome = launch(urdf=same_names, limits_yaml=KUKA_LIMITS,
                     inertia_yaml="urdf", payload_kg=3.0,
                     payload_offset_m="[0, 0, 0.12]")
    assert not outcome.ready
    assert outcome.exit_code, outcome.text
    assert "end_effector_link" in outcome.text


def test_the_payloads_shape_reaches_the_node(launch):
    outcome = launch(payload_kg=3.3, payload_offset_m="[0.01, 0, 0.12]",
                     payload_inertia_per_kg_m2="[0.01, 0.01, 0.005, 0, 0, 0]")
    assert outcome.ready, outcome.text
    assert "centre of mass at (0.01, 0, 0.12) m" in outcome.text
    assert "(0.01, 0.01, 0.005, 0, 0, 0) m^2" in outcome.text


def test_a_shape_that_is_not_numbers_is_refused(launch):
    refused_before_starting(launch(payload_kg="heavy"), "payload_kg")
    refused_before_starting(launch(payload_offset_m="[0, 0]"),
                            "payload_offset_m")
    refused_before_starting(launch(payload_inertia_per_kg_m2="round"),
                            "payload_inertia_per_kg_m2")


def test_limits_for_other_joints_stop_the_node(launch, tmp_path):
    path = tmp_path / "other.urdf"
    with open(KUKA_URDF, encoding="utf-8") as source:
        path.write_text(source.read().replace("lbr_iiwa_joint_", "other_"),
                        encoding="utf-8")
    outcome = launch(urdf=path, limits_yaml=KUKA_LIMITS, inertia_yaml="urdf",
                     payload_kg=0.0)
    assert not outcome.ready
    assert outcome.exit_code, outcome.text
    assert "other_1" in outcome.text


def test_a_file_that_is_not_there_is_refused(launch):
    refused_before_starting(launch(limits_yaml="/no/such/file.yaml"),
                            "/no/such/file.yaml")
