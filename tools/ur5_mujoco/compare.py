#!/usr/bin/env python3
"""Does the UR5 need the same torque here as in MuJoCo?

Draws random motion states and compares this library's inverse dynamics
with MuJoCo's mj_inverse, joint by joint, empty and with 3 kg. Both read
models/ur5/ur5.urdf, each with its own parser. Exits non-zero if any torque
differs by more than TOLERANCE_NM.

By hand, not in CI. It needs the library built and installed (ci/build.sh,
or docs/library.md), and MuJoCo, which nothing else here does:

    python3 -m venv ~/mujoco_venv
    ~/mujoco_venv/bin/pip install mujoco==4.2.0
    source /opt/ros/jazzy/setup.bash
    ~/mujoco_venv/bin/python tools/ur5_mujoco/compare.py

What it cannot show: that the URDF's masses and lengths are the real
robot's. Both sides read the same ones.
"""
import argparse
import pathlib
import subprocess
import tempfile
import xml.etree.ElementTree as ElementTree

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parents[1]
URDF = REPO / "models/ur5/ur5.urdf"
LIMITS = REPO / "config/ur5_limits.yaml"

PAYLOADS_KG = (0.0, 3.0)
PAYLOAD_LINK = "tool0"
PAYLOAD_COM_Z_M = 0.05
# About its centre of mass, the same on every axis. MuJoCo does not take a
# body without inertia, so both sides get this much rather than a point mass.
PAYLOAD_INERTIA_KG_M2 = 1e-7

ACCELERATION_RAD_S2 = 60.0  # the plugin's default acceleration limit
TOLERANCE_NM = 1e-9


def build_library_side(prefix, build):
    for command in (
        ["cmake", "-S", HERE, "-B", build, "-DCMAKE_BUILD_TYPE=Release",
         f"-Dtorque_aware_DIR={prefix / 'lib/cmake/torque_aware'}"],
        ["cmake", "--build", build],
    ):
        subprocess.run(command, check=True, stdout=subprocess.DEVNULL)
    return build / "library_torques"


def library_torques(program, payload_kg, states):
    """The library's joint names, and its torques, one row per state."""
    lines = "\n".join(" ".join(map(repr, row)) for row in states.tolist())
    output = subprocess.run(
        [program, URDF, LIMITS, repr(payload_kg), PAYLOAD_LINK,
         repr(PAYLOAD_COM_Z_M), repr(PAYLOAD_INERTIA_KG_M2)],
        input=lines + "\n", capture_output=True, text=True, check=True,
    ).stdout.splitlines()
    return output[0].split(), np.array([line.split() for line in output[1:]],
                                       dtype=float)


def mujoco_model(payload_kg):
    robot = ElementTree.parse(URDF).getroot()
    if payload_kg > 0.0:
        link = ElementTree.SubElement(robot, "link", name="payload")
        inertial = ElementTree.SubElement(link, "inertial")
        ElementTree.SubElement(inertial, "mass", value=repr(payload_kg))
        moment = repr(PAYLOAD_INERTIA_KG_M2)
        ElementTree.SubElement(inertial, "inertia", ixx=moment, iyy=moment,
                               izz=moment, ixy="0", ixz="0", iyz="0")
        joint = ElementTree.SubElement(robot, "joint", name="payload_joint",
                                       type="fixed")
        ElementTree.SubElement(joint, "origin", rpy="0 0 0",
                               xyz=f"0 0 {PAYLOAD_COM_Z_M!r}")
        ElementTree.SubElement(joint, "parent", link=PAYLOAD_LINK)
        ElementTree.SubElement(joint, "child", link="payload")
    return mujoco.MjModel.from_xml_string(
        ElementTree.tostring(robot, encoding="unicode"))


def mujoco_torques(model, names, states):
    """MuJoCo's torques for the same rows, joints matched by name."""
    data = mujoco.MjData(model)
    joints = [model.joint(name) for name in names]
    position = [joint.qposadr[0] for joint in joints]
    velocity = [joint.dofadr[0] for joint in joints]
    torques = np.empty((len(states), len(names)))
    for row, state in enumerate(states):
        q, v, a = np.split(state, 3)
        data.qpos[position], data.qvel[velocity], data.qacc[velocity] = q, v, a
        mujoco.mj_inverse(model, data)
        torques[row] = data.qfrc_inverse[velocity]
    return torques


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--prefix", type=pathlib.Path, default=REPO / "install",
                        help="where the library is installed")
    parser.add_argument("--states", type=int, default=500, help="per payload")
    parser.add_argument("--seed", type=int, default=0)
    arguments = parser.parse_args()

    random = np.random.default_rng(arguments.seed)
    print(f"MuJoCo {mujoco.__version__}, seed {arguments.seed}, "
          f"{arguments.states} states per payload")
    worst = 0.0
    with tempfile.TemporaryDirectory() as build:
        program = build_library_side(arguments.prefix.resolve(),
                                     pathlib.Path(build))
        for payload_kg in PAYLOADS_KG:
            names, _ = library_torques(program, payload_kg, np.empty((0, 18)))
            model = mujoco_model(payload_kg)
            if model.nv != len(names):
                raise SystemExit(f"MuJoCo has {model.nv} joints, "
                                 f"the library {len(names)}")
            # Anywhere in the joints' range, at up to their speed limit.
            low, high = np.array([model.joint(n).range for n in names]).T
            speed = np.full(len(names), np.pi)
            hardest = np.full(len(names), ACCELERATION_RAD_S2)
            states = random.uniform(
                np.concatenate([low, -speed, -hardest]),
                np.concatenate([high, speed, hardest]),
                (arguments.states, 3 * len(names)))

            _, ours = library_torques(program, payload_kg, states)
            theirs = mujoco_torques(model, names, states)
            if ours.shape != theirs.shape:
                raise SystemExit(f"{ours.shape} torques from the library, "
                                 f"{theirs.shape} from MuJoCo")
            difference = np.abs(ours - theirs)
            # Not max() of the two: that would lose a NaN.
            worst = np.maximum(worst, difference.max())
            print(f"\n{payload_kg:g} kg\n{'joint':22s}"
                  f"{'largest torque, Nm':>20s}{'largest difference, Nm':>25s}")
            for axis, name in enumerate(names):
                print(f"{name:22s}{np.abs(theirs[:, axis]).max():20.3f}"
                      f"{difference[:, axis].max():25.2e}")

    passed = bool(worst <= TOLERANCE_NM)
    print(f"\nlargest difference {worst:.2e} Nm, allowed {TOLERANCE_NM:g}: "
          f"{'same' if passed else 'DIFFERENT'}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
