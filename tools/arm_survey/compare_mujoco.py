#!/usr/bin/env python3
"""Does each arm need the same torque here as in MuJoCo?

As tools/ur5_mujoco/compare.py, for every arm in arms.yaml: random motion
states, empty and with the rated payload, this library's inverse dynamics
against mj_inverse. Friction and damping in a URDF are left out on both
sides. The iiwa 7 is compared on its URDF's own inertias.

    python3 tools/arm_survey/compare_mujoco.py BUILD_DIR > mujoco.csv

BUILD_DIR is where this directory was built. Both sides read the same URDF,
so this checks the calculation, not the masses and lengths in the file.
"""
import csv
import pathlib
import subprocess
import sys
import xml.etree.ElementTree as ElementTree

import mujoco
import numpy as np
import yaml

REPO = pathlib.Path(__file__).resolve().parents[2]
STATES = 500
OFFSET_M = 0.05
INERTIA = 1e-7  # kg m^2 for the whole load; MuJoCo takes no massy point
TOLERANCE_NM = 1e-9


def mujoco_model(urdf, payload_kg, link_name):
    robot = ElementTree.parse(urdf).getroot()
    for parent in list(robot.iter()):
        for child in list(parent):
            if child.tag in ("visual", "collision", "dynamics", "gazebo"):
                parent.remove(child)
    extension = ElementTree.SubElement(robot, "mujoco")
    # Keep every number as the URDF has it.
    ElementTree.SubElement(extension, "compiler", fusestatic="false",
                           balanceinertia="false", boundmass="0",
                           boundinertia="0")
    if payload_kg:
        link = ElementTree.SubElement(robot, "link", name="payload")
        inertial = ElementTree.SubElement(link, "inertial")
        ElementTree.SubElement(inertial, "mass", value=repr(payload_kg))
        ElementTree.SubElement(inertial, "inertia", ixx=repr(INERTIA),
                               iyy=repr(INERTIA), izz=repr(INERTIA),
                               ixy="0", ixz="0", iyz="0")
        joint = ElementTree.SubElement(robot, "joint", name="payload_joint",
                                       type="fixed")
        ElementTree.SubElement(joint, "origin", xyz=f"0 0 {OFFSET_M}")
        ElementTree.SubElement(joint, "parent", link=link_name)
        ElementTree.SubElement(joint, "child", link="payload")
    return mujoco.MjModel.from_xml_string(
        ElementTree.tostring(robot, encoding="unicode"))


def main():
    program = pathlib.Path(sys.argv[1]).resolve() / "library_torques"
    arms = yaml.safe_load(open(REPO / "tools/arm_survey/arms.yaml"))["arms"]
    out = csv.writer(sys.stdout, lineterminator="\n")
    out.writerow(["arm", "payload_kg", "states", "largest_torque_nm",
                  "largest_difference_nm"])
    worst = 0.0
    for arm in arms:
        name = arm["id"]
        urdf = REPO / arm.get("urdf", f"models/{name}/{name}.urdf")
        limits = REPO / arm.get("limits", f"config/{name}_limits.yaml")
        for payload in (0.0, arm["payload_kg"]):
            random = np.random.default_rng(0)

            def ours(states):
                text = "\n".join(" ".join(map(repr, s)) for s in states.tolist())
                lines = subprocess.run(
                    [program, urdf, limits, repr(payload), arm["link"],
                     repr(OFFSET_M), repr(INERTIA)], input=text + "\n",
                    capture_output=True, text=True, check=True
                ).stdout.splitlines()
                return lines[0].split(), np.array(
                    [line.split() for line in lines[1:]], dtype=float)

            names, _ = ours(np.empty((0, 0)))
            model = mujoco_model(urdf, payload, arm["link"])
            assert model.nv == len(names), (model.nv, names)
            data = mujoco.MjData(model)
            joints = [model.joint(n) for n in names]
            at = [j.qposadr[0] for j in joints]
            of = [j.dofadr[0] for j in joints]
            low, high = np.array([j.range for j in joints]).T
            n = len(names)
            top = np.concatenate([high, np.full(n, np.pi), np.full(n, 60.0)])
            bottom = np.concatenate([low, -top[n:]])
            states = random.uniform(bottom, top, (STATES, 3 * n))
            _, here = ours(states)
            there = np.empty_like(here)
            for row, state in enumerate(states):
                q, v, a = np.split(state, 3)
                data.qpos[at], data.qvel[of], data.qacc[of] = q, v, a
                mujoco.mj_inverse(model, data)
                there[row] = data.qfrc_inverse[of]
            assert here.shape == (STATES, n)
            difference = np.abs(here - there).max()
            worst = np.maximum(worst, difference)  # keeps a NaN
            out.writerow([name, f"{payload:g}", STATES,
                          f"{np.abs(there).max():.1f}", f"{difference:.2e}"])
    return 0 if worst <= TOLERANCE_NM else 1


if __name__ == "__main__":
    raise SystemExit(main())
