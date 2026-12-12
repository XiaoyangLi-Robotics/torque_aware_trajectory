#!/usr/bin/env python3
"""Export golden data from the v1.0 PyBullet prototype, for the C++ port.

This script is the only link between the two code bases. It imports the
prototype's own modules and calls them -- it does not reimplement any of
them -- so the numbers it writes are the prototype's numbers, not a
second opinion about what the prototype would do.

It is read-only with respect to the prototype: it chdir's into a v1.0
checkout (the prototype loads configs and URDFs by relative path), but
every output goes to --out. The two places the prototype would otherwise
write inside its own tree (the benchmark CSV and the per-trial path
artifacts) are redirected there as well.

Three parts, selectable with --part:

  dynamics   200 random (q, qd, qdd) through PyBullet inverse dynamics,
             at payload 0 / 2 / 7 kg -- the same 200 triples for each
             payload, so a C++ run can be differenced payload by payload.

  collision  the same 200 configurations through PyBullet's closest-point
             query against each scenario's obstacles, per link.

  benchmark  a re-run of the torque experiment: 3 scenarios x 3 timing
             conditions x 20 challenging goals, at 60 rad/s^2, seed 0.
             For every trial it stores the geometric path, the fitted
             spline (breakpoints AND coefficients, so the C++ side can
             rebuild the identical curve), each constraint's actual
             discretization scheme read off the constraint object, the
             duration TOPP-RA returned, the duration after the
             prototype's post-hoc time rescaling, and the resulting
             trajectory. It then compares its own CSV against the
             committed one from the original run, trial by trial.

Usage (from the new repo's root, with the prototype's virtualenv):

  <v1.0>/.venv/Scripts/python.exe tools/export_golden.py \
      --v1 <path to a v1.0 checkout> --out test/golden --part all
"""
import argparse
import csv
import json
import os
import platform
import subprocess
import sys
import time

import numpy as np

# --- what the original experiment ran with ------------------------------
# From scripts/validation/torque_feasibility_rate.py. The acceleration
# limit is NOT that script's 20.0 default: the committed CSVs top out at
# 53.9-59.5 rad/s^2, and benchmark_runner.py's own comment says the
# published rates were "measured across 3 scenarios at 60 rad/s^2".
REAL_VELOCITY_LIMITS_RAD_S = [
    1.710423, 1.710423, 1.745329, 2.268928, 2.443461, 3.141593, 3.141593,
]
START_Q = [0.0, 0.4, 0.0, -1.0, 0.0, 1.0, 0.0]
ACCELERATION = 60.0
TRIALS = 20
SEED = 0
RATED_PAYLOAD_KG = 7.0
PAYLOAD_TIERS = [("rated_load", RATED_PAYLOAD_KG)]
CONDITIONS = [
    ("baseline", False, 0.0),
    ("constrained_empty", True, 0.0),
    ("constrained_payload", True, RATED_PAYLOAD_KG),
]

# --- what this script samples -------------------------------------------
DYNAMICS_PAYLOADS = (0.0, 2.0, 7.0)
NUM_DYNAMICS_SAMPLES = 200
NUM_COLLISION_SAMPLES = 200
SAMPLE_SEED = 20261211
QDD_RANGE = ACCELERATION  # same magnitude the experiment's trajectories see
CLOSEST_POINT_QUERY_DISTANCE = 5.0  # far past any obstacle in these scenes


def log(message):
    print(f"[export] {message}", flush=True)


def write_csv(path, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, mode="w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    log(f"wrote {path}  ({len(rows)} rows)")


def write_json(path, payload):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, mode="w", encoding="utf-8") as handle:
        json.dump(payload, handle, separators=(",", ":"), sort_keys=False)


# ------------------------------------------------------------------------
# part: dynamics
# ------------------------------------------------------------------------
def export_dynamics(out_dir, scene):
    import pybullet as p
    from src.constraints.payload_model import load_robot_with_payload
    from src.constraints.torque_checker import make_inverse_dynamics_fn
    from src.robot.robot_model import RobotModel

    rng = np.random.default_rng(SAMPLE_SEED)
    lower = np.asarray(scene["joint_lower_limits"])
    upper = np.asarray(scene["joint_upper_limits"])
    velocity = np.asarray(REAL_VELOCITY_LIMITS_RAD_S)
    dof = len(lower)

    q = rng.uniform(lower, upper, size=(NUM_DYNAMICS_SAMPLES, dof))
    qd = rng.uniform(-velocity, velocity, size=(NUM_DYNAMICS_SAMPLES, dof))
    qdd = rng.uniform(-QDD_RANGE, QDD_RANGE, size=(NUM_DYNAMICS_SAMPLES, dof))

    rows = []
    for payload_mass in DYNAMICS_PAYLOADS:
        client = p.connect(p.DIRECT)
        p.setGravity(0.0, 0.0, -9.81, physicsClientId=client)
        body = load_robot_with_payload(payload_mass, physics_client_id=client)
        model = RobotModel(body, physics_client_id=client)
        inverse_dynamics = make_inverse_dynamics_fn(
            body, model.movable_joints, physics_client_id=client
        )
        for index in range(NUM_DYNAMICS_SAMPLES):
            tau = inverse_dynamics(q[index], qd[index], qdd[index])
            row = {"sample": index, "payload_kg": payload_mass}
            for joint in range(dof):
                row[f"q{joint}"] = repr(float(q[index][joint]))
                row[f"qd{joint}"] = repr(float(qd[index][joint]))
                row[f"qdd{joint}"] = repr(float(qdd[index][joint]))
                row[f"tau{joint}"] = repr(float(tau[joint]))
            rows.append(row)
        p.disconnect(physicsClientId=client)
        log(f"inverse dynamics at {payload_mass} kg: {NUM_DYNAMICS_SAMPLES} samples")

    write_csv(os.path.join(out_dir, "inverse_dynamics.csv"), rows)
    return {
        "samples": NUM_DYNAMICS_SAMPLES,
        "payloads_kg": list(DYNAMICS_PAYLOADS),
        "sample_seed": SAMPLE_SEED,
        "q_range": "uniform over the URDF joint limits",
        "qd_range": "uniform over +/- KUKA published velocity limits",
        "qdd_range": f"uniform over +/- {QDD_RANGE} rad/s^2",
    }


# ------------------------------------------------------------------------
# part: feasibility
# ------------------------------------------------------------------------
# The 180 recorded trials never once left a joint limit or folded the arm
# onto itself, so two of the feasibility rules were implemented against
# the prototype's source and never against its behaviour. These cases
# exist to trigger them. Everything here is searched for and recorded,
# not hand-written: the verdicts are PyBullet's.
FEASIBILITY_SEED = 20261212


def self_pair_distances(robot_id, pairs, cutoff):
    """The closest point on each self-collision pair, PyBullet's way.

    The prototype queries with a cutoff of zero because it only wants to
    know about contact. A wider cutoff is used here so a case can be
    placed relative to the margin: PyBullet inflates each mesh by a
    millimetre, so between two links it reports contact up to about two
    millimetres before the geometry touches.
    """
    import pybullet as p

    found = {}
    for link_a, link_b in pairs:
        points = p.getClosestPoints(robot_id, robot_id, distance=cutoff,
                                    linkIndexA=link_a, linkIndexB=link_b)
        if points:
            found[(link_a, link_b)] = min(float(point[8]) for point in points)
    return found


def export_feasibility(out_dir, scene, scenarios):
    import pybullet as p
    from src.constraints.feasibility_checker import FeasibilityChecker
    from src.robot.robot_model import RobotModel
    from src.simulation.pybullet_env import PyBulletEnv

    lower = np.asarray(scene["joint_lower_limits"])
    upper = np.asarray(scene["joint_upper_limits"])
    pairs = [tuple(pair) for pair in scene["feasibility"]["self_collision_pairs"]]

    env = PyBulletEnv(gui=False)
    env.connect()
    env.load_world()
    robot_id = env.load_robot()
    robot = RobotModel(robot_id)
    box = scenarios[0]
    obstacle_ids = [env.add_box_obstacle(position=o["position"], size=o["size"])
                    for o in box["obstacles"]]

    def make_checker(ids):
        return FeasibilityChecker(
            robot_id, robot.movable_joints, robot.lower_limits,
            robot.upper_limits, obstacle_ids=ids + [env.plane_id],
            check_self_collision=True, safety_distance=0.03,
            clearance_query_distance=0.5,
            obstacle_ignored_links={env.plane_id: {-1}},
        )

    checkers = {"ground_only": make_checker([]), box["name"]: make_checker(obstacle_ids)}

    def place(q):
        for joint, value in zip(robot.movable_joints, q):
            p.resetJointState(robot_id, joint, float(value))

    # Fold joints 2, 4 and 6 -- the ones that can bring the wrist back
    # to the shoulder -- across their range, and add seeded random
    # configurations for whatever the grid misses.
    candidates = []
    folding = [1, 3, 5]
    axis_values = [np.linspace(lower[axis], upper[axis], 9) for axis in folding]
    for first in axis_values[0]:
        for second in axis_values[1]:
            for third in axis_values[2]:
                q = np.zeros(len(lower))
                q[folding[0]], q[folding[1]], q[folding[2]] = first, second, third
                candidates.append(q)
    rng = np.random.default_rng(FEASIBILITY_SEED)
    candidates.extend(rng.uniform(lower, upper, size=(4000, len(lower))))

    # Sort the candidates into what each one is useful for.
    buckets = {"self_deep": [], "self_shallow": [], "self_near_miss": [],
               "self_clear": [], "clearance": []}
    for q in candidates:
        place(q)
        self_distances = self_pair_distances(robot_id, pairs, 0.05)
        closest = min(self_distances.values()) if self_distances else None
        if closest is not None and closest < -0.01:
            buckets["self_deep"].append(q)
        elif closest is not None and -0.002 <= closest < 0.0:
            buckets["self_shallow"].append(q)
        elif closest is not None and 0.0 < closest < 0.004:
            buckets["self_near_miss"].append(q)
        elif (closest is None or closest > 0.02) and \
                len(buckets["self_clear"]) < 60:
            # No pair is ever further than the query cutoff on this arm --
            # link 0 and link 2 are always within a few centimetres -- so
            # "clear" here means clear by ten times the margin.
            buckets["self_clear"].append(q)
        if closest is None or closest > 0.01:
            clearance = checkers[box["name"]].analyze_configuration(list(q))[
                "minimum_obstacle_clearance"]
            if clearance is not None and 0.0 < clearance < 0.03:
                buckets["clearance"].append(q)
    print("[export] feasibility candidates found: " +
          ", ".join(f"{name} {len(found)}" for name, found in buckets.items()))

    cases = []

    def add_case(name, scene_name, q, note):
        place(q)
        report = checkers[scene_name].analyze_configuration([float(v) for v in q])
        self_distances = self_pair_distances(robot_id, pairs, 0.05)
        closest_pair = min(self_distances.items(), key=lambda item: item[1]) \
            if self_distances else None
        cases.append({
            "name": name,
            "scene": scene_name,
            "q": [float(v) for v in q],
            "feasible": bool(report["feasible"]),
            "reasons": list(report["reasons"]),
            "minimum_obstacle_clearance": (
                None if report["minimum_obstacle_clearance"] is None
                else float(report["minimum_obstacle_clearance"])),
            "joint_limit_violations": len(
                checkers[scene_name].get_joint_limit_violations(
                    [float(v) for v in q])),
            "pybullet_min_self_distance": (
                None if closest_pair is None else float(closest_pair[1])),
            "pybullet_closest_self_pair": (
                None if closest_pair is None else list(closest_pair[0])),
            "note": note,
        })

    wanted = [
        ("self_deep", 3, "folded well into itself; both sides must see it"),
        ("self_shallow", 2, "touching, but by less than the 2 mm margin "
                            "PyBullet adds across a pair of meshes"),
        ("self_near_miss", 2, "clear by less than the margin: PyBullet may "
                              "call this contact when the geometry does not"),
        ("self_clear", 2, "control: nothing near anything"),
        ("clearance", 2, "clear of the obstacle but inside the 30 mm safety "
                         "distance"),
    ]
    for bucket, count, note in wanted:
        found = buckets[bucket]
        step = max(1, len(found) // max(1, count))
        chosen = found[::step][:count]
        scene_name = box["name"] if bucket == "clearance" else "ground_only"
        for index, q in enumerate(chosen):
            add_case(f"{bucket}_{index}", scene_name, q, note)

    # Joint limits, constructed rather than searched: the rule is
    # value < lower or value > upper, so the interesting cases are a
    # hair either side of a limit and exactly on it.
    middle = 0.5 * (lower + upper)
    for axis, offset, name, note in [
        (0, -1e-3, "joint_limit_below_lower", "axis 1 a millirad below its "
                                              "lower limit"),
        (3, +1e-3, "joint_limit_above_upper", "axis 4 a millirad above its "
                                              "upper limit"),
        (6, 0.0, "joint_limit_exactly_at", "axis 7 exactly on its upper "
                                           "limit, which is inside it"),
        (1, +0.5, "joint_limit_far_outside", "axis 2 half a radian past its "
                                             "limit, where the arm is also "
                                             "somewhere PyBullet cannot put "
                                             "it"),
    ]:
        q = middle.copy()
        q[axis] = (lower[axis] if offset < 0 else upper[axis]) + offset
        add_case(name, "ground_only", q, note)

    write_json(os.path.join(out_dir, "feasibility_cases.json"), {
        "note": "Cases that trigger the feasibility rules the 180 recorded "
                "trials never reached. Searched for with a seeded sweep over "
                "joints 2, 4 and 6 plus random configurations; the verdicts "
                "are PyBullet's, through the prototype's own "
                "FeasibilityChecker, with the experiment's settings.",
        "search_seed": FEASIBILITY_SEED,
        "self_pair_query_cutoff_m": 0.05,
        "scenes": {
            "ground_only": {"boxes": [], "note": "the ground plane alone"},
            box["name"]: {"boxes": box["obstacles"]},
        },
        "cases": cases,
    })
    env.disconnect()
    return {
        "cases": len(cases),
        "search_seed": FEASIBILITY_SEED,
        "candidates_examined": len(candidates),
    }


# ------------------------------------------------------------------------
# part: collision
# ------------------------------------------------------------------------
def export_collision(out_dir, scene, scenarios):
    import pybullet as p
    from src.robot.robot_model import RobotModel
    from src.simulation.pybullet_env import PyBulletEnv

    rng = np.random.default_rng(SAMPLE_SEED + 1)
    lower = np.asarray(scene["joint_lower_limits"])
    upper = np.asarray(scene["joint_upper_limits"])
    configurations = rng.uniform(
        lower, upper, size=(NUM_COLLISION_SAMPLES, len(lower))
    )

    rows = []
    for scenario in scenarios:
        env = PyBulletEnv(gui=False)
        env.connect()
        env.load_world()
        robot_id = env.load_robot()
        obstacle_ids = [
            env.add_box_obstacle(position=o["position"], size=o["size"])
            for o in scenario["obstacles"]
        ]
        robot = RobotModel(robot_id)
        for index, q in enumerate(configurations):
            for joint, value in zip(robot.movable_joints, q):
                p.resetJointState(robot_id, joint, float(value))
            best = {}
            for obstacle_index, obstacle_id in enumerate(obstacle_ids):
                points = p.getClosestPoints(
                    bodyA=robot_id, bodyB=obstacle_id,
                    distance=CLOSEST_POINT_QUERY_DISTANCE,
                )
                for point in points:
                    link = point[3]
                    distance = float(point[8])
                    if link not in best or distance < best[link][0]:
                        best[link] = (distance, obstacle_index)
            for link, (distance, obstacle_index) in sorted(best.items()):
                rows.append({
                    "scenario": scenario["name"],
                    "sample": index,
                    "link_index": link,
                    "obstacle_index": obstacle_index,
                    "distance": repr(distance),
                })
        env.disconnect()
        log(f"closest points for {scenario['name']}: "
            f"{NUM_COLLISION_SAMPLES} configurations")

    write_csv(os.path.join(out_dir, "collision_distances.csv"), rows)
    config_rows = []
    for index, q in enumerate(configurations):
        row = {"sample": index}
        for joint in range(len(lower)):
            row[f"q{joint}"] = repr(float(q[joint]))
        config_rows.append(row)
    write_csv(os.path.join(out_dir, "collision_configurations.csv"), config_rows)
    return {
        "configurations": NUM_COLLISION_SAMPLES,
        "sample_seed": SAMPLE_SEED + 1,
        "query_distance_m": CLOSEST_POINT_QUERY_DISTANCE,
        "note": "distance is PyBullet's signed closest-point distance, "
                "negative when the link penetrates the obstacle; one row "
                "per (configuration, robot link) with the nearest obstacle",
    }


# ------------------------------------------------------------------------
# part: benchmark -- capture hooks
# ------------------------------------------------------------------------
class _Capture:
    """Records what parameterize_path built, without touching its source.

    The prototype's parameterize_path keeps its spline, its constraint
    objects and TOPP-RA's own duration as locals and returns none of
    them, but all three are needed to align a C++ implementation: the
    spline because the C++ side must rebuild the identical curve, the
    constraints because each one's discretization scheme has to be set
    explicitly on the C++ side (the two libraries have different
    defaults), and TOPP-RA's own duration because what the prototype
    returns is that duration after a post-hoc rescaling pass.

    So the module-level names parameterize_path resolves -- `ta`, `algo`,
    `constraint` -- are swapped for proxies that pass everything through
    and keep a copy. Nothing in the prototype's files changes.
    """

    def __init__(self, module):
        self.module = module
        self.splines = []
        self.constraints = []
        self.raw_durations = []
        self.gridpoints = []
        self._real = (module.ta, module.algo, module.constraint)
        module.ta = self._make_ta_proxy(module.ta)
        module.algo = self._make_algo_proxy(module.algo)
        module.constraint = self._make_constraint_proxy(module.constraint)

    def restore(self):
        self.module.ta, self.module.algo, self.module.constraint = self._real

    def clear(self):
        self.splines.clear()
        self.constraints.clear()
        self.raw_durations.clear()
        self.gridpoints.clear()

    def _make_ta_proxy(self, real):
        capture = self

        class _Proxy:
            def __getattr__(self, name):
                return getattr(real, name)

            def SplineInterpolator(self, *args, **kwargs):
                spline = real.SplineInterpolator(*args, **kwargs)
                capture.splines.append(spline)
                return spline

        return _Proxy()

    def _make_algo_proxy(self, real):
        capture = self

        class _Proxy:
            def __getattr__(self, name):
                return getattr(real, name)

            def TOPPRA(self, *args, **kwargs):
                instance = real.TOPPRA(*args, **kwargs)
                capture.gridpoints.append(len(kwargs.get("gridpoints", [])))
                real_compute = instance.compute_trajectory

                def compute_trajectory(*inner_args, **inner_kwargs):
                    trajectory = real_compute(*inner_args, **inner_kwargs)
                    capture.raw_durations.append(
                        None if trajectory is None else float(trajectory.duration)
                    )
                    return trajectory

                instance.compute_trajectory = compute_trajectory
                return instance

        return _Proxy()

    def _make_constraint_proxy(self, real):
        capture = self
        wrapped = (
            "JointVelocityConstraint",
            "JointAccelerationConstraint",
            "JointTorqueConstraint",
        )

        class _Proxy:
            def __getattr__(self, name):
                attribute = getattr(real, name)
                if name not in wrapped:
                    return attribute

                def construct(*args, **kwargs):
                    instance = attribute(*args, **kwargs)
                    capture.constraints.append((name, instance))
                    return instance

                return construct

        return _Proxy()

    def describe(self):
        """What the last parameterize_path call built."""
        spline = self.splines[-1] if self.splines else None
        record = {
            "gridpoints": self.gridpoints[-1] if self.gridpoints else None,
            "solver_wrapper": "seidel",
            "toppra_duration_sec": (
                self.raw_durations[-1] if self.raw_durations else None
            ),
            "constraints": [
                {
                    "type": name,
                    "discretization": str(
                        instance.get_discretization_type()
                    ).split(".")[-1],
                }
                for name, instance in self.constraints
            ],
        }
        if spline is not None:
            record["spline"] = {
                "type": "scipy.interpolate.CubicSpline via "
                        "toppra.SplineInterpolator",
                "bc_type": "not-a-knot",
                "breakpoints": [float(x) for x in spline.cspl.x],
                # (4, num_segments, dof): cubic coefficients per segment,
                # highest power first, in the local variable (s - s_i).
                "coefficient_shape": list(spline.cspl.c.shape),
                "coefficients": [
                    [[float(v) for v in row] for row in plane]
                    for plane in spline.cspl.c
                ],
                # .waypoints is (path positions, configurations)
                "densified_waypoints": [
                    [float(v) for v in row]
                    for row in np.asarray(spline.waypoints[1])
                ],
            }
        return record


# ------------------------------------------------------------------------
# part: benchmark
# ------------------------------------------------------------------------
def run_condition(scenario, condition_slug, torque_constrained, payload_mass,
                  out_dir, capture, records):
    """A verbatim copy of torque_feasibility_rate.run_condition, with the
    CSV and the per-trial artifacts redirected out of the checkout."""
    import pybullet as p
    from src.constraints.feasibility_checker import FeasibilityChecker
    from src.experiments.benchmark_runner import run_benchmark
    from src.planning.baseline_planner import BaselinePlanner
    from src.planning.rrt import RRTPlanner
    from src.planning.rrt_connect import RRTConnectPlanner
    from src.robot.robot_model import RobotModel
    from src.simulation.pybullet_env import PyBulletEnv

    env = PyBulletEnv(gui=False)
    env.connect()
    plane_id = env.load_world()
    robot_id = env.load_robot()
    obstacle_ids = [
        env.add_box_obstacle(position=o["position"], size=o["size"])
        for o in scenario["obstacles"]
    ]
    robot = RobotModel(robot_id)
    checker = FeasibilityChecker(
        robot_id, robot.movable_joints, robot.lower_limits, robot.upper_limits,
        obstacle_ids=obstacle_ids + [plane_id],
        check_self_collision=True, safety_distance=0.03,
        clearance_query_distance=0.5, obstacle_ignored_links={plane_id: {-1}},
    )
    planner_kwargs = dict(
        lower_limits=robot.lower_limits, upper_limits=robot.upper_limits,
        feasibility_checker=checker, step_size=0.25, goal_sample_rate=0.10,
        max_iterations=5000, path_check_step_size=0.05,
    )
    csv_path = os.path.join(
        out_dir, "benchmark", f"{scenario['name']}__{condition_slug}.csv"
    )
    artifact_dir = os.path.join(
        out_dir, "_artifacts", f"{scenario['name']}__{condition_slug}"
    )
    records.clear()
    results = run_benchmark(
        num_trials=TRIALS,
        checker=checker,
        baseline_planner=BaselinePlanner(num_steps=30),
        rrt_planner=RRTPlanner(**planner_kwargs),
        start_q=START_Q,
        lower_limits=robot.lower_limits,
        upper_limits=robot.upper_limits,
        csv_path=csv_path,
        random_seed=SEED,
        smoothing_seed=SEED + 100_000,
        rrt_connect_planner=RRTConnectPlanner(**planner_kwargs),
        goal_modes=["challenging"],
        velocity_limits=REAL_VELOCITY_LIMITS_RAD_S,
        acceleration_limits=[ACCELERATION] * 7,
        certification_step_size=0.01,
        payload_tiers=PAYLOAD_TIERS,
        torque_constrained_parameterization=torque_constrained,
        parameterization_payload_mass=payload_mass,
        path_output_dir=artifact_dir,
    )
    env.disconnect()
    return results, csv_path, artifact_dir


# Wall-clock columns: these record how long the machine took, so they
# differ between runs and between machines by construction. Everything
# else in the CSV is a property of the computation and must reproduce.
WALL_CLOCK_COLUMNS = ("_time_sec", "_seconds", "_elapsed")


def is_wall_clock(column):
    return any(column.endswith(suffix) for suffix in WALL_CLOCK_COLUMNS)


def compare_against_committed(v1_root, scenario_name, condition_slug, csv_path):
    """The re-run must reproduce the committed run, field for field,
    apart from how long the machine took."""
    committed = os.path.join(
        v1_root, "results", "raw", "torque_rate",
        f"{scenario_name}_{condition_slug}.csv",
    )
    with open(committed, newline="", encoding="utf-8") as handle:
        old = list(csv.DictReader(handle))
    with open(csv_path, newline="", encoding="utf-8") as handle:
        new = list(csv.DictReader(handle))
    differences = []
    if len(old) != len(new):
        differences.append(f"row count {len(old)} -> {len(new)}")
    for index, (old_row, new_row) in enumerate(zip(old, new)):
        for key in old_row:
            if is_wall_clock(key):
                continue
            if key not in new_row:
                differences.append(f"trial {index}: column {key} missing")
                continue
            if old_row[key] == new_row[key]:
                continue
            try:
                if abs(float(old_row[key]) - float(new_row[key])) <= 1e-12:
                    continue
            except (TypeError, ValueError):
                pass
            differences.append(
                f"trial {index}: {key}: {old_row[key]!r} -> {new_row[key]!r}"
            )
    return len(old), differences


def export_benchmark(out_dir, v1_root, scenarios):
    import src.planning.trajectory_parameterization as parameterization
    import src.experiments.benchmark_runner as runner

    capture = _Capture(parameterization)
    records = []
    real_parameterize_path = runner.parameterize_path

    def recording_parameterize_path(path, *args, **kwargs):
        capture.clear()
        trajectory = real_parameterize_path(path, *args, **kwargs)
        record = capture.describe()
        record["path"] = [[float(v) for v in q] for q in path]
        record["duration_sec"] = float(trajectory.duration)
        raw = record["toppra_duration_sec"]
        record["time_scale"] = (
            None if not raw else float(trajectory.duration) / raw
        )
        record["sample_period_sec"] = (
            args[2] if len(args) > 2 else kwargs.get("sample_period")
        )
        record["max_waypoint_spacing"] = kwargs.get("max_waypoint_spacing")
        record["velocity_limits"] = [float(v) for v in args[0]]
        record["acceleration_limits"] = (
            None if args[1] is None else [float(v) for v in args[1]]
        )
        record["torque_limits"] = (
            None if kwargs.get("torque_limits") is None
            else [float(v) for v in kwargs["torque_limits"]]
        )
        records.append(record)
        return trajectory

    runner.parameterize_path = recording_parameterize_path
    summary = {"conditions": [], "verification": []}
    try:
        for scenario in scenarios:
            for condition_slug, torque_constrained, payload_mass in CONDITIONS:
                started = time.time()
                log(f"running {scenario['name']} / {condition_slug} "
                    f"({TRIALS} trials at {ACCELERATION} rad/s^2)")
                results, csv_path, artifact_dir = run_condition(
                    scenario, condition_slug, torque_constrained, payload_mass,
                    out_dir, capture, records,
                )
                elapsed = time.time() - started
                if TRIALS == 20:
                    rows, differences = compare_against_committed(
                        v1_root, scenario["name"], condition_slug, csv_path
                    )
                else:
                    rows, differences = 0, ["not compared: --trials != 20"]
                log(f"  {elapsed:.1f}s; vs committed run: "
                    f"{'identical' if not differences else str(len(differences)) + ' differences'}")
                for difference in differences[:10]:
                    log(f"    {difference}")
                summary["verification"].append({
                    "scenario": scenario["name"],
                    "condition": condition_slug,
                    "committed_rows": rows,
                    "differences": differences,
                })
                merge_trials(
                    out_dir, scenario["name"], condition_slug,
                    results, artifact_dir, records,
                )
                summary["conditions"].append({
                    "scenario": scenario["name"],
                    "condition": condition_slug,
                    "trials": len(results),
                    "seconds": round(elapsed, 1),
                })
    finally:
        runner.parameterize_path = real_parameterize_path
        capture.restore()
    return summary


def merge_trials(out_dir, scenario_name, condition_slug, results,
                 artifact_dir, records):
    """One file per trial: the prototype's own artifact (path + timed
    trajectory), the captured spline/constraint/solver detail, and the
    certification verdicts from the CSV row."""
    by_path = {}
    for record in records:
        by_path.setdefault(json.dumps(record["path"]), record)
    destination = os.path.join(
        out_dir, "trajectories", scenario_name, condition_slug
    )
    written = 0
    for result in results:
        trial_id = result["trial_id"]
        artifact_path = os.path.join(artifact_dir, f"trial_{trial_id:04d}.json")
        if not os.path.exists(artifact_path):
            continue
        with open(artifact_path, encoding="utf-8") as handle:
            artifact = json.load(handle)
        source = result["trajectory_source"]
        path = artifact["paths"].get(source) if source else None
        record = None
        if path is not None:
            key = json.dumps([[float(v) for v in q] for q in path])
            record = by_path.get(key)
        trial = {
            "scenario": scenario_name,
            "condition": condition_slug,
            "trial_id": trial_id,
            "goal_q": result["goal_q"],
            "start_q": result["start_q"],
            "trajectory_source": source,
            "path": path,
            "parameterization": record,
            "trajectory": artifact["trajectory"],
            "certification": {
                key: result[key] for key in (
                    "trajectory_duration_sec", "trajectory_num_samples",
                    "trajectory_max_velocity", "trajectory_max_acceleration",
                    "trajectory_path_feasible", "trajectory_minimum_clearance",
                    "torque_certified", "torque_max_utilization",
                    "torque_num_violations",
                    "payload_rated_load_torque_certified",
                    "payload_rated_load_torque_max_utilization",
                ) if key in result
            },
        }
        write_json(os.path.join(destination, f"trial_{trial_id:04d}.json"), trial)
        written += 1
    log(f"  wrote {written} trial files to {destination}")



# ------------------------------------------------------------------------
# part: torques -- per-axis, per-sample, on the trajectories already written
# ------------------------------------------------------------------------
TORQUE_PAYLOADS = (0.0, RATED_PAYLOAD_KG)


def export_torques(out_dir):
    """Required torque at every sample of every exported trajectory.

    The benchmark CSV keeps only the worst utilization over the whole
    trajectory, which is too coarse to align against: a C++ run could
    match that one number with a different torque curve underneath it.
    This runs the prototype's own certify_torque over each exported
    trajectory, at the empty arm and at 7 kg, and stores the full
    per-sample torques along with the per-axis peaks.

    It is also a check on itself: the maximum utilization it computes
    must equal the one the benchmark run recorded in the CSV, to the
    last digit. If it does not, these trajectories are not the ones that
    were certified.
    """
    import pybullet as p
    from src.constraints.payload_model import load_robot_with_payload
    from src.constraints.torque_checker import (
        certify_torque,
        load_published_torque_limits,
    )
    from src.robot.robot_model import RobotModel

    limits = load_published_torque_limits()
    root = os.path.join(out_dir, "trajectories")
    trial_paths = [
        os.path.join(directory, name)
        for directory, _, names in os.walk(root)
        for name in sorted(names) if name.endswith(".json")
    ]
    mismatches = []
    for payload_mass in TORQUE_PAYLOADS:
        # A fresh client per payload: payload_model warns that loading
        # more than one payload variant into one client returns stale
        # results.
        client = p.connect(p.DIRECT)
        p.setGravity(0.0, 0.0, -9.81, physicsClientId=client)
        body = load_robot_with_payload(payload_mass, physics_client_id=client)
        model = RobotModel(body, physics_client_id=client)
        for trial_path in trial_paths:
            with open(trial_path, encoding="utf-8") as handle:
                trial = json.load(handle)
            trajectory = trial.get("trajectory")
            if not trajectory:
                continue
            result = certify_torque(
                body, model.movable_joints,
                trajectory["times"], trajectory["positions"],
                trajectory["velocities"], trajectory["accelerations"],
                limits, physics_client_id=client,
            )
            peaks = [
                max(abs(sample[joint]) for sample in result.torques)
                for joint in range(len(limits))
            ]
            key = "empty" if payload_mass == 0.0 else "rated_load"
            trial.setdefault("torques", {})[key] = {
                "payload_kg": payload_mass,
                "limits_nm": limits,
                "peak_per_axis_nm": peaks,
                "utilization_per_axis": [
                    peak / limit for peak, limit in zip(peaks, limits)
                ],
                "max_utilization": result.max_utilization,
                "certified": result.is_certified,
                "per_sample_nm": [
                    [float(v) for v in sample] for sample in result.torques
                ],
            }
            recorded = trial["certification"].get(
                "torque_max_utilization" if payload_mass == 0.0
                else "payload_rated_load_torque_max_utilization"
            )
            if recorded is not None and abs(
                float(recorded) - result.max_utilization
            ) > 1e-12:
                mismatches.append(
                    f"{trial_path}: {key} {recorded} != {result.max_utilization}"
                )
            with open(trial_path, "w", encoding="utf-8") as handle:
                json.dump(trial, handle, separators=(",", ":"))
        p.disconnect(physicsClientId=client)
        log(f"torques at {payload_mass} kg over {len(trial_paths)} trajectories")
    for mismatch in mismatches[:10]:
        log(f"  MISMATCH {mismatch}")
    return {
        "payloads_kg": list(TORQUE_PAYLOADS),
        "trajectories": len(trial_paths),
        "mismatches_vs_benchmark_csv": len(mismatches),
    }


# ------------------------------------------------------------------------
def link_dynamics(body, client, payload_mass):
    """The rigid-body parameters PyBullet is actually using.

    Not the URDF's: `p.loadURDF` without `URDF_USE_INERTIA_FROM_FILE`
    -- which is how the prototype loads this arm -- throws away every
    link's inertia tensor and recomputes one from the collision mesh,
    keeping only the mass. On this model that is not a rounding
    difference: link 1 goes from the URDF's (0.1, 0.09, 0.02) to
    (0.0451, 0.0412, 0.0247). Any other implementation that reads the
    URDF is therefore modelling a different robot, so these are the
    numbers the C++ side has to be built with.
    """
    import pybullet as p

    rows = []
    for link in range(-1, p.getNumJoints(body, physicsClientId=client)):
        info = p.getDynamicsInfo(body, link, physicsClientId=client)
        if link == -1:
            name = p.getBodyInfo(body, physicsClientId=client)[0].decode()
        else:
            name = p.getJointInfo(
                body, link, physicsClientId=client
            )[12].decode()
        rows.append({
            "link_index": link,
            "link_name": name,
            "mass_kg": float(info[0]),
            "local_inertia_diagonal": [float(v) for v in info[2]],
            "local_inertial_position": [float(v) for v in info[3]],
            "local_inertial_orientation_xyzw": [float(v) for v in info[4]],
        })
    return {"payload_kg": payload_mass, "links": rows}


def describe_scene(scenarios):
    """Everything the C++ side needs to rebuild the same world."""
    import pybullet as p
    from src.robot.robot_model import RobotModel
    from src.simulation.pybullet_env import PyBulletEnv

    env = PyBulletEnv(gui=False)
    env.connect()
    env.load_world()
    robot_id = env.load_robot()
    robot = RobotModel(robot_id)
    base_position, base_orientation = p.getBasePositionAndOrientation(robot_id)
    links = []
    for joint in range(p.getNumJoints(robot_id)):
        info = p.getJointInfo(robot_id, joint)
        dynamics = p.getDynamicsInfo(robot_id, joint)
        links.append({
            "link_index": joint,
            "link_name": info[12].decode(),
            "joint_name": info[1].decode(),
            "joint_type": int(info[2]),
            "mass_kg": float(dynamics[0]),
        })
    from src.constraints.payload_model import load_robot_with_payload

    dynamics = [link_dynamics(robot_id, 0, 0.0)]
    for payload_mass in (2.0, 7.0):
        client = p.connect(p.DIRECT)
        p.setGravity(0.0, 0.0, -9.81, physicsClientId=client)
        body = load_robot_with_payload(payload_mass, physics_client_id=client)
        dynamics.append(link_dynamics(body, client, payload_mass))
        p.disconnect(physicsClientId=client)

    scene = {
        "robot_urdf": "pybullet_data kuka_iiwa/model.urdf",
        "urdf_inertia_is_not_used": (
            "the prototype calls p.loadURDF without "
            "URDF_USE_INERTIA_FROM_FILE, so PyBullet recomputed every "
            "link's inertia tensor from its collision mesh and ignored "
            "the URDF's; pybullet_link_dynamics below is what it used"
        ),
        "pybullet_link_dynamics": dynamics,
        "gravity": [0.0, 0.0, -9.81],
        "base_position": [float(v) for v in base_position],
        "base_orientation_xyzw": [float(v) for v in base_orientation],
        "movable_joints": list(robot.movable_joints),
        "joint_lower_limits": [float(v) for v in robot.lower_limits],
        "joint_upper_limits": [float(v) for v in robot.upper_limits],
        "links": links,
        "scenarios": scenarios,
        "payload": {
            "attached_to_link": "lbr_iiwa_link_7",
            "offset_in_link_frame": [0.0, 0.0, 0.05],
            "inertia_diagonal": [1e-7, 1e-7, 1e-7],
            "note": "a point mass on a fixed joint, as an extra URDF link "
                    "(src/constraints/payload_model.py)",
        },
        # The ground is an obstacle too, and not a thin one: plane.urdf
        # is a 200 x 200 x 10 m box whose top face is the z = 0 plane.
        # Recorded from the loaded body rather than transcribed, and
        # with the convention stated, because getCollisionShapeData
        # reports full side lengths while createCollisionShape takes
        # half extents.
        "ground_plane": ground_plane(env.plane_id),
        # What the experiment asked of its feasibility checker. These
        # are the arguments scripts/validation/torque_feasibility_rate.py
        # passes; the values here are read back off the constructed
        # checker, so they are what it ran with.
        "feasibility": feasibility_settings(robot_id, robot),
    }
    env.disconnect()
    return scene


def ground_plane(plane_id):
    import pybullet as p

    shape = p.getCollisionShapeData(plane_id, -1)[0]
    position, orientation = p.getBasePositionAndOrientation(plane_id)
    if int(shape[2]) != p.GEOM_BOX:
        raise RuntimeError("the ground plane is no longer a box; the C++ "
                           "side models it as one")
    return {
        "shape": "box",
        "full_size_m": [float(v) for v in shape[3]],
        "center_m": [float(position[index]) + float(shape[5][index])
                     for index in range(3)],
        "body_orientation_xyzw": [float(v) for v in orientation],
        "local_frame_orientation_xyzw": [float(v) for v in shape[6]],
        "note": "pybullet_data plane.urdf: a box, not a half space. The "
                "size is the full side length, as getCollisionShapeData "
                "reports it.",
    }


def feasibility_settings(robot_id, robot):
    from src.constraints.feasibility_checker import FeasibilityChecker

    checker = FeasibilityChecker(
        robot_id, robot.movable_joints, robot.lower_limits, robot.upper_limits,
        obstacle_ids=[], check_self_collision=True, safety_distance=0.03,
        clearance_query_distance=0.5,
    )
    return {
        "safety_distance_m": float(checker.safety_distance),
        "clearance_query_distance_m": float(checker.clearance_query_distance),
        "check_self_collision": bool(checker.check_self_collision),
        "self_collision_pairs": [[int(a), int(b)]
                                 for a, b in checker.self_collision_pairs],
        "ground_plane_ignored_links": [-1],
        "note": "from scripts/validation/torque_feasibility_rate.py. A "
                "sample is infeasible if a joint is outside its limits, if "
                "any obstacle distance is <= 0, if the smallest obstacle "
                "distance is below the safety distance, or if any "
                "non-adjacent pair of links touches. A pair further apart "
                "than the query distance is not considered at all, so a "
                "configuration with nothing nearby has no clearance "
                "number rather than a large one.",
    }


def versions(v1_root):
    import importlib.metadata as metadata

    import pybullet
    commit = subprocess.run(
        ["git", "-C", v1_root, "rev-parse", "HEAD"],
        capture_output=True, text=True, check=True,
    ).stdout.strip()
    return {
        "prototype_commit": commit,
        "python": sys.version.split()[0],
        "platform": platform.platform(),
        "numpy": metadata.version("numpy"),
        "scipy": metadata.version("scipy"),
        "toppra": metadata.version("toppra"),
        "pybullet": metadata.version("pybullet"),
        "pybullet_api": pybullet.getAPIVersion(),
    }


def main():
    global TRIALS
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--v1", required=True,
                        help="path to a v1.0 checkout (read-only)")
    parser.add_argument("--out", required=True, help="golden data directory")
    parser.add_argument("--part", default="all",
                        choices=["all", "dynamics", "collision",
                                 "feasibility", "benchmark", "torques"])
    parser.add_argument("--trials", type=int, default=TRIALS,
                        help="trials per condition; only the full 20 can be "
                             "checked against the committed run")
    arguments = parser.parse_args()
    TRIALS = arguments.trials

    v1_root = os.path.abspath(arguments.v1)
    out_dir = os.path.abspath(arguments.out)
    os.makedirs(out_dir, exist_ok=True)
    sys.path.insert(0, v1_root)
    os.chdir(v1_root)

    import yaml
    with open("configs/scenarios.yaml", encoding="utf-8") as handle:
        scenarios = yaml.safe_load(handle)["scenarios"]
    from src.constraints.torque_checker import load_published_torque_limits
    torque_limits = load_published_torque_limits()

    manifest_path = os.path.join(out_dir, "manifest.json")
    manifest = {}
    if os.path.exists(manifest_path):
        with open(manifest_path, encoding="utf-8") as handle:
            manifest = json.load(handle)
    manifest.update({
        "generated_by": "tools/export_golden.py",
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "versions": versions(v1_root),
        "published_torque_limits_nm": torque_limits,
        "velocity_limits_rad_s": REAL_VELOCITY_LIMITS_RAD_S,
        "acceleration_limit_rad_s2": ACCELERATION,
        "start_q": START_Q,
        "trials_per_condition": TRIALS,
        "benchmark_seed": SEED,
    })

    scene = describe_scene(scenarios)
    write_json(os.path.join(out_dir, "scene.json"), scene)

    if arguments.part in ("all", "dynamics"):
        manifest["inverse_dynamics"] = export_dynamics(out_dir, scene)
    if arguments.part in ("all", "collision"):
        manifest["collision"] = export_collision(out_dir, scene, scenarios)
    if arguments.part in ("all", "feasibility"):
        manifest["feasibility"] = export_feasibility(out_dir, scene, scenarios)
    if arguments.part in ("all", "benchmark"):
        manifest["benchmark"] = export_benchmark(out_dir, v1_root, scenarios)
    if arguments.part in ("all", "torques"):
        manifest["torques"] = export_torques(out_dir)

    write_json(manifest_path, manifest)
    log(f"manifest at {manifest_path}")


if __name__ == "__main__":
    main()
