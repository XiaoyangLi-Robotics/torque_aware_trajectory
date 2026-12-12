"""Time the prototype's time parameterization, trial by trial.

The benchmark CSVs the prototype writes time the planners, not the
parameterization, so there is no recorded number to compare a C++ run
against. This replays the parameterization alone, on the same paths and
the same limits the golden data records, and writes one wall-clock time
per trial.

It calls the prototype's own parameterize_path, so what is measured is
what the prototype does: fit the spline, build the constraints (with
PyBullet's inverse dynamics behind the torque one), solve, rescale and
sample.

Run it against a v1.0 checkout:
  python tools/time_python_parameterization.py \
      --v1 <path to the v1.0 checkout> --golden test/golden --out times.csv
"""

import argparse
import json
import os
import statistics
import sys
import time


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--v1", required=True, help="a v1.0 checkout")
    parser.add_argument("--golden", default="test/golden")
    parser.add_argument("--out", required=True)
    parser.add_argument("--repeats", type=int, default=1,
                        help="times to run each trial; the fastest is kept, "
                             "since a slower run only measures interference")
    arguments = parser.parse_args()

    v1_root = os.path.abspath(arguments.v1)
    sys.path.insert(0, v1_root)
    os.chdir(v1_root)

    import pybullet as p
    from src.constraints.payload_model import load_robot_with_payload
    from src.constraints.torque_checker import make_inverse_dynamics_fn
    from src.planning.trajectory_parameterization import parameterize_path

    golden = os.path.abspath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", arguments.golden
    )) if not os.path.isabs(arguments.golden) else arguments.golden

    trials = []
    for directory, _, files in os.walk(os.path.join(golden, "trajectories")):
        for name in sorted(files):
            if name.startswith("trial_") and name.endswith(".json"):
                trials.append(os.path.join(directory, name))
    trials.sort()
    print(f"{len(trials)} trials", flush=True)

    # One PyBullet client per payload, reused; payload_model warns that
    # loading the arm twice into one client is what you must not do.
    clients = {}
    dynamics = {}
    for payload in (0.0, 7.0):
        client = p.connect(p.DIRECT)
        body = load_robot_with_payload(payload, physics_client_id=client)
        clients[payload] = client
        dynamics[payload] = make_inverse_dynamics_fn(
            body.robot_id, body.movable_joints, physics_client_id=client
        )

    rows = []
    for index, trial_file in enumerate(trials):
        with open(trial_file, encoding="utf-8") as handle:
            trial = json.load(handle)
        record = trial["parameterization"]
        condition = trial["condition"]
        keywords = {}
        if record.get("torque_limits") is not None:
            payload = 7.0 if condition == "constrained_payload" else 0.0
            keywords["torque_limits"] = record["torque_limits"]
            keywords["inverse_dynamics_fn"] = dynamics[payload]

        best = None
        for _ in range(max(1, arguments.repeats)):
            start = time.perf_counter()
            parameterize_path(
                record["path"],
                record["velocity_limits"],
                record["acceleration_limits"],
                record["sample_period_sec"],
                max_waypoint_spacing=record["max_waypoint_spacing"],
                **keywords,
            )
            elapsed = time.perf_counter() - start
            best = elapsed if best is None else min(best, elapsed)
        rows.append((trial["scenario"], condition, trial["trial_id"], best))
        if (index + 1) % 20 == 0:
            print(f"  {index + 1}/{len(trials)}", flush=True)

    for client in clients.values():
        p.disconnect(client)

    with open(arguments.out, "w", encoding="utf-8", newline="\n") as handle:
        handle.write("scenario,condition,trial_id,seconds\n")
        for scenario, condition, trial_id, seconds in rows:
            handle.write(f"{scenario},{condition},{trial_id},{seconds!r}\n")

    times = sorted(row[3] for row in rows)
    print(f"median {statistics.median(times):.4f} s   "
          f"min {times[0]:.4f}   max {times[-1]:.4f}   n={len(times)}")
    for condition in ("baseline", "constrained_empty", "constrained_payload"):
        subset = sorted(row[3] for row in rows if row[1] == condition)
        if subset:
            print(f"  {condition:20s} median {statistics.median(subset):.4f} s"
                  f"   min {subset[0]:.4f}   max {subset[-1]:.4f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
