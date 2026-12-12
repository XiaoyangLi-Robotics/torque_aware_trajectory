#!/usr/bin/env python3
"""Move each trial's spline into one file per (scenario, trial).

The three timing conditions differ only in how a path is timed, never in
the path itself, so all three fit the identical spline. Storing it three
times triples the size of the golden data for nothing -- and leaves three
copies that could silently disagree.

This checks that they do agree (byte for byte, at full float precision),
writes one copy to splines/<scenario>/trial_XXXX.json, and replaces the
copies with a reference to it. A disagreement is an error, not something
to merge: it would mean the geometric path depends on the timing
condition, which the port's whole comparison assumes it does not.

  python tools/split_splines.py --golden test/golden
"""
import argparse
import json
import os


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--golden", required=True)
    arguments = parser.parse_args()

    root = os.path.join(arguments.golden, "trajectories")
    before = sum(
        os.path.getsize(os.path.join(directory, name))
        for directory, _, names in os.walk(root) for name in names
    )
    splines = {}
    disagreements = []
    trial_files = []
    for scenario in sorted(os.listdir(root)):
        for condition in sorted(os.listdir(os.path.join(root, scenario))):
            directory = os.path.join(root, scenario, condition)
            for name in sorted(os.listdir(directory)):
                path = os.path.join(directory, name)
                with open(path, encoding="utf-8") as handle:
                    trial = json.load(handle)
                parameterization = trial.get("parameterization")
                if not parameterization or "spline" not in parameterization:
                    continue
                key = (scenario, name)
                encoded = json.dumps(parameterization["spline"], sort_keys=True)
                if key in splines and splines[key] != encoded:
                    disagreements.append(f"{scenario}/{condition}/{name}")
                splines.setdefault(key, encoded)
                trial_files.append((path, trial, scenario, name))

    if disagreements:
        raise SystemExit(
            "the spline differs between conditions for: "
            + ", ".join(disagreements)
        )

    for (scenario, name), encoded in splines.items():
        destination = os.path.join(arguments.golden, "splines", scenario)
        os.makedirs(destination, exist_ok=True)
        with open(os.path.join(destination, name), "w", encoding="utf-8") as handle:
            handle.write(encoded)

    for path, trial, scenario, name in trial_files:
        trial["parameterization"].pop("spline", None)
        trial["parameterization"]["spline_file"] = f"splines/{scenario}/{name}"
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(trial, handle, separators=(",", ":"))

    after = sum(
        os.path.getsize(os.path.join(directory, name))
        for base in (root, os.path.join(arguments.golden, "splines"))
        for directory, _, names in os.walk(base) for name in names
    )
    print(f"{len(splines)} splines, each shared by "
          f"{len(trial_files) // max(1, len(splines))} conditions, all identical")
    print(f"{before / 1e6:.1f} MB -> {after / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
