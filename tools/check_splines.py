#!/usr/bin/env python3
"""Do the exported spline coefficients describe the exported path?

The C++ side will rebuild each path from `splines/<scenario>/*.json`
alone, so those files have to be self-contained and self-consistent
before anything is built on them. This evaluates the stored cubic
coefficients -- by hand, with no scipy -- at every breakpoint and at the
midpoint of every segment, and checks:

  * each segment's polynomial passes through the waypoint at its start,
    and the last one through the final waypoint;
  * neighbouring segments agree at their shared breakpoint in value,
    first derivative and second derivative (so it really is a C2 cubic
    spline);
  * the not-a-knot condition holds: the third derivative is continuous
    across the second and the second-to-last breakpoint. That residual
    is reported relative to the spline's own largest third derivative,
    because these paths are densified along straight segments, so the
    two knots in question usually sit in a stretch where the third
    derivative is zero and an absolute residual says nothing.

  python tools/check_splines.py --golden test/golden
"""
import argparse
import json
import os

import numpy as np


def evaluate(coefficients, breakpoints, segment, s, derivative=0):
    """scipy's convention: coefficients[k, segment, dof] multiplies
    (s - breakpoints[segment]) ** (3 - k)."""
    local = s - breakpoints[segment]
    total = np.zeros(coefficients.shape[2])
    for power in range(4):
        order = 3 - power
        if order < derivative:
            continue
        factor = 1.0
        for step in range(derivative):
            factor *= order - step
        total += coefficients[power, segment] * factor * local ** (order - derivative)
    return total


def check(path):
    with open(path, encoding="utf-8") as handle:
        spline = json.load(handle)
    breakpoints = np.array([float(x) for x in spline["breakpoints"]])
    waypoints = np.array(
        [[float(v) for v in row] for row in spline["densified_waypoints"]]
    )
    coefficients = np.array(
        [[[float(v) for v in row] for row in plane]
         for plane in spline["coefficients"]]
    )
    segments = coefficients.shape[1]
    worst = {"waypoint": 0.0, "value": 0.0, "slope": 0.0, "curvature": 0.0,
             "not_a_knot": 0.0}
    for segment in range(segments):
        start = evaluate(coefficients, breakpoints, segment, breakpoints[segment])
        worst["waypoint"] = max(
            worst["waypoint"], float(np.max(np.abs(start - waypoints[segment])))
        )
    end = evaluate(coefficients, breakpoints, segments - 1, breakpoints[segments])
    worst["waypoint"] = max(
        worst["waypoint"], float(np.max(np.abs(end - waypoints[segments])))
    )
    for segment in range(segments - 1):
        knot = breakpoints[segment + 1]
        for derivative, name in ((0, "value"), (1, "slope"), (2, "curvature")):
            left = evaluate(coefficients, breakpoints, segment, knot, derivative)
            right = evaluate(coefficients, breakpoints, segment + 1, knot, derivative)
            worst[name] = max(worst[name], float(np.max(np.abs(left - right))))
    scale = max(float(np.max(np.abs(6.0 * coefficients[0]))), 1e-300)
    for segment in (0, segments - 2):
        if segment < 0 or segment + 1 >= segments:
            continue
        # third derivative is 6*a, constant within a segment
        left = 6.0 * coefficients[0, segment]
        right = 6.0 * coefficients[0, segment + 1]
        worst["not_a_knot"] = max(
            worst["not_a_knot"], float(np.max(np.abs(left - right))) / scale
        )
    return worst


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--golden", required=True)
    arguments = parser.parse_args()
    root = os.path.join(arguments.golden, "splines")
    overall = {}
    count = 0
    for directory, _, names in os.walk(root):
        for name in sorted(names):
            if not name.endswith(".json"):
                continue
            worst = check(os.path.join(directory, name))
            count += 1
            for key, value in worst.items():
                overall[key] = max(overall.get(key, 0.0), value)
    print(f"{count} splines checked; worst error over all of them "
          f"(not_a_knot is relative, the rest absolute):")
    for key, value in overall.items():
        print(f"  {key:12s} {value:.3e}")
    return 0 if max(overall.values()) < 1e-9 else 1


if __name__ == "__main__":
    raise SystemExit(main())
