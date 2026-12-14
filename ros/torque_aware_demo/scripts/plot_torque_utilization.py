#!/usr/bin/env python3
"""Draws the four-way comparison from what compare_time_parameterization
measured: per-axis torque utilization against time, for each method and
each payload, with the limit drawn across it. The curves are the motion
joint_trajectory_controller executes from each method's waypoints, its
interpolation between them every 1 ms and at every waypoint; the peak
and the verdict in each title are judged on that motion.

    python3 plot_torque_utilization.py <results_dir> [--out <dir>]

Reads utilization_<scenario>_<method>_<payload>.csv and
curves_<scenario>.csv; writes torque_utilization_<scenario>.png. It
computes nothing: every number on the page came out of the C++ run.
"""
import argparse
import csv
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

METHODS = [("totg", "MoveIt TOTG"), ("torque_aware", "torque-aware")]
PAYLOADS = [("0kg", "unloaded"), ("7kg", "7 kg payload")]
# Distinguishable without colour, because this ends up in a PDF someone
# prints: seven axes, seven line styles cycling over three widths.
AXIS_COLOURS = ["#1f77b4", "#d62728", "#2ca02c", "#9467bd",
                "#ff7f0e", "#17becf", "#8c564b"]


def read_curve(path):
    with open(path, newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    times = [float(row["time_s"]) for row in rows]
    axes = [[float(row[f"axis_{i}"]) for row in rows] for i in range(1, 8)]
    return times, axes


def read_summary(path):
    key = {}
    with open(path, newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            tag = "%.0fkg" % float(row["payload_kg"])
            key[(row["method"], tag)] = row
    return key


def plot(results, scenario, out_dir):
    summary = read_summary(os.path.join(results, f"curves_{scenario}.csv"))
    figure, panels = plt.subplots(2, 2, figsize=(11, 7.2), sharey=True)
    highest = 1.05
    for column, (method, method_label) in enumerate(METHODS):
        for row, (payload, payload_label) in enumerate(PAYLOADS):
            panel = panels[row][column]
            name = f"utilization_{scenario}_{method}_{payload}.csv"
            times, axes = read_curve(os.path.join(results, name))
            for index, values in enumerate(axes):
                panel.plot(times, values, linewidth=1.3,
                           color=AXIS_COLOURS[index], label=f"A{index + 1}")
                highest = max(highest, max(values))
            panel.axhline(1.0, color="black", linewidth=1.4, linestyle="--")
            panel.annotate("torque limit", xy=(0.012, 1.0),
                           xycoords=("axes fraction", "data"),
                           va="bottom", fontsize=8)
            entry = summary.get((method, payload))
            verdict = ""
            if entry is not None:
                verdict = (" -- %.3f s, peak %.1f%%%s"
                           % (float(entry["duration_s"]),
                              100.0 * float(entry["max_utilization"]),
                              "" if entry["certified"] == "yes"
                              else ", OVER LIMIT"))
            panel.set_title(f"{method_label}, {payload_label}{verdict}",
                            fontsize=10)
            panel.grid(alpha=0.25)
            if row == 1:
                panel.set_xlabel("time (s)")
            if column == 0:
                panel.set_ylabel("|torque| / limit")
    panels[0][0].set_ylim(0.0, 1.08 * highest)
    handles, labels = panels[0][0].get_legend_handles_labels()
    figure.legend(handles, labels, loc="lower center", ncol=7, frameon=False,
                  bbox_to_anchor=(0.5, -0.005))
    figure.suptitle(
        f"{scenario}: the same planned path, timed two ways, at two loads"
        " -- as the controller executes it, every 1 ms",
        fontsize=12)
    figure.tight_layout(rect=(0, 0.045, 1, 0.97))
    target = os.path.join(out_dir, f"torque_utilization_{scenario}.png")
    figure.savefig(target, dpi=150)
    plt.close(figure)
    return target


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("results")
    parser.add_argument("--out", default=None)
    arguments = parser.parse_args()
    out_dir = arguments.out or arguments.results
    os.makedirs(out_dir, exist_ok=True)
    scenarios = sorted(
        name[len("curves_"):-len(".csv")]
        for name in os.listdir(arguments.results)
        if name.startswith("curves_") and name.endswith(".csv"))
    if not scenarios:
        sys.exit(f"no curves_*.csv in {arguments.results}")
    for scenario in scenarios:
        print("wrote", plot(arguments.results, scenario, out_dir))


if __name__ == "__main__":
    main()
