#!/usr/bin/env python3
"""The README's torque figure: one query, 7 kg, TOTG against this plugin.

At each instant, the highest torque utilization across the seven axes
(|tau| / published limit), against time, with the limit at 100 %. Both
curves are the motion joint_trajectory_controller executes from each
method's waypoints -- its interpolation between them, every 1 ms and at
every waypoint -- as compare_time_parameterization wrote them for the
query; nothing is recomputed here. The full figures, every axis at both
payloads, are drawn by plot_torque_utilization.py.

Writes a light and a dark version, for the README's <picture> element.

    python3 scripts/plot_headline.py results/curves_executed large_box \
        --out results
"""
import argparse
import csv
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

# The reference chart palette: categorical slots 1 and 2, the neutral
# inks, per mode.
MODES = {
    "light": dict(surface="#ffffff", text="#191919", secondary="#666666",
                  grid="#e7e7e7", axis="#c2c2c2",
                  series=("#257de0", "#f47230")),
    "dark": dict(surface="#191919", text="#efefef", secondary="#9c9c9c",
                 grid="#303030", axis="#474747",
                 series=("#338ced", "#e76624")),
}


def peak_curve(path):
    times, peaks = [], []
    with open(path, newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            times.append(float(row["time_s"]))
            peaks.append(100.0 * max(float(v) for k, v in row.items()
                                     if k.startswith("axis_")))
    return times, peaks


def draw(results, scenario, mode, out_dir):
    c = MODES[mode]
    curves = [
        ("MoveIt TOTG", peak_curve(os.path.join(
            results, f"utilization_{scenario}_totg_7kg.csv"))),
        ("this plugin", peak_curve(os.path.join(
            results, f"utilization_{scenario}_torque_aware_7kg.csv"))),
    ]
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11})
    fig, ax = plt.subplots(figsize=(8, 3.6), dpi=150)
    fig.patch.set_facecolor(c["surface"])
    ax.set_facecolor(c["surface"])

    end = max(curve[1][0][-1] for curve in curves)
    ax.axhline(100.0, color=c["text"], linewidth=1.2, linestyle=(0, (4, 3)))
    ax.text(end, 104, "torque limit, 100 %", color=c["secondary"],
            fontsize=10, va="bottom", ha="right")

    # The peaks can be far apart -- several times the limit against just
    # under it -- so the labels go in a legend rather than beside the
    # peaks, where one of them would sit on the other curve.
    highest = 0.0
    for (label, (t, y)), color in zip(curves, c["series"]):
        i = max(range(len(y)), key=y.__getitem__)
        highest = max(highest, y[i])
        ax.plot(t, y, color=color, linewidth=2.0, solid_capstyle="round",
                label=f"{label}: peak {y[i]:.1f} %, {t[-1]:.2f} s")
        ax.plot([t[i]], [y[i]], "o", markersize=8, color=color,
                markeredgecolor=c["surface"], markeredgewidth=2, zorder=3)
    legend = ax.legend(loc="upper right", frameon=False, fontsize=10,
                       handlelength=1.6)
    for text in legend.get_texts():
        text.set_color(c["text"])

    ax.set_xlabel("time (s)", color=c["secondary"])
    ax.set_ylabel("highest axis torque\n(% of its limit)", color=c["secondary"])
    ax.set_ylim(0, max(160.0, 50.0 * (int(highest * 1.1 / 50.0) + 1)))
    ax.set_xlim(0, end * 1.02)
    ax.grid(axis="y", color=c["grid"], linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(c["axis"])
    ax.tick_params(colors=c["secondary"], length=0)
    fig.tight_layout()
    out = os.path.join(out_dir, f"headline_{scenario}_7kg_{mode}.png")
    fig.savefig(out, facecolor=c["surface"])
    plt.close(fig)
    print(f"wrote {out}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("results")
    parser.add_argument("scenario")
    parser.add_argument("--out", default=None)
    arguments = parser.parse_args()
    for mode in MODES:
        draw(arguments.results, arguments.scenario, mode,
             arguments.out or arguments.results)
