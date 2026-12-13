#!/usr/bin/env python3
"""The README's torque figure: one query, 7 kg, TOTG against this plugin.

For each sample, the highest torque utilization across the seven axes
(|tau| / published limit), against time, with the limit at 100 %. The
data are the per-axis curves compare_time_parameterization already wrote
for the rule-picked query; nothing is recomputed here. The full figures,
every axis at both payloads, are drawn by plot_torque_utilization.py.

Writes a light and a dark version, for the README's <picture> element.

    python3 scripts/plot_headline.py results large_box
"""
import csv
import os
import sys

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


def draw(results, scenario, mode):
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

    ax.axhline(100.0, color=c["text"], linewidth=1.2, linestyle=(0, (4, 3)))
    ax.text(0.0, 102.5, "torque limit, 100 %", color=c["secondary"],
            fontsize=10, va="bottom")

    # Label offsets in points from each curve's peak: TOTG's sits beside
    # its peak; the plugin's peak is just under the limit line, so its
    # label goes up into the empty band above, with a leader.
    offsets = [(10, 4), (14, 30)]
    for (label, (t, y)), color, offset in zip(curves, c["series"], offsets):
        ax.plot(t, y, color=color, linewidth=2.0, solid_capstyle="round")
        i = max(range(len(y)), key=y.__getitem__)
        ax.plot([t[i]], [y[i]], "o", markersize=8, color=color,
                markeredgecolor=c["surface"], markeredgewidth=2, zorder=3)
        leader = None if offset[1] < 10 else dict(
            arrowstyle="-", color=c["secondary"], linewidth=0.8,
            shrinkA=2, shrinkB=6)
        ax.annotate(f"{label}: peak {y[i]:.0f} %, {t[-1]:.2f} s",
                    (t[i], y[i]), xytext=offset, textcoords="offset points",
                    color=c["text"], fontsize=10, va="bottom",
                    arrowprops=leader)

    ax.set_xlabel("time (s)", color=c["secondary"])
    ax.set_ylabel("highest axis torque\n(% of its limit)", color=c["secondary"])
    ax.set_ylim(0, 160)
    ax.set_xlim(0, max(curve[1][0][-1] for curve in curves) * 1.02)
    ax.grid(axis="y", color=c["grid"], linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(c["axis"])
    ax.tick_params(colors=c["secondary"], length=0)
    fig.tight_layout()
    out = os.path.join(results, f"headline_{scenario}_7kg_{mode}.png")
    fig.savefig(out, facecolor=c["surface"])
    plt.close(fig)
    print(f"wrote {out}")


if __name__ == "__main__":
    for mode in MODES:
        draw(sys.argv[1], sys.argv[2], mode)
