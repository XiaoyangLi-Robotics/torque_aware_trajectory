#!/usr/bin/env python3
"""Tables for the probing strategies of the controller recheck, from the
CSVs `probing_comparison` writes.

    python3 scripts/summarize_probing.py results/probing/run_?.csv

Per run, payload and strategy: over the limit under joint_trajectory_
controller's own interpolation at 1, 0.1 and 0.02 ms; the worst at
0.02 ms; the stretch over the shipped output, median and mean; the
recheck's own computation time, median, P95 and max; probes per
trajectory. Then how far the library's quintic is from the controller's.
"""
import csv
import math
import statistics
import sys

STRATEGIES = {
    "A": "A: every 0.1 ms",
    "B": "B: 1 ms + acceleration extrema",
    "C": "C: 1 ms, then 0.1 ms",
    "D": "D: B, then 0.1 ms",
}


def p95(values):
    s = sorted(values)
    return s[math.ceil(0.95 * len(s)) - 1]


def main(paths):
    print("| run | payload | strategy | over at 1 / 0.1 / 0.02 ms | worst at 0.02 ms "
          "| median stretch | mean stretch | recheck ms: median / P95 / max | probes, median |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    agg = {}
    gaps = []
    for i, path in enumerate(paths, 1):
        with open(path, newline="", encoding="utf-8") as h:
            rows = list(csv.DictReader(h))
        gaps += [(float(r["library_vs_jtc_acceleration"]),
                  float(r["library_vs_jtc_utilization"])) for r in rows]
        for pay in ("0", "7"):
            for s, label in STRATEGIES.items():
                rr = [r for r in rows if r["payload_kg"] == pay and r["strategy"] == s]
                over = [sum(float(r[k]) > 1 for r in rr)
                        for k in ("jtc_1ms", "jtc_0p1ms", "jtc_0p02ms")]
                worst = max(float(r["jtc_0p02ms"]) for r in rr)
                st = [float(r["duration_s"]) / float(r["duration_before_s"]) for r in rr]
                t = [1e3 * float(r["recheck_s"]) for r in rr]
                pr = statistics.median(int(r["probes"]) for r in rr)
                agg.setdefault((pay, s), []).append(
                    (over, worst, statistics.median(st), statistics.mean(st),
                     statistics.median(t), p95(t), max(t)))
                print(f"| {i} | {pay} kg | {label} | {over[0]} / {over[1]} / {over[2]} of "
                      f"{len(rr)} | {worst:.4f}x | {statistics.median(st):.3f} | "
                      f"{statistics.mean(st):.3f} | {statistics.median(t):.1f} / "
                      f"{p95(t):.1f} / {max(t):.1f} | {pr:.0f} |")

    print("\n### Over the runs (range across runs)\n")
    print("| payload | strategy | over at 0.02 ms | worst at 0.02 ms | median stretch "
          "| mean stretch | recheck median ms | recheck P95 ms |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- |")
    for pay in ("0", "7"):
        for s, label in STRATEGIES.items():
            a = agg[(pay, s)]
            o = [x[0][2] for x in a]
            rng = lambda k, f: f"{f.format(min(x[k] for x in a))} to {f.format(max(x[k] for x in a))}"
            print(f"| {pay} kg | {label} | {min(o)} to {max(o)} | {max(x[1] for x in a):.4f}x | "
                  f"{rng(2, '{:.3f}')} | {rng(3, '{:.3f}')} | {rng(4, '{:.1f}')} | "
                  f"{rng(5, '{:.1f}')} |")

    print(f"\nLibrary quintic against joint_trajectory_controller's, on the same 1 ms "
          f"probes, over {len(gaps) // 4} trajectories: largest acceleration difference "
          f"{max(g[0] for g in gaps):.2e} rad/s^2, largest difference in worst "
          f"utilization {max(g[1] for g in gaps):.2e}.")


if __name__ == "__main__":
    main(sys.argv[1:])
