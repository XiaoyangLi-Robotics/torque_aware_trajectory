#!/usr/bin/env python3
"""Tables for the grid, the dense torque check and the timing, from the
per-run CSVs `followup_experiments` writes; E1-E3 decided as fixed in
docs/grid_preregistration.md.

    python3 scripts/summarize_followup.py results/followup/run_*.csv
"""
import collections
import csv
import math
import statistics
import sys

ACC = ["10", "20", "40", "60"]
PAY = ["0", "2", "7"]


def load(path):
    with open(path, newline="", encoding="utf-8") as handle:
        return [r for r in csv.DictReader(handle) if r["planned"] == "yes"]


def pick(rows, method, acc, pay):
    return [r for r in rows if r["method"] == method and r["acceleration"] == acc
            and r["payload_kg"] == pay]


def p95(values):
    """Nearest rank: the smallest value with at least 95 % at or below."""
    s = sorted(values)
    return s[math.ceil(0.95 * len(s)) - 1]


def main(paths):
    runs = [load(p) for p in paths]
    n = len(runs)

    # ---------------------------------------------------------- dense check
    print("## Dense torque check, 60 rad/s^2\n")
    print("Over the limit (of planned test queries) / worst multiple.\n")
    print("| run | method | payload | 20 ms samples | 1 ms, library spline (a) "
          "| 1 ms, controller quintic (b) |")
    print("| --- | --- | --- | --- | --- | --- |")
    for i, rows in enumerate(runs, 1):
        for method, label in (("totg", "TOTG"), ("ours", "plugin")):
            for pay in ("0", "7"):
                rr = pick(rows, method, "60", pay)
                cells = []
                for key in ("utilization_20ms", "spline_1ms_utilization",
                            "jtc_1ms_utilization"):
                    v = [float(r[key]) for r in rr]
                    cells.append(f"{sum(x > 1 for x in v)} of {len(v)} / {max(v):.4f}x")
                print(f"| {i} | {label} | {pay} kg | " + " | ".join(cells) + " |")

    print("\n### Where the plugin goes over under (b)\n")
    for pay in ("0", "7"):
        over = [r for rows in runs for r in pick(rows, "ours", "60", pay)
                if float(r["jtc_1ms_utilization"]) > 1]
        if not over:
            print(f"* {pay} kg: none")
            continue
        axes = collections.Counter(int(r["jtc_1ms_axis"]) for r in over)
        jumps = [float(r["jtc_1ms_accel_jump"]) for r in over]
        excess = [float(r["jtc_1ms_utilization"]) - 1 for r in over]
        print(f"* {pay} kg: {len(over)} trajectories over across the {n} runs; "
              f"worst axis {dict(sorted(axes.items()))}; acceleration change "
              f"across the interval holding the worst sample, on that axis: "
              f"median {statistics.median(jumps):.1f}, min {min(jumps):.1f}, "
              f"max {max(jumps):.1f} rad/s^2; excess over the limit median "
              f"{100 * statistics.median(excess):.1f} %, max {100 * max(excess):.1f} %")
        worst = sorted(over, key=lambda r: -float(r["jtc_1ms_utilization"]))[:5]
        for r in worst:
            print(f"  * {r['scenario']} trial {r['trial']}: "
                  f"{float(r['jtc_1ms_utilization']):.4f}x on axis {r['jtc_1ms_axis']} "
                  f"at t = {float(r['jtc_1ms_time_s']):.3f} s of "
                  f"{float(r['duration_s']):.3f} s; 20 ms check "
                  f"{float(r['utilization_20ms']):.4f}x; acceleration change "
                  f"{float(r['jtc_1ms_accel_jump']):.1f} rad/s^2")

    # --------------------------------------------------------------- timing
    print("\n## Computation time of adapt(), 60 rad/s^2, milliseconds\n")
    print("| run | method | median | P95 | max |")
    print("| --- | --- | --- | --- | --- |")
    for i, rows in enumerate(runs, 1):
        for method, pay, label in (("totg", "0", "TOTG"),
                                   ("ours", "0", "plugin, 0 kg"),
                                   ("ours", "7", "plugin, 7 kg")):
            t = [1e3 * float(r["adapt_s"]) for r in pick(rows, method, "60", pay)]
            print(f"| {i} | {label} | {statistics.median(t):.2f} | {p95(t):.2f} | "
                  f"{max(t):.2f} |")

    # ----------------------------------------------------------------- grid
    print("\n## Grid: acceleration limit x payload\n")
    print("| run | a (rad/s^2) | payload | TOTG over | TOTG worst | plugin over "
          "| plugin worst | median plugin / TOTG |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- |")
    cell = collections.defaultdict(list)
    plugin_over_total = 0
    for i, rows in enumerate(runs, 1):
        for acc in ACC:
            for pay in PAY:
                t = {(r["scenario"], r["trial"]): r for r in pick(rows, "totg", acc, pay)}
                o = {(r["scenario"], r["trial"]): r for r in pick(rows, "ours", acc, pay)}
                tu = [float(r["utilization_20ms"]) for r in t.values()]
                ou = [float(r["utilization_20ms"]) for r in o.values()]
                ratio = statistics.median(float(o[k]["duration_s"]) /
                                          float(t[k]["duration_s"]) for k in o)
                t_over = sum(x > 1 for x in tu)
                o_over = sum(x > 1 for x in ou)
                plugin_over_total += o_over
                cell[(acc, pay)].append((t_over, ratio))
                print(f"| {i} | {acc} | {pay} kg | {t_over} of {len(tu)} | "
                      f"{max(tu):.3f}x | {o_over} of {len(ou)} | {max(ou):.4f}x | "
                      f"{ratio:.3f} |")

    print("\n### Per cell, median over the runs\n")
    print("| a \\ payload | " + " | ".join(f"{p} kg" for p in PAY) + " |")
    print("| --- | " + " | ".join("---" for _ in PAY) + " |")
    med_over = {k: statistics.median(x[0] for x in v) for k, v in cell.items()}
    med_ratio = {k: statistics.median(x[1] for x in v) for k, v in cell.items()}
    for acc in ACC:
        print(f"| {acc} | " + " | ".join(
            f"TOTG over {med_over[(acc, p)]:g}, ratio {med_ratio[(acc, p)]:.3f}"
            for p in PAY) + " |")

    print("\n### Expectations\n")
    e1_fail = [(i + 1, p, x[1]) for p in PAY
               for i, x in enumerate(cell[("10", p)]) if x[1] > 1.05]
    print(f"E1 (a = 10: ratio <= 1.05 at every payload, every run): "
          + ("holds" if not e1_fail else f"does not hold; failing (run, payload, ratio): {e1_fail}"))

    def monotone(values, tol):
        fails = []
        for p in PAY:
            for a0, a1 in zip(ACC, ACC[1:]):
                if values[(a1, p)] < values[(a0, p)] - tol:
                    fails.append(f"{p} kg: {a0}->{a1} ({values[(a0, p)]:g} -> {values[(a1, p)]:g})")
        for a in ACC:
            for p0, p1 in zip(PAY, PAY[1:]):
                if values[(a, p1)] < values[(a, p0)] - tol:
                    fails.append(f"{a} rad/s^2: {p0}->{p1} kg ({values[(a, p0)]:g} -> {values[(a, p1)]:g})")
        return fails

    f2 = monotone(med_over, 0)
    print("E2 (TOTG over-the-limit count never decreases with a or payload): "
          + ("holds" if not f2 else "does not hold; " + "; ".join(f2)))
    f3 = monotone({k: round(v, 6) for k, v in med_ratio.items()}, 0.005)
    print("E3 (plugin ratio never decreases by more than 0.005 with a or payload): "
          + ("holds" if not f3 else "does not hold; " + "; ".join(f3)))
    print(f"Plugin over the limit at 20 ms, all cells, all runs: {plugin_over_total}")


if __name__ == "__main__":
    main(sys.argv[1:])
