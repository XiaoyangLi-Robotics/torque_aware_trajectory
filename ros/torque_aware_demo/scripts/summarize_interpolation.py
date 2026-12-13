#!/usr/bin/env python3
"""Tables for the output variants under joint_trajectory_controller's
interpolation, from the CSVs `interpolation_diagnosis` writes.

    python3 scripts/summarize_interpolation.py results/interpolation/run_?.csv

For each run and payload, every variant: over the limit at 1 ms under
the controller's interpolation, the worst multiple, and the median over
queries of its duration over the current output's (20 ms, with
accelerations, no recheck) and over TOTG's. Then the tau(s) check and
the adapter agreement.
"""
import csv
import statistics
import sys

VARIANTS = [(p, a, r) for r in ("no", "1ms", "0.1ms") for a in ("yes", "no")
            for p in ("20", "5", "2")]


def label(period, acc, recheck):
    kind = "quintic" if acc == "yes" else "cubic"
    return f"{period} ms, {kind}" + ("" if recheck == "no" else f", {recheck.replace('ms', ' ms')} recheck")


def key(r):
    return (r["scenario"], r["trial"])


def main(paths):
    print("| run | payload | variant | over at 1 ms | worst at 1 ms | over / worst at 0.1 ms "
          "| at its waypoints | median / current | mean / current | max / current "
          "| median / TOTG |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    agg = {}
    for i, path in enumerate(paths, 1):
        with open(path, newline="", encoding="utf-8") as h:
            rows = list(csv.DictReader(h))
        for pay in ("0", "7"):
            sel = [r for r in rows if r["payload_kg"] == pay]
            base = {key(r): float(r["duration_s"]) for r in sel
                    if (r["period_ms"], r["accelerations"], r["recheck"]) == ("20", "yes", "no")}
            for v in VARIANTS:
                rr = [r for r in sel if (r["period_ms"], r["accelerations"], r["recheck"]) == v]
                u = [float(r["util_1ms"]) for r in rr]
                f = [float(r["util_0p1ms"]) for r in rr]
                wp = [float(r["util_at_waypoints"]) for r in rr]
                rc = [float(r["duration_s"]) / base[key(r)] for r in rr]
                rt = [float(r["duration_s"]) / float(r["totg_duration_s"]) for r in rr]
                over = sum(x > 1 for x in u)
                ff = (max(float(r["util_0p02ms"]) for r in rr)
                      if v[2] == "0.1ms" else None)
                agg.setdefault((pay, v), []).append(
                    (over, max(u), statistics.median(rc), statistics.median(rt),
                     statistics.mean(rc), sum(x > 1 for x in f), max(f), ff))
                fine = f"{sum(x > 1 for x in f)} / {max(f):.4f}x"
                print(f"| {i} | {pay} kg | {label(*v)} | {over} of {len(u)} | {max(u):.4f}x | "
                      f"{fine} | {max(wp):.4f}x | {statistics.median(rc):.3f} | "
                      f"{statistics.mean(rc):.3f} | {max(rc):.3f} | "
                      f"{statistics.median(rt):.3f} |")

    print("\n### Over the runs: range of over-the-limit counts, worst, median ratios\n")
    print("| payload | variant | over at 1 ms | worst at 1 ms | over at 0.1 ms | median / current "
          "| mean / current | median / TOTG |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- |")
    for pay in ("0", "7"):
        for v in VARIANTS:
            a = agg[(pay, v)]
            o = [x[0] for x in a]; w = [x[1] for x in a]
            c = [x[2] for x in a]; t = [x[3] for x in a]; m = [x[4] for x in a]
            fo = (f"{min(x[5] for x in a)} to {max(x[5] for x in a)} "
                  f"(worst {max(x[6] for x in a):.4f}x)")
            if a[0][7] is not None:
                fo += f"; worst at 0.02 ms {max(x[7] for x in a):.4f}x"
            print(f"| {pay} kg | {label(*v)} | {min(o)} to {max(o)} | {min(w):.3f}x to "
                  f"{max(w):.3f}x | {fo} | {min(c):.3f} to {max(c):.3f} | "
                  f"{min(m):.3f} to {max(m):.3f} | {min(t):.3f} to {max(t):.3f} |")

    print("\n### tau(s) = g + (tau - g)/s^2 under stretching, controller interpolation\n")
    for path in paths:
        sc = path.replace(".csv", "_scaling_check.csv")
        with open(sc, newline="", encoding="utf-8") as h:
            rows = list(csv.DictReader(h))
        for acc in ("yes", "no"):
            rr = [r for r in rows if r["accelerations"] == acc]
            print(f"* {sc.split('/')[-1]}, {'quintic' if acc == 'yes' else 'cubic'}: "
                  f"{len(rr)} trajectories, {sum(int(r['probes']) for r in rr)} probes, "
                  f"largest error {max(float(r['max_abs_error_nm']) for r in rr):.2e} Nm, "
                  f"{max(float(r['max_error_over_limit']) for r in rr):.2e} of the limit")

    print("\n### The adapter against Certification::fromPath, 20 ms\n")
    for path in paths:
        with open(path, newline="", encoding="utf-8") as h:
            rows = [r for r in csv.DictReader(h) if r["period_ms"] == "20"
                    and r["recheck"] == "no" and r["accelerations"] == "yes"]
        d = max(abs(float(r["duration_s"]) - float(r["adapter_duration_s"])) for r in rows)
        hop = 0
        with open(path, newline="", encoding="utf-8") as h:
            allrows = list(csv.DictReader(h))
        hop = sum(r["hopeless"] == "yes" for r in allrows)
        unc = sum(r["certified"] == "no" for r in allrows)
        print(f"* {path.split('/')[-1]}: largest duration difference {d:.2e} s over "
              f"{len(rows)} trajectories; recheck found gravity over a limit in {hop}; "
              f"plugin not certified in {unc} rows")

    print("\n### Computation time, ms: plugin solve (fromPath) and the recheck alone\n")
    print("| run | payload | variant | plugin median | recheck median | recheck P95 | recheck max |")
    print("| --- | --- | --- | --- | --- | --- | --- |")
    import math
    for i, path in enumerate(paths, 1):
        with open(path, newline="", encoding="utf-8") as h:
            rows = list(csv.DictReader(h))
        for pay in ("0", "7"):
            for v in VARIANTS:
                if v[2] == "no" or v[1] == "no":
                    continue
                rr = [r for r in rows if r["payload_kg"] == pay and
                      (r["period_ms"], r["accelerations"], r["recheck"]) == v]
                t = sorted(1e3 * float(r["recheck_s"]) for r in rr)
                s = [1e3 * float(r["plugin_s"]) for r in rr]
                print(f"| {i} | {pay} kg | {label(*v)} | {statistics.median(s):.1f} | "
                      f"{statistics.median(t):.1f} | {t[math.ceil(0.95 * len(t)) - 1]:.1f} | "
                      f"{t[-1]:.1f} |")


if __name__ == "__main__":
    main(sys.argv[1:])
