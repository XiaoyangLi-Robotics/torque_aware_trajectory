#!/usr/bin/env python3
"""Where the plugin's duration over TOTG comes from, factor by factor,
from the per-run CSVs that overhead_decomposition writes. Each cell is
the median over the planned test queries of one run.

    python3 scripts/summarize_overhead.py run_*.csv
"""
import csv
import statistics
import sys

FACTORS = [
    ("TOPP-RA / TOTG", "toppra_s", "totg_s"),
    ("rescaling loop", "rescaled_s", "toppra_s"),
    ("torque recheck", "torque_rechecked_s", "rescaled_s"),
    ("controller recheck", "final_s", "torque_rechecked_s"),
    ("plugin / TOTG", "final_s", "totg_s"),
]


def main(paths):
    runs = []
    for path in paths:
        with open(path, newline="", encoding="utf-8") as handle:
            runs.append([r for r in csv.DictReader(handle) if r["planned"] == "yes"])
    cells = sorted({(float(r["acceleration"]), float(r["payload_kg"]))
                    for rows in runs for r in rows}, key=lambda c: (c[1], c[0]))
    print("| run | a (rad/s^2) | payload | queries | " +
          " | ".join(name for name, _, _ in FACTORS) + " |")
    print("| --- | --- | --- | --- | " + " | ".join("---" for _ in FACTORS) + " |")
    gap = 0.0
    refused = 0
    for index, rows in enumerate(runs, 1):
        for a, payload in cells:
            these = [r for r in rows if float(r["acceleration"]) == a
                     and float(r["payload_kg"]) == payload]
            medians = [statistics.median(float(r[top]) / float(r[bottom]) for r in these)
                       for _, top, bottom in FACTORS]
            print(f"| {index} | {a:g} | {payload:g} kg | {len(these)} | " +
                  " | ".join(f"{m:.4f}" for m in medians) + " |")
        for r in rows:
            gap = max(gap, abs(float(r["final_s"]) - float(r["adapter_s"])))
            refused += r["adapter_ok"] != "yes"
    print(f"\nLargest difference between the decomposition's final duration and "
          f"the adapter's: {gap:.3g} s. Adapter refusals: {refused}.")

    print("\n### Over every run and cell where torque does not bind "
          "(0 kg, every a)\n")
    rows = [r for rows in runs for r in rows if float(r["payload_kg"]) == 0.0]
    for name, top, bottom in FACTORS:
        values = [float(r[top]) / float(r[bottom]) for r in rows]
        q = statistics.quantiles(values, n=4)
        print(f"* {name}: median {statistics.median(values):.4f}, "
              f"quartiles {q[0]:.4f} to {q[2]:.4f}, n = {len(values)}")


if __name__ == "__main__":
    main(sys.argv[1:])
