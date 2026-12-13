#!/usr/bin/env python3
"""Tables and the H1-H3 verdicts for the derated-TOTG comparison, from
the per-run CSVs that `derating_experiment mode:=test` writes. The
decision rules are the ones fixed in docs/derating_preregistration.md.

    python3 scripts/summarize_derating.py results/derating/run_*.csv
"""
import csv
import statistics
import sys

METHODS = [("totg", "TOTG"), ("global", "TOTG-global"),
           ("per_axis", "TOTG-per-axis"), ("ours", "plugin")]


def duration(row, method, payload):
    if method == "ours":
        return float(row[f"ours_{payload}kg_duration_s"])
    return float(row[f"{method}_duration_s"])


def utilization(row, method, payload):
    if method == "ours":
        return float(row[f"ours_{payload}kg_utilization"])
    return float(row[f"{method}_utilization_{payload}kg"])


def ok(row, method, payload):
    if method == "ours":
        return row[f"ours_{payload}kg_ok"] == "yes"
    return row[f"{method}_ok"] == "yes"


def main(paths):
    runs = []
    for path in paths:
        with open(path, newline="", encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))
        runs.append((path, rows))

    verdict = {"H1": 0, "H2": 0, "H3a": 0, "H3b": 0}
    for payload in (0, 7):
        print(f"\n## {payload} kg\n")
        print("| run | planned | method | over the limit | worst | "
              "median duration / TOTG | refused |")
        print("| --- | --- | --- | --- | --- | --- | --- |")
        for index, (path, rows) in enumerate(runs, 1):
            planned = [r for r in rows if r["planned"] == "yes"]
            for method, label in METHODS:
                over = sum(utilization(r, method, payload) > 1.0 for r in planned)
                worst = max(utilization(r, method, payload) for r in planned)
                ratio = statistics.median(
                    duration(r, method, payload) / duration(r, "totg", payload)
                    for r in planned)
                refused = sum(not ok(r, method, payload) for r in planned)
                print(f"| {index} | {len(planned)} of {len(rows)} | {label} | "
                      f"{over} of {len(planned)} | {worst:.4f}x | {ratio:.3f} | "
                      f"{refused} |")

    print("\n## Hypotheses, per run\n")
    print("| run | plugin over 7 kg | plugin over 0 kg | global over 7 kg | "
          "median plugin/global 7 kg | median global/plugin 0 kg | "
          "median per-axis/plugin 0 kg | median plugin/per-axis 7 kg |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- |")
    for index, (path, rows) in enumerate(runs, 1):
        planned = [r for r in rows if r["planned"] == "yes"]
        ours_over_7 = sum(utilization(r, "ours", 7) > 1.0 for r in planned)
        ours_over_0 = sum(utilization(r, "ours", 0) > 1.0 for r in planned)
        global_over_7 = sum(utilization(r, "global", 7) > 1.0 for r in planned)
        h1_ratio = statistics.median(
            duration(r, "ours", 7) / duration(r, "global", 7) for r in planned)
        h2_ratio = statistics.median(
            duration(r, "global", 0) / duration(r, "ours", 0) for r in planned)
        pa_0 = statistics.median(
            duration(r, "per_axis", 0) / duration(r, "ours", 0) for r in planned)
        pa_7 = statistics.median(
            duration(r, "ours", 7) / duration(r, "per_axis", 7) for r in planned)
        verdict["H1"] += (ours_over_7 == 0 and h1_ratio < 1.0)
        verdict["H2"] += (h2_ratio >= 1.10)
        verdict["H3a"] += (ours_over_7 == 0 and ours_over_0 == 0)
        verdict["H3b"] += (global_over_7 >= 1)
        print(f"| {index} | {ours_over_7} | {ours_over_0} | {global_over_7} | "
              f"{h1_ratio:.3f} | {h2_ratio:.3f} | {pa_0:.3f} | {pa_7:.3f} |")

    n = len(runs)
    print(f"\nH1 held in {verdict['H1']} of {n} runs -> "
          f"{'holds' if verdict['H1'] == n else 'does not hold'}")
    print(f"H2 held in {verdict['H2']} of {n} runs -> "
          f"{'holds' if verdict['H2'] == n else 'does not hold'}")
    h3a = verdict["H3a"] == n
    h3b = verdict["H3b"] >= 1
    print(f"H3 (a) plugin 0 over at 0 and 7 kg in {verdict['H3a']} of {n} runs; "
          f"(b) global over at 7 kg in {verdict['H3b']} of {n} runs -> "
          + ("holds" if h3a and h3b else
             "not supported: the coefficient transferred to the unseen queries "
             "without a violation" if h3a else "does not hold"))


if __name__ == "__main__":
    main(sys.argv[1:])
