#!/usr/bin/env python3
"""Tables and the H1-H3 verdicts for the derating comparison judged on
the controller's interpolation, from the per-run CSVs that
`derating_controller mode:=test` writes. The decision rules are the ones
fixed in docs/derating_controller_preregistration.md.

A run made since the speed columns were added is judged on speed as well:
a query counts against a method when torque or speed is over its limit,
and the two are counted apart. Runs without those columns come out as they
always did.

    python3 scripts/summarize_derating_controller.py run_*.csv
"""
import csv
import statistics
import sys

METHODS = [("totg", "TOTG"), ("global", "TOTG-global"),
           ("per_axis", "TOTG-per-axis"), ("ours", "plugin")]
CHECKS = [("b", "(b) 1 ms"), ("fine", "(b-fine) 0.1 ms"), ("samples", "samples")]


def duration(row, method, payload):
    if method == "ours":
        return float(row[f"ours_{payload}kg_duration_s"])
    return float(row[f"{method}_duration_s"])


def utilization(row, method, payload, check="b"):
    if method == "ours":
        return float(row[f"ours_{payload}kg_{check}"])
    return float(row[f"{method}_{check}_{payload}kg"])


def ok(row, method, payload):
    if method == "ours":
        return row[f"ours_{payload}kg_ok"] == "yes"
    return row[f"{method}_ok"] == "yes"


def speed(row, method, payload, check="b"):
    """Largest |velocity| / limit; 0 in a run that did not record it."""
    name = f"ours_{payload}kg" if method == "ours" else method
    return float(row.get(f"{name}_speed_{check}") or 0.0)


def has_speed(rows):
    return "totg_speed_b" in rows[0]


def over_torque(row, method, payload, check="b"):
    return utilization(row, method, payload, check) > 1.0


def over_speed(row, method, payload, check="b"):
    return speed(row, method, payload, check) > 1.0


def over(row, method, payload, check="b"):
    """Over a limit, torque's or speed's; for the plugin a refusal counts
    as over, as pre-registered."""
    if method == "ours" and not ok(row, method, payload):
        return True
    return (over_torque(row, method, payload, check)
            or over_speed(row, method, payload, check))


def speed_tables(runs):
    """Torque and speed apart, and queries with either: each cell queries
    over / worst multiple."""
    for payload in (7, 0):
        print(f"\n## Torque and speed apart, {payload} kg\n")
        print("| run | method | " + " | ".join(
            f"torque, {label} | speed, {label} | either, {label}"
            for _, label in CHECKS[:2]) + " |")
        print("| --- | --- | " + " | ".join(["---"] * 6) + " |")
        for index, rows in enumerate(runs, 1):
            planned = [r for r in rows if r["planned"] == "yes"]
            for method, label in METHODS:
                cells = []
                for check, _ in CHECKS[:2]:
                    cells += [
                        f"{sum(over_torque(r, method, payload, check) for r in planned)} / "
                        f"{max(utilization(r, method, payload, check) for r in planned):.4f}x",
                        f"{sum(over_speed(r, method, payload, check) for r in planned)} / "
                        f"{max(speed(r, method, payload, check) for r in planned):.6f}x",
                        str(sum(over(r, method, payload, check) for r in planned))]
                print(f"| {index} | {label} | " + " | ".join(cells) + " |")
    print()


def main(paths):
    runs = []
    for path in paths:
        with open(path, newline="", encoding="utf-8") as handle:
            runs.append(list(csv.DictReader(handle)))

    for payload in (0, 7):
        print(f"\n## {payload} kg\n")
        print("Each check cell: queries over the limit / worst multiple. "
              "A plugin refusal counts as over.\n")
        print("| run | planned | method | " +
              " | ".join(label for _, label in CHECKS) +
              " | median duration / TOTG | refused |")
        print("| --- | --- | --- | " + " | ".join("---" for _ in CHECKS) + " | --- | --- |")
        for index, rows in enumerate(runs, 1):
            planned = [r for r in rows if r["planned"] == "yes"]
            for method, label in METHODS:
                cells = []
                for check, _ in CHECKS:
                    n = sum(over(r, method, payload, check) for r in planned)
                    worst = max(utilization(r, method, payload, check) for r in planned)
                    cells.append(f"{n} / {worst:.4f}x")
                ratio = statistics.median(
                    duration(r, method, payload) / duration(r, "totg", payload)
                    for r in planned)
                refused = sum(not ok(r, method, payload) for r in planned)
                print(f"| {index} | {len(planned)} of {len(rows)} | {label} | "
                      + " | ".join(cells) + f" | {ratio:.3f} | {refused} |")

    print("\n## Hypotheses, per run, under (b)\n")
    print("| run | plugin over 7 kg | plugin over 0 kg | global over 7 kg | "
          "median plugin/global 7 kg | median global/plugin 0 kg | "
          "median per-axis/plugin 0 kg | median plugin/per-axis 7 kg |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- |")
    verdict = {"H1": 0, "H2": 0, "H3a": 0, "H3b": 0}
    for index, rows in enumerate(runs, 1):
        planned = [r for r in rows if r["planned"] == "yes"]
        ours_over_7 = sum(over(r, "ours", 7) for r in planned)
        ours_over_0 = sum(over(r, "ours", 0) for r in planned)
        global_over_7 = sum(over(r, "global", 7) for r in planned)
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

    if all(has_speed(rows) for rows in runs):
        speed_tables(runs)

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


def ranges(paths):
    """Each cell the range across the runs, under (b) and (b-fine)."""
    runs = []
    for path in paths:
        with open(path, newline="", encoding="utf-8") as handle:
            runs.append([r for r in csv.DictReader(handle) if r["planned"] == "yes"])
    print("\n## Over the runs: each cell the range across them\n")
    with_speed = all(has_speed(rows) for rows in runs)
    print("| payload | method | " + " | ".join(
        f"over, {c} | worst, {c}" if not with_speed else
        f"over torque, {c} | worst torque, {c} | over speed, {c} | worst speed, {c} | either, {c}"
        for c in ("(b)", "(b-fine)")) + " | median duration / TOTG |")
    print("| --- | --- | " + " | ".join(["---"] * (11 if with_speed else 5)) + " |")
    for payload in (7, 0):
        for method, label in METHODS:
            def span(values, fmt):
                lo, hi = min(values), max(values)
                return fmt.format(lo) if fmt.format(lo) == fmt.format(hi) else \
                    f"{fmt.format(lo)} to {fmt.format(hi)}"
            cells = []
            for check in ("b", "fine"):
                counted = over_torque if with_speed else over
                cells.append(span([sum(counted(r, method, payload, check) for r in rows)
                                   for rows in runs], "{:d}"))
                cells.append(span([max(utilization(r, method, payload, check) for r in rows)
                                   for rows in runs], "{:.4f}x"))
                if with_speed:
                    cells.append(span([sum(over_speed(r, method, payload, check) for r in rows)
                                       for rows in runs], "{:d}"))
                    cells.append(span([max(speed(r, method, payload, check) for r in rows)
                                       for rows in runs], "{:.6f}x"))
                    cells.append(span([sum(over(r, method, payload, check) for r in rows)
                                       for rows in runs], "{:d}"))
            cells.append(span([statistics.median(duration(r, method, payload) /
                                                 duration(r, "totg", payload) for r in rows)
                               for rows in runs], "{:.3f}"))
            print(f"| {payload} kg | {label} | " + " | ".join(cells) + " |")


if __name__ == "__main__" and len(sys.argv) > 1:
    ranges(sys.argv[1:])
