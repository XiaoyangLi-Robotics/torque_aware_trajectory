#!/usr/bin/env python3
"""Did the golden re-run reproduce the prototype's committed experiment?

Compares every CSV the exporter wrote against the one committed in the
prototype's results/raw/torque_rate/, trial by trial and column by
column, ignoring only the wall-clock timing columns. Prints one line per
condition and exits non-zero if anything else differs.

  python tools/check_rerun.py --v1 <v1.0 checkout> --golden test/golden
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from export_golden import CONDITIONS, compare_against_committed  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--v1", required=True)
    parser.add_argument("--golden", required=True)
    arguments = parser.parse_args()

    failures = 0
    for scenario in ("single_box", "large_box", "narrow_passage"):
        for condition_slug, _, _ in CONDITIONS:
            csv_path = os.path.join(
                arguments.golden, "benchmark",
                f"{scenario}__{condition_slug}.csv",
            )
            rows, differences = compare_against_committed(
                arguments.v1, scenario, condition_slug, csv_path
            )
            status = "identical" if not differences else f"{len(differences)} DIFFER"
            print(f"{scenario:16s} {condition_slug:20s} {rows:3d} trials  {status}")
            for difference in differences[:5]:
                print(f"    {difference}")
            failures += len(differences)
    print(f"\n{'all conditions reproduce the committed run' if not failures else str(failures) + ' differences'}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
