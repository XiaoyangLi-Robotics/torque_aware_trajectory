#!/usr/bin/env python3
"""The tables of docs/arm_survey.md, from trials.csv on standard input."""
import csv
import statistics
import sys

import yaml
import pathlib

ARMS = yaml.safe_load(
    open(pathlib.Path(__file__).with_name("arms.yaml")))["arms"]


def main():
    rows = list(csv.DictReader(sys.stdin))
    for loaded in (True, False):
        for limit in ("60", "10"):
            print(f"\n**{'Rated payload' if loaded else 'Empty'}, "
                  f"{limit} rad/s^2**\n")
            print("| arm | load | plain: over torque | worst | plain: over speed "
                  "| aware: over torque or speed | worst | aware: refused | "
                  "duration, aware / plain |")
            print("| --- " * 9 + "|")
            for arm in ARMS:
                mine = [r for r in rows if r["arm"] == arm["id"]
                        and r["acceleration_rad_s2"] == limit
                        and (float(r["payload_kg"]) > 0) == loaded]
                n = len(mine)
                plain = [r for r in mine if r["plain_ok"] == "1"]
                aware = [r for r in mine if r["aware_ok"] == "1"]
                assert len(plain) == n, "a path without a plain timing"

                def over(some, key):
                    return sum(float(r[key]) > 1.0 for r in some)

                either = sum(float(r["aware_torque"]) > 1.0
                             or float(r["aware_speed"]) > 1.0 for r in aware)
                worst = max((max(float(r["aware_torque"]), float(r["aware_speed"]))
                             for r in aware), default=float("nan"))
                ratio = statistics.median(
                    float(r["aware_duration_s"]) / float(r["plain_duration_s"])
                    for r in aware)
                print(f"| {arm['name']} | {float(mine[0]['payload_kg']):g} kg | "
                      f"{over(plain, 'plain_torque')} of {n} | "
                      f"{max(float(r['plain_torque']) for r in plain):.2f}x | "
                      f"{over(plain, 'plain_speed')} | {either} of {len(aware)} | "
                      f"{worst:.4f}x | {n - len(aware)} | {ratio:.3f} |")
    refused = [r for r in rows if r["aware_ok"] != "1"]
    print(f"\n{len(rows)} paths timed twice; {len(refused)} refused, of which "
          f"{sum(float(r['held_torque']) > 1.0 for r in refused)} cannot be "
          "held still at one of their three configurations.")


main()
