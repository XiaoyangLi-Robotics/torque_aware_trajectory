#!/usr/bin/env bash
# Every test there is: the core library's, golden alignment included,
# then the two ROS packages'. Exits non-zero if any of them fails.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
set +u; source /opt/ros/jazzy/setup.bash; set -u

echo "== core library: ctest (golden alignment and the rest) =="
ctest --test-dir "$root/build" --output-on-failure

echo "== ROS packages: colcon test =="
cd "$root/ros"
# An old result must not stand in for a run that did not happen.
launch_result="$root/ros/build/torque_aware_trajectory_ros/test_results/torque_aware_trajectory_ros/test_launch.xunit.xml"
rm -f "$launch_result"
colcon test --return-code-on-test-failure --event-handlers console_cohesion+
colcon test-result --all --verbose

# A test that was not built does not fail; make sure this one ran.
result="$root/ros/build/torque_aware_demo/test_results/torque_aware_demo/test_controller_quintic.gtest.xml"
if ! grep -q 'tests="3" failures="0" disabled="0" errors="0"' "$result" 2>/dev/null; then
  echo "test_controller_quintic did not run all three of its cases: $result" >&2
  exit 1
fi
echo "test_controller_quintic ran: the library's interpolation matches joint_trajectory_controller's compiled code"

python3 - "$launch_result" "$root/ros/torque_aware_trajectory_ros/test/test_launch.py" <<'PY'
import os
import re
import sys
import xml.etree.ElementTree as ElementTree

result, source = sys.argv[1:]
with open(source, encoding="utf-8") as handle:
    wanted = set(re.findall(r"^def (test_\w+)", handle.read(), re.M))
ran = set()
if os.path.exists(result):
    ran = {case.get("name") for case in ElementTree.parse(result).iter("testcase")
           if len(case) == 0}  # a failed or skipped case has a child saying so
if not wanted or ran != wanted:
    sys.exit(f"test_launch did not run and pass all of its cases: {result}: "
             f"missing {sorted(wanted - ran)}")
print(f"test_launch ran: all {len(ran)} of its cases, launch_ros included")
PY
