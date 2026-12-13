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
colcon test --return-code-on-test-failure --event-handlers console_cohesion+
colcon test-result --all --verbose

# A test that was not built does not fail; make sure this one ran.
result="$root/ros/build/torque_aware_demo/test_results/torque_aware_demo/test_controller_quintic.gtest.xml"
if ! grep -q 'tests="3" failures="0" disabled="0" errors="0"' "$result" 2>/dev/null; then
  echo "test_controller_quintic did not run all three of its cases: $result" >&2
  exit 1
fi
echo "test_controller_quintic ran: the library's interpolation matches joint_trajectory_controller's compiled code"
