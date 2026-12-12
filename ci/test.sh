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
