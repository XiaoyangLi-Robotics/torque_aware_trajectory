#!/usr/bin/env bash
# Build the core library, install it into ./install, then build the ROS
# packages against that install. The core library does not need ROS; it
# is sourced here only because pinocchio, coal and toppra come from the
# ROS apt repository and live under /opt/ros/jazzy.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
set +u; source /opt/ros/jazzy/setup.bash; set -u

echo "== core library =="
cmake -S "$root" -B "$root/build" -DCMAKE_INSTALL_PREFIX="$root/install"
cmake --build "$root/build" -j"$(nproc)" --target install

echo "== ROS packages =="
cd "$root/ros"
# TAT_REQUIRE_CONTROLLER: fail the build, rather than skip the test,
# if joint_trajectory_controller is missing -- the test that holds the
# library's copy of its interpolation to its compiled code must run here.
colcon build --event-handlers console_cohesion+ \
  --cmake-args -DCMAKE_PREFIX_PATH="$root/install" -DTAT_REQUIRE_CONTROLLER=ON
