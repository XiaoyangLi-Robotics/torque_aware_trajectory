#!/usr/bin/env bash
# Everything building and testing needs, at the pinned versions, inside
# a ros:jazzy container. Runs as root; used by the Dockerfile and by the
# GitHub Actions workflow, so the two cannot drift apart.
#
# Pinning has two halves, and the second is the one that matters:
#
#   1. an apt preferences file asks for the pinned upstream versions;
#   2. after the install, every pinned package is checked, and the
#      script fails if any of them is something else.
#
# The check is needed because packages.ros.org keeps only the newest
# build of each package. Once a newer release lands there, a preference
# for the old one matches nothing and apt quietly installs the new one
# instead. Without the check the image would drift, and the golden
# tests would be measuring a library nobody aligned.
#
# When that happens the fix is in docs/reproducing.md: point apt at the ROS
# snapshot repository for a date that still holds these versions.
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=versions.env
source "$here/versions.env"

pinned_moveit=(
  ros-jazzy-moveit-core
  ros-jazzy-moveit-ros-planning
  ros-jazzy-moveit-ros-planning-interface
  ros-jazzy-moveit-planners-ompl
  ros-jazzy-moveit-kinematics
)

echo "== pinning pinocchio ${PINOCCHIO_VERSION}, coal ${COAL_VERSION}," \
     "toppra ${TOPPRA_VERSION}, moveit ${MOVEIT_VERSION}," \
     "joint_trajectory_controller ${JOINT_TRAJECTORY_CONTROLLER_VERSION} =="
{
  printf 'Package: ros-jazzy-pinocchio\nPin: version %s-*\nPin-Priority: 1001\n\n' "$PINOCCHIO_VERSION"
  printf 'Package: ros-jazzy-coal\nPin: version %s-*\nPin-Priority: 1001\n\n' "$COAL_VERSION"
  printf 'Package: ros-jazzy-toppra\nPin: version %s-*\nPin-Priority: 1001\n\n' "$TOPPRA_VERSION"
  for package in "${pinned_moveit[@]}"; do
    printf 'Package: %s\nPin: version %s-*\nPin-Priority: 1001\n\n' "$package" "$MOVEIT_VERSION"
  done
  printf 'Package: ros-jazzy-joint-trajectory-controller\nPin: version %s-*\nPin-Priority: 1001\n\n' "$JOINT_TRAJECTORY_CONTROLLER_VERSION"
} > /etc/apt/preferences.d/torque-aware-trajectory

echo "== apt-get update =="
export DEBIAN_FRONTEND=noninteractive
apt-get update

echo "== apt-get install =="
apt-get install -y --no-install-recommends \
  build-essential cmake git \
  libeigen3-dev libyaml-cpp-dev libboost-json-dev libgtest-dev \
  python3-colcon-common-extensions \
  ros-jazzy-ament-cmake-gtest \
  ros-jazzy-ament-cmake-pytest ros-jazzy-launch-ros \
  ros-jazzy-rclcpp-components \
  ros-jazzy-pinocchio ros-jazzy-coal ros-jazzy-toppra \
  "${pinned_moveit[@]}" \
  ros-jazzy-joint-trajectory-controller

echo "== checking what apt actually installed =="
status=0
check() {
  local package="$1" wanted="$2" installed
  installed="$(dpkg-query -W -f='${Version}' "$package" 2>/dev/null || true)"
  if [[ "$installed" == "$wanted"-* ]]; then
    printf '  ok    %-42s %s\n' "$package" "$installed"
  else
    printf '  WRONG %-42s %s (wanted %s)\n' "$package" "${installed:-missing}" "$wanted"
    status=1
  fi
}
check ros-jazzy-pinocchio "$PINOCCHIO_VERSION"
check ros-jazzy-coal "$COAL_VERSION"
check ros-jazzy-toppra "$TOPPRA_VERSION"
for package in "${pinned_moveit[@]}"; do check "$package" "$MOVEIT_VERSION"; done
check ros-jazzy-joint-trajectory-controller "$JOINT_TRAJECTORY_CONTROLLER_VERSION"

if [[ $status -ne 0 ]]; then
  cat >&2 <<'MSG'

A pinned package is not at its pinned version. Most likely
packages.ros.org has moved past it; see docs/reproducing.md for
building against a ROS snapshot instead. Do not just bump the
version in ci/versions.env: the golden alignment was measured against
these, and a new one needs the alignment tests rerun and read.
MSG
  exit 1
fi
