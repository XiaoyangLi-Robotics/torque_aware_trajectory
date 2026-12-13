// The library's interpolation is joint_trajectory_controller's.
//
// The plugin and the certification service judge the motion the
// controller interpolates between waypoints, using the library's own
// copy of that interpolation; the core library does not depend on
// ros2_controllers. This test holds the copy to the original: the
// controller's compiled Trajectory::interpolate_between_points against
// tat::controllerMotion, on random waypoints, for each of the three
// interpolations the controller picks from what the waypoints carry.
#include <gtest/gtest.h>

#include <cstdint>
#include <cstdio>
#include <random>

#include <joint_trajectory_controller/trajectory.hpp>
#include <rclcpp/time.hpp>
#include <tat/controller_interpolation.hpp>

namespace {

struct Gaps {
  double position = 0.0, velocity = 0.0, acceleration = 0.0;
};

/// Random waypoints at whole nanoseconds, carrying velocity and
/// acceleration only when asked, compared at 4000 random instants.
Gaps compare(bool with_velocity, bool with_acceleration, tat::Interpolation expected) {
  std::mt19937 random(20261213);
  std::uniform_real_distribution<double> position(-2.0, 2.0), velocity(-2.0, 2.0),
      acceleration(-40.0, 40.0), spacing(0.005, 0.05), where(0.0, 1.0);
  constexpr int kDof = 7, kWaypoints = 40, kProbes = 4000;

  tat::SampledTrajectory w;
  w.times.resize(kWaypoints);
  w.positions.resize(kWaypoints, kDof);
  if (with_velocity) w.velocities.resize(kWaypoints, kDof);
  if (with_acceleration) w.accelerations.resize(kWaypoints, kDof);
  int64_t stamp = 0;
  for (int row = 0; row < kWaypoints; ++row) {
    // Whole nanoseconds, which is what reaches the controller.
    if (row > 0) stamp += static_cast<int64_t>(spacing(random) * 1e9);
    w.times(row) = 1e-9 * static_cast<double>(stamp);
    for (int axis = 0; axis < kDof; ++axis) {
      w.positions(row, axis) = position(random);
      if (with_velocity) w.velocities(row, axis) = velocity(random);
      if (with_acceleration) w.accelerations(row, axis) = acceleration(random);
    }
  }
  w.duration = w.times(kWaypoints - 1);
  EXPECT_EQ(tat::interpolationFor(w), expected);

  tat::Probes probes;
  probes.times.resize(kProbes);
  probes.segments.resize(kProbes);
  std::vector<int64_t> at(kProbes);
  for (int k = 0; k < kProbes; ++k) {
    const int s = k % (kWaypoints - 1);
    const int64_t a = static_cast<int64_t>(std::llround(w.times(s) * 1e9));
    const int64_t b = static_cast<int64_t>(std::llround(w.times(s + 1) * 1e9));
    at[k] = a + static_cast<int64_t>(where(random) * static_cast<double>(b - a));
    probes.times(k) = 1e-9 * static_cast<double>(at[k]);
    probes.segments(k) = s;
  }
  const tat::SampledTrajectory ours = tat::controllerMotion(w, probes);

  const auto point = [&](int row) {
    trajectory_msgs::msg::JointTrajectoryPoint p;
    for (int axis = 0; axis < kDof; ++axis) {
      p.positions.push_back(w.positions(row, axis));
      if (with_velocity) p.velocities.push_back(w.velocities(row, axis));
      if (with_acceleration) p.accelerations.push_back(w.accelerations(row, axis));
    }
    return p;
  };
  const auto time = [](int64_t ns) { return rclcpp::Time(ns, RCL_ROS_TIME); };
  joint_trajectory_controller::Trajectory controller;
  Gaps gaps;
  for (int k = 0; k < kProbes; ++k) {
    const int s = probes.segments(k);
    trajectory_msgs::msg::JointTrajectoryPoint theirs;
    controller.interpolate_between_points(
        time(std::llround(w.times(s) * 1e9)), point(s),
        time(std::llround(w.times(s + 1) * 1e9)), point(s + 1), time(at[k]), theirs);
    EXPECT_EQ(theirs.positions.size(), static_cast<std::size_t>(kDof));
    EXPECT_EQ(theirs.velocities.size(), static_cast<std::size_t>(kDof));
    if (theirs.positions.size() != kDof || theirs.velocities.size() != kDof) break;
    for (int axis = 0; axis < kDof; ++axis) {
      gaps.position = std::max(gaps.position,
                               std::abs(ours.positions(k, axis) - theirs.positions[axis]));
      gaps.velocity = std::max(gaps.velocity,
                               std::abs(ours.velocities(k, axis) - theirs.velocities[axis]));
      // A straight line has no acceleration inside a segment; the
      // controller may leave the field empty for it, or zero.
      const double their_acceleration =
          theirs.accelerations.size() == kDof ? theirs.accelerations[axis] : 0.0;
      gaps.acceleration = std::max(
          gaps.acceleration, std::abs(ours.accelerations(k, axis) - their_acceleration));
    }
  }
  std::printf("  %s: largest difference over %d probes: %.2e rad, %.2e rad/s, %.2e rad/s^2\n",
              tat::nameOf(expected), kProbes, gaps.position, gaps.velocity,
              gaps.acceleration);
  return gaps;
}

TEST(ControllerInterpolation, QuinticMatchesTheControllersOwnCode) {
  const Gaps gaps = compare(true, true, tat::Interpolation::kQuintic);
  EXPECT_LE(gaps.position, 1e-9);
  EXPECT_LE(gaps.velocity, 1e-7);
  EXPECT_LE(gaps.acceleration, 1e-5);
}

TEST(ControllerInterpolation, CubicMatchesTheControllersOwnCode) {
  const Gaps gaps = compare(true, false, tat::Interpolation::kCubic);
  EXPECT_LE(gaps.position, 1e-9);
  EXPECT_LE(gaps.velocity, 1e-7);
  EXPECT_LE(gaps.acceleration, 1e-5);
}

TEST(ControllerInterpolation, StraightLineMatchesTheControllersOwnCode) {
  const Gaps gaps = compare(false, false, tat::Interpolation::kLinear);
  EXPECT_LE(gaps.position, 1e-9);
  EXPECT_LE(gaps.velocity, 1e-7);
  EXPECT_LE(gaps.acceleration, 1e-5);
}

}  // namespace
