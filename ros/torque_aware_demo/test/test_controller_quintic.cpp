// The library's quintic is joint_trajectory_controller's.
//
// The plugin certifies the motion the controller interpolates between
// its waypoints, using its own copy of that interpolation; the core
// library does not depend on ros2_controllers. This test, built only
// where joint_trajectory_controller is installed, holds the copy to the
// original: the controller's compiled
// Trajectory::interpolate_between_points against tat::controllerMotion,
// on random waypoints of the kind the plugin returns.
#include <gtest/gtest.h>

#include <cstdint>
#include <random>

#include <joint_trajectory_controller/trajectory.hpp>
#include <rclcpp/time.hpp>
#include <tat/controller_interpolation.hpp>

namespace {

TEST(ControllerQuintic, MatchesJointTrajectoryControllersOwnInterpolation) {
  std::mt19937 random(20261213);
  std::uniform_real_distribution<double> position(-2.0, 2.0), velocity(-2.0, 2.0),
      acceleration(-40.0, 40.0), spacing(0.005, 0.05), where(0.0, 1.0);
  constexpr int kDof = 7, kWaypoints = 40, kProbes = 4000;

  tat::SampledTrajectory w;
  w.times.resize(kWaypoints);
  w.positions.resize(kWaypoints, kDof);
  w.velocities.resize(kWaypoints, kDof);
  w.accelerations.resize(kWaypoints, kDof);
  int64_t stamp = 0;
  for (int row = 0; row < kWaypoints; ++row) {
    // Whole nanoseconds, which is what reaches the controller.
    if (row > 0) stamp += static_cast<int64_t>(spacing(random) * 1e9);
    w.times(row) = 1e-9 * static_cast<double>(stamp);
    for (int axis = 0; axis < kDof; ++axis) {
      w.positions(row, axis) = position(random);
      w.velocities(row, axis) = velocity(random);
      w.accelerations(row, axis) = acceleration(random);
    }
  }
  w.duration = w.times(kWaypoints - 1);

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
      p.velocities.push_back(w.velocities(row, axis));
      p.accelerations.push_back(w.accelerations(row, axis));
    }
    return p;
  };
  const auto time = [](int64_t ns) { return rclcpp::Time(ns, RCL_ROS_TIME); };
  joint_trajectory_controller::Trajectory controller;
  double gap_q = 0.0, gap_v = 0.0, gap_a = 0.0;
  for (int k = 0; k < kProbes; ++k) {
    const int s = probes.segments(k);
    trajectory_msgs::msg::JointTrajectoryPoint theirs;
    controller.interpolate_between_points(
        time(std::llround(w.times(s) * 1e9)), point(s),
        time(std::llround(w.times(s + 1) * 1e9)), point(s + 1), time(at[k]), theirs);
    ASSERT_EQ(theirs.accelerations.size(), static_cast<std::size_t>(kDof))
        << "the controller did not interpolate with accelerations";
    for (int axis = 0; axis < kDof; ++axis) {
      gap_q = std::max(gap_q, std::abs(ours.positions(k, axis) - theirs.positions[axis]));
      gap_v = std::max(gap_v, std::abs(ours.velocities(k, axis) - theirs.velocities[axis]));
      gap_a = std::max(gap_a, std::abs(ours.accelerations(k, axis) - theirs.accelerations[axis]));
    }
  }
  std::printf("  largest difference over %d probes: %.2e rad, %.2e rad/s, %.2e rad/s^2\n",
              kProbes, gap_q, gap_v, gap_a);
  EXPECT_LE(gap_q, 1e-9);
  EXPECT_LE(gap_v, 1e-7);
  EXPECT_LE(gap_a, 1e-5);
}

}  // namespace
