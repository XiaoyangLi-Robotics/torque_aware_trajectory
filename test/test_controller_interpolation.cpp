// The controller's interpolation, and the recheck built on it.
//
// joint_trajectory_controller fits a quintic between every two
// waypoints. These tests pin down the pieces the recheck relies on --
// the quintic meets the waypoints, the probes find its acceleration
// peaks, stretching time scales it exactly -- and then what the recheck
// promises: off unless asked for; when on, the motion between the
// waypoints is inside the limits on a much finer check than the one it
// ran, nothing gets faster, and a gravity overload stays a failure.
//
// That this quintic is the controller's own is checked against the
// controller's compiled code in the demo package, where it is installed.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "golden.hpp"
#include "tat/controller_interpolation.hpp"
#include "tat/robot_model.hpp"
#include "tat/trajectory_certifier.hpp"

namespace {

constexpr int kDof = 7;

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}

tat::RobotModel arm(double payload) {
  return tat::RobotModel(
      repoFile("models/kuka_iiwa/model.urdf"),
      tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"), kDof),
      tat_test::kukaPayload(payload),
      repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));
}

tat::TrajectoryCertifier::Request loadedRequest(const boost::json::value &json,
                                                const tat::RobotModel &model) {
  const auto &p = json.at("parameterization");
  tat::TrajectoryCertifier::Request request;
  request.waypoints = tat_test::toMatrix(p.at("path"));
  request.max_waypoint_spacing = p.at("max_waypoint_spacing").to_number<double>();
  request.parameterization.velocity_limits = tat_test::toVector(p.at("velocity_limits"));
  request.parameterization.acceleration_limits =
      tat_test::toVector(p.at("acceleration_limits"));
  request.parameterization.torque_model = &model;
  request.parameterization.sample_period = p.at("sample_period_sec").to_number<double>();
  return request;
}

/// The loaded trials, which are the ones where torque binds.
std::vector<tat::TrajectoryCertifier::Request> loadedRequests(const tat::RobotModel &model,
                                                              std::size_t at_most) {
  std::vector<tat::TrajectoryCertifier::Request> out;
  for (const auto &file : tat_test::trialFiles()) {
    const auto json = tat_test::readJson(file);
    if (std::string(json.at("condition").as_string()) != "constrained_payload") continue;
    out.push_back(loadedRequest(json, model));
    if (out.size() >= at_most) break;
  }
  return out;
}

/// The plugin's kind of output: timed, with the waypoint recheck on.
tat::SampledTrajectory waypointsFor(const tat::TrajectoryCertifier::Request &base) {
  auto request = base;
  request.torque_recheck.enabled = true;
  const auto certificate = tat::TrajectoryCertifier::certify(request);
  EXPECT_TRUE(certificate.parameterized);
  return certificate.trajectory;
}

double worstUtilization(const tat::RobotModel &model, const tat::SampledTrajectory &motion) {
  return tat::TorqueChecker(model).check(motion).max_utilization;
}

TEST(ControllerInterpolation, MeetsEveryWaypoint) {
  const tat::RobotModel loaded = arm(7.0);
  const auto w = waypointsFor(loadedRequests(loaded, 1).front());
  const tat::Probes ends = tat::probesFor(w, tat::Probing{0.0, false});
  // Two probes per segment, its two ends.
  ASSERT_EQ(ends.size(), 2 * (w.times.size() - 1));
  const tat::SampledTrajectory motion = tat::controllerMotion(w, ends);
  for (int k = 0; k < ends.size(); ++k) {
    const int row = ends.segments(k) + (k % 2);
    EXPECT_NEAR(motion.times(k), w.times(row), 1e-15);
    for (int axis = 0; axis < kDof; ++axis) {
      EXPECT_NEAR(motion.positions(k, axis), w.positions(row, axis), 1e-9);
      EXPECT_NEAR(motion.velocities(k, axis), w.velocities(row, axis), 1e-7);
      EXPECT_NEAR(motion.accelerations(k, axis), w.accelerations(row, axis), 1e-5);
    }
  }
}

/// The extrema probes, with the two ends, find every axis's largest
/// acceleration in every segment: nothing a 1 us scan turns up is
/// larger.
TEST(ControllerInterpolation, ExtremaProbesFindThePeakAcceleration) {
  const tat::RobotModel loaded = arm(7.0);
  const auto w = waypointsFor(loadedRequests(loaded, 1).front());
  const tat::SampledTrajectory found =
      tat::controllerMotion(w, tat::probesFor(w, tat::Probing{0.0, true}));
  const tat::SampledTrajectory scanned =
      tat::controllerMotion(w, tat::probesFor(w, tat::Probing{1e-6, false}));
  double largest_gap = 0.0;
  for (int axis = 0; axis < kDof; ++axis) {
    const double peak_found = found.accelerations.col(axis).cwiseAbs().maxCoeff();
    const double peak_scanned = scanned.accelerations.col(axis).cwiseAbs().maxCoeff();
    largest_gap = std::max(largest_gap, peak_scanned - peak_found);
  }
  EXPECT_LE(largest_gap, 1e-9);
}

/// Stretching time by s on the same waypoints stretches the
/// interpolant: same positions, velocities over s, accelerations over
/// s^2 -- and so torque minus gravity over s^2.
TEST(ControllerInterpolation, StretchingScalesTheInterpolantExactly) {
  const tat::RobotModel loaded = arm(7.0);
  const auto w = waypointsFor(loadedRequests(loaded, 1).front());
  const double s = 1.25;
  tat::Probes probes = tat::probesFor(w, tat::Probing{1e-3, true});
  const tat::SampledTrajectory before = tat::controllerMotion(w, probes);
  probes.times *= s;
  const tat::SampledTrajectory after = tat::controllerMotion(tat::stretched(w, s), probes);
  EXPECT_LE((after.positions - before.positions).cwiseAbs().maxCoeff(), 1e-9);
  EXPECT_LE((after.velocities - before.velocities / s).cwiseAbs().maxCoeff(), 1e-8);
  EXPECT_LE((after.accelerations - before.accelerations / (s * s)).cwiseAbs().maxCoeff(), 1e-6);

  const tat::TorqueChecker checker(loaded);
  const Eigen::MatrixXd still = Eigen::MatrixXd::Zero(before.positions.rows(), kDof);
  const Eigen::MatrixXd g =
      checker.check(before.times, before.positions, still, still).torques;
  const Eigen::MatrixXd predicted = g + (checker.check(before).torques - g) / (s * s);
  EXPECT_LE((checker.check(after).torques - predicted).cwiseAbs().maxCoeff(), 1e-6);
}

TEST(ControllerRecheck, IsOffUnlessAskedFor) {
  const tat::RobotModel loaded = arm(7.0);
  for (const auto &request : loadedRequests(loaded, 3)) {
    const auto certificate = tat::TrajectoryCertifier::certify(request);
    ASSERT_TRUE(certificate.parameterized);
    EXPECT_FALSE(certificate.controller.has_value());
    EXPECT_DOUBLE_EQ(certificate.duration_before_controller_recheck,
                     certificate.trajectory.duration);
  }
}

/// Over the loaded trials: with the controller recheck on, the motion
/// the controller would execute is inside the limits even on a 0.02 ms
/// scan, far finer than the 1 ms grid the recheck probes; nothing gets
/// faster; and a trajectory whose motion was already inside is left
/// exactly as it was.
TEST(ControllerRecheck, PutsTheControllersMotionInsideTheLimits) {
  const tat::RobotModel loaded = arm(7.0);
  const tat::Probing scan{2e-5, false};
  int over_before = 0, over_after = 0, touched = 0;
  double worst_before = 0.0, worst_after = 0.0, worst_stretch = 1.0;
  for (const auto &base : loadedRequests(loaded, 40)) {
    auto plain = base;
    plain.torque_recheck.enabled = true;
    const auto before = tat::TrajectoryCertifier::certify(plain);
    ASSERT_TRUE(before.parameterized);
    auto rechecked = plain;
    rechecked.controller_recheck.enabled = true;
    const auto after = tat::TrajectoryCertifier::certify(rechecked);
    ASSERT_TRUE(after.parameterized);
    ASSERT_TRUE(after.controller.has_value());

    const double u_before = worstUtilization(
        loaded, tat::controllerMotion(before.trajectory, tat::probesFor(before.trajectory, scan)));
    const double u_after = worstUtilization(
        loaded, tat::controllerMotion(after.trajectory, tat::probesFor(after.trajectory, scan)));
    worst_before = std::max(worst_before, u_before);
    worst_after = std::max(worst_after, u_after);
    over_before += u_before > 1.0;
    over_after += u_after > 1.0;

    EXPECT_GE(after.trajectory.duration, before.trajectory.duration);
    EXPECT_DOUBLE_EQ(after.duration_before_controller_recheck, before.trajectory.duration);
    worst_stretch = std::max(worst_stretch, after.trajectory.duration / before.trajectory.duration);
    if (after.controller->scale == 1.0) {
      EXPECT_EQ(after.controller->passes, 0);
      EXPECT_DOUBLE_EQ(after.trajectory.duration, before.trajectory.duration);
    } else {
      ++touched;
    }
    // Stretching cannot push a waypoint over: each torque moves on a
    // line from where it was towards gravity, which was inside.
    EXPECT_LE(after.torque.front().max_utilization, 1.0);
    EXPECT_TRUE(after.certified());
    EXPECT_FALSE(after.torque_limited_by_gravity);
  }
  std::printf(
      "  controller's motion, scanned every 0.02 ms: %d over before, %d after; "
      "worst %.4f before, %.4f after; %d lengthened, by at most %.2f%%\n",
      over_before, over_after, worst_before, worst_after, touched,
      100.0 * (worst_stretch - 1.0));
  EXPECT_GT(over_before, 0) << "nothing to fix: the test would prove nothing";
  EXPECT_EQ(over_after, 0);
}

/// An overload gravity causes stays a failure, and the trajectory is
/// not lengthened on the way out.
TEST(ControllerRecheck, RefusesWhatSlowingDownCannotFix) {
  const tat::RobotModel loaded = arm(7.0);
  const tat::Limits kuka =
      tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"), kDof);
  const tat::RobotModel underpowered(
      repoFile("models/kuka_iiwa/model.urdf"),
      tat::Limits::checked(kuka.joint_names, kuka.velocity,
                           Eigen::VectorXd::Constant(kDof, 20.0),
                           "20 Nm, made up for this test"),
      tat_test::kukaPayload(7.0),
      repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));
  const auto w = waypointsFor(loadedRequests(loaded, 1).front());
  tat::ControllerRecheck recheck;
  const auto result = recheck.run(w, {&underpowered});
  EXPECT_TRUE(result.limited_by_gravity);
  EXPECT_FALSE(result.certified());
  EXPECT_DOUBLE_EQ(result.scale, 1.0);
  EXPECT_DOUBLE_EQ(result.trajectory.duration, w.duration);
}

TEST(ControllerRecheck, RejectsNonsense) {
  const tat::RobotModel loaded = arm(7.0);
  const auto w = waypointsFor(loadedRequests(loaded, 1).front());
  tat::ControllerRecheck recheck;
  EXPECT_THROW(recheck.run(w, {}), std::invalid_argument);
  recheck.stages.clear();
  EXPECT_THROW(recheck.run(w, {&loaded}), std::invalid_argument);
  EXPECT_THROW(tat::stretched(w, 0.0), std::invalid_argument);
  EXPECT_THROW(tat::probesFor(w, tat::Probing{-1.0, false}), std::invalid_argument);
}

TEST(ControllerInterpolation, PicksWhatTheControllerPicksFromWhatTheWaypointsCarry) {
  // Two segments on one axis: 0 -> 1 -> 1 over 1 s each.
  tat::SampledTrajectory w;
  w.times.resize(3);
  w.times << 0.0, 1.0, 2.0;
  w.duration = 2.0;
  w.positions.resize(3, 1);
  w.positions << 0.0, 1.0, 1.0;
  EXPECT_EQ(tat::interpolationFor(w), tat::Interpolation::kLinear);
  // The slope goes from 1 rad/s to 0 at the middle waypoint.
  EXPECT_EQ(tat::velocitySteps(w), 1);
  tat::Probes probes;
  probes.times.resize(2);
  probes.times << 0.5, 1.5;
  probes.segments.resize(2);
  probes.segments << 0, 1;
  const auto line = tat::controllerMotion(w, probes);
  EXPECT_DOUBLE_EQ(line.positions(0, 0), 0.5);
  EXPECT_DOUBLE_EQ(line.velocities(0, 0), 1.0);
  EXPECT_DOUBLE_EQ(line.velocities(1, 0), 0.0);
  EXPECT_DOUBLE_EQ(line.accelerations(0, 0), 0.0);

  // With velocities, zero at both ends of the first segment: the cubic
  // 3 t^2 - 2 t^3, whose acceleration is 6 - 12 t.
  w.velocities = Eigen::MatrixXd::Zero(3, 1);
  EXPECT_EQ(tat::interpolationFor(w), tat::Interpolation::kCubic);
  EXPECT_EQ(tat::velocitySteps(w), 0);
  const auto cubic = tat::controllerMotion(w, probes);
  EXPECT_NEAR(cubic.positions(0, 0), 0.5, 1e-15);
  EXPECT_NEAR(cubic.velocities(0, 0), 1.5, 1e-15);
  EXPECT_NEAR(cubic.accelerations(0, 0), 0.0, 1e-15);

  w.accelerations = Eigen::MatrixXd::Zero(3, 1);
  EXPECT_EQ(tat::interpolationFor(w), tat::Interpolation::kQuintic);

  // Accelerations without velocities, or a field on only some
  // waypoints, are not something the controller interpolates.
  tat::SampledTrajectory odd = w;
  odd.velocities.resize(0, 0);
  EXPECT_THROW(tat::interpolationFor(odd), std::invalid_argument);
  odd = w;
  odd.velocities = Eigen::MatrixXd::Zero(2, 1);
  EXPECT_THROW(tat::interpolationFor(odd), std::invalid_argument);
}

}  // namespace
