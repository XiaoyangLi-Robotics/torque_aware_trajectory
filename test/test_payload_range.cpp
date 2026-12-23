// The payloads an arm can carry through a trajectory it is not going to
// change the timing of.
//
// The range is worked out from two masses, on the strength of torque being
// linear in the payload. What it is held against is the verdict itself:
// models built with one mass after another, each put through TorqueChecker
// on its own.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "golden.hpp"
#include "tat/payload_range.hpp"
#include "tat/trajectory_certifier.hpp"

namespace {

using Status = tat::PayloadRange::Status;

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}
const std::string kInertia =
    repoFile("config/kuka_iiwa_pybullet_inertia.yaml");

tat::Limits kuka() {
  return tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"));
}

/// The same joints with other torque limits, to put an arm in a spot no
/// real one is in.
tat::Limits madeUp(double shoulder, double others) {
  const tat::Limits real = kuka();
  Eigen::VectorXd torque = Eigen::VectorXd::Constant(7, others);
  torque(1) = shoulder;
  return tat::Limits::checked(real.joint_names, real.velocity, torque,
                              "made up for this test");
}

tat::ArmWith arms(const std::string &inertia = kInertia,
                  const Eigen::Vector3d &center = {0.0, 0.0, 0.05},
                  const tat::Limits &limits = kuka()) {
  return [=](double mass) {
    tat::Payload payload{mass, "lbr_iiwa_link_7", center};
    return tat::RobotModel(repoFile("models/kuka_iiwa/model.urdf"), limits,
                           payload, inertia);
  };
}

/// The verdict on what a controller executes: a new model for this mass.
double utilization(const tat::ArmWith &arm, const tat::SampledTrajectory &w,
                   double mass) {
  const auto motion = tat::controllerMotion(
      w, tat::probesFor(w, tat::ControllerRecheck().stages.back()));
  const tat::RobotModel model = arm(mass);
  return tat::TorqueChecker(model).check(motion).max_utilization;
}

/// A pose held for a tenth of a second.
tat::SampledTrajectory held(const std::vector<double> &pose) {
  tat::SampledTrajectory w;
  w.times = Eigen::VectorXd::LinSpaced(2, 0.0, 0.1);
  w.duration = 0.1;
  w.positions = Eigen::RowVectorXd::Map(pose.data(), 7).replicate(2, 1);
  w.velocities = w.accelerations = Eigen::MatrixXd::Zero(2, 7);
  return w;
}
const std::vector<double> kReachingOut = {0.0, 1.5, 0.0, 0.0, 0.0, 0.0, 0.0};

/// Recorded paths, timed for `mass` the way the ROS wrapper does it.
std::vector<tat::SampledTrajectory> timed(double mass, int every) {
  std::vector<tat::SampledTrajectory> result;
  const tat::RobotModel model = arms()(mass);
  int index = 0;
  for (const auto &file : tat_test::trialFiles()) {
    if (index++ % every != 0) continue;
    tat::TrajectoryCertifier::Request request;
    request.waypoints = tat_test::toMatrix(
        tat_test::readJson(file).at("parameterization").at("path"));
    request.parameterization.velocity_limits = kuka().velocity;
    request.parameterization.acceleration_limits =
        Eigen::VectorXd::Constant(7, 60.0);
    request.parameterization.torque_model = &model;
    request.parameterization.sample_period = 0.02;
    request.torque_recheck.enabled = request.controller_recheck.enabled = true;
    const auto certificate = tat::TrajectoryCertifier::certify(request);
    if (certificate.certified()) result.push_back(certificate.trajectory);
  }
  return result;
}

/// Inside passes, and just outside does not, by the verdict.
void expectTight(const tat::ArmWith &arm, const tat::SampledTrajectory &w,
                 const tat::PayloadRange &range, double tolerance) {
  ASSERT_EQ(range.status, Status::kRange);
  ASSERT_TRUE(range.max_kg);
  ASSERT_LT(range.min_kg, *range.max_kg);
  const double allowed = 1.0 + tolerance;
  for (const double part : {0.0, 0.5, 1.0})
    EXPECT_LE(utilization(arm, w,
                          range.min_kg + part * (*range.max_kg - range.min_kg)),
              allowed)
        << part;
  EXPECT_GT(utilization(arm, w, *range.max_kg * (1.0 + 3e-6)), allowed);
  if (range.min_kg > 0.0)
    EXPECT_GT(utilization(arm, w, range.min_kg * (1.0 - 3e-6)), allowed);
}

}  // namespace

/// Timed for 2 kg, so the range has to have 2 kg in it, and to end not far
/// above, because the timing is as fast as 2 kg allows.
TEST(PayloadRange, EndsWhereTheVerdictChanges) {
  int ranges = 0;
  for (const auto &w : timed(2.0, 30)) {
    for (const std::string &inertia : {kInertia, std::string()})
      for (const double tolerance : {0.0, 0.1}) {
        const auto arm = arms(inertia);
        const auto range = tat::payloadRange(arm, w, tolerance);
        if (range.status == Status::kOverSpeed) continue;
        expectTight(arm, w, range, tolerance);
        if (inertia == kInertia) EXPECT_TRUE(range.contains(2.0));
        ++ranges;
      }
  }
  EXPECT_GE(ranges, 12);
}

/// The scan: every mass on a grid, judged on its own, against the range.
TEST(PayloadRange, AgreesWithAScanOverTheMasses) {
  int inside = 0, outside = 0;
  const auto compare = [&](const tat::ArmWith &arm,
                           const tat::SampledTrajectory &w,
                           const std::string &what) {
    const auto range = tat::payloadRange(arm, w);
    if (range.status == Status::kOverSpeed) return;
    ASSERT_EQ(range.status, Status::kRange) << what;
    ASSERT_TRUE(range.max_kg) << what;
    double first = -1.0, last = -1.0;
    // No step falls on the end itself, where the last bit would decide;
    // EndsWhereTheVerdictChanges looks there, from both sides.
    const int steps = 61;
    for (int step = 0; step <= steps; ++step) {
      const double mass = 1.5 * *range.max_kg * step / steps;
      const bool passes = utilization(arm, w, mass) <= 1.0;
      EXPECT_EQ(range.contains(mass), passes) << what << ", " << mass << " kg";
      ++(passes ? inside : outside);
      if (passes && first < 0.0) first = mass;
      if (passes) last = mass;
    }
    std::cout << "  " << what << ": " << range.min_kg << " to "
              << *range.max_kg << " kg (axis " << range.max_from->axis + 1
              << " at " << range.max_from->time << " s); the scan passes "
              << first << " to " << last << " in steps of "
              << 1.5 * *range.max_kg / steps << "\n";
  };
  for (const double mass : {0.0, 2.0, 7.0}) {
    int index = 0;
    for (const auto &w : timed(mass, 60))
      compare(arms(), w, "timed for " + std::to_string(mass).substr(0, 3) +
                             " kg, path " + std::to_string(index++));
  }
  compare(arms(kInertia, {0.0, 0.0, -1.5}, madeUp(40.0, 300.0)),
          held(kReachingOut), "a counterweight");
  EXPECT_GT(inside, 100);
  EXPECT_GT(outside, 100);
}

/// A load behind the shoulder holds up an arm that cannot hold itself.
TEST(PayloadRange, CanStartAboveZero) {
  const auto arm = arms(kInertia, {0.0, 0.0, -1.5}, madeUp(40.0, 300.0));
  const auto w = held(kReachingOut);
  ASSERT_GT(utilization(arm, w, 0.0), 1.0);
  for (const double tolerance : {0.0, 0.05}) {
    const auto range = tat::payloadRange(arm, w, tolerance);
    ASSERT_EQ(range.status, Status::kRange);
    EXPECT_GT(range.min_kg, 0.1);
    ASSERT_TRUE(range.min_from);
    EXPECT_EQ(range.min_from->axis, 1);
    expectTight(arm, w, range, tolerance);
    EXPECT_FALSE(range.contains(0.0));
  }
}

TEST(PayloadRange, IsEmptyWhenNoPayloadHelps) {
  // The arm alone is over, and any load in front of it makes it worse.
  const auto arm = arms(kInertia, {0.0, 0.0, 0.05}, madeUp(40.0, 300.0));
  const auto w = held(kReachingOut);
  const auto range = tat::payloadRange(arm, w);
  EXPECT_EQ(range.status, Status::kNoPayload);
  for (const double mass : {0.0, 0.5, 3.0, 10.0}) {
    EXPECT_FALSE(range.contains(mass));
    EXPECT_GT(utilization(arm, w, mass), 1.0);
  }
  EXPECT_FALSE(range.speed || range.min_from || range.max_from);
  // Over whatever the load is, because the load does not come into it.
  EXPECT_EQ(tat::payloadRange(
                arms(kInertia, {0.0, 0.0, 0.05}, madeUp(1e-3, 300.0)),
                held(std::vector<double>(7, 0.0)))
                .status,
            Status::kNoPayload);
}

/// Straight up, the load is over every axis it could pull at.
TEST(PayloadRange, CanHaveNoUpperBound) {
  const auto w = held(std::vector<double>(7, 0.0));
  for (const std::string &inertia : {kInertia, std::string()}) {
    const auto range = tat::payloadRange(arms(inertia), w);
    EXPECT_EQ(range.status, Status::kRange);
    EXPECT_FALSE(range.max_kg) << *range.max_kg;
    EXPECT_EQ(range.min_kg, 0.0);
    for (const double mass : {0.0, 7.0, 5000.0}) {
      EXPECT_TRUE(range.contains(mass));
      EXPECT_LE(utilization(arms(inertia), w, mass), 1.0) << mass;
    }
  }
}

/// Speed has nothing to do with the load, so it is not the answer that no
/// load fits, even where that is true as well.
TEST(PayloadRange, DoesNotCallTooFastTooHeavy) {
  tat::SampledTrajectory w = held(kReachingOut);
  w.times(1) = w.duration = 1.0;
  w.positions(1, 2) = 1.5;  // peaks at 1.875 * 1.5 rad/s, of 1.75
  for (const auto &limits : {kuka(), madeUp(40.0, 300.0)}) {
    const auto range =
        tat::payloadRange(arms(kInertia, {0.0, 0.0, 0.05}, limits), w);
    EXPECT_EQ(range.status, Status::kOverSpeed);
    ASSERT_TRUE(range.speed);
    EXPECT_EQ(range.speed->axis, 2);
    EXPECT_GT(range.speed->excess(), 0.0);
    EXPECT_FALSE(range.contains(0.0));
  }
  // At a tolerance the verdict would let it through at, so does this.
  w.positions(1, 2) = 1.02 * kuka().velocity(2) / 1.875;
  EXPECT_EQ(tat::payloadRange(arms(), w).status, Status::kOverSpeed);
  EXPECT_EQ(tat::payloadRange(arms(), w, 0.05).status, Status::kRange);

  tat::SampledTrajectory line;
  line.times = Eigen::VectorXd::LinSpaced(3, 0.0, 2.0);
  line.duration = 2.0;
  line.positions = Eigen::MatrixXd::Zero(3, 7);
  line.positions(2, 3) = -0.5;
  const auto stepping = tat::payloadRange(arms(), line);
  EXPECT_EQ(stepping.status, Status::kVelocityStep);
  ASSERT_TRUE(stepping.step);
  EXPECT_EQ(stepping.step->time, 1.0);
  EXPECT_EQ(stepping.step->axis, 3);
}

/// Samples given besides the controller's motion count as much.
TEST(PayloadRange, HoldsForTheOtherSamplesToo) {
  const auto w = held({0.0, 0.8, 0.0, -0.8, 0.0, 0.5, 0.0});
  tat::SampledTrajectory other = w;
  other.accelerations.setConstant(-6.0);
  const auto alone = tat::payloadRange(arms(), w);
  const auto both = tat::payloadRange(arms(), w, 0.0, {other});
  ASSERT_TRUE(alone.max_kg && both.max_kg);
  EXPECT_LT(*both.max_kg, 0.95 * *alone.max_kg);
  const auto over = [&](double mass) {
    const tat::RobotModel model = arms()(mass);
    return tat::TorqueChecker(model).check(other).max_utilization;
  };
  EXPECT_LE(over(*both.max_kg), 1.0);
  EXPECT_GT(over(*both.max_kg * (1.0 + 3e-6)), 1.0);
  other.velocities(0, 0) = 9.0;
  EXPECT_EQ(tat::payloadRange(arms(), w, 0.0, {other}).status,
            Status::kOverSpeed);
}

TEST(PayloadRange, RefusesWhatTheVerdictRefuses) {
  const auto w = held(kReachingOut);
  EXPECT_ANY_THROW(tat::payloadRange(arms(), w, -0.1));
  EXPECT_ANY_THROW(tat::payloadRange(arms(), w, std::nan("")));
  tat::SampledTrajectory bad = w;
  bad.positions(1, 3) = std::nan("");
  EXPECT_ANY_THROW(tat::payloadRange(arms(), bad));
  bad = w;
  bad.times(1) = 0.0;
  EXPECT_ANY_THROW(tat::payloadRange(arms(), bad));
}
