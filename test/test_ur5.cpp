// A second arm, end to end: a Universal Robots UR5 with 3 kg.
//
// Everything else here is graded on one KUKA. This is an arm with another
// number of joints, other names, other limits and its flange on a fixed
// link, held to numbers written down here rather than read from the
// configuration under test.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include "tat/controller_interpolation.hpp"
#include "tat/robot_model.hpp"
#include "tat/trajectory_certifier.hpp"

namespace {

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}
const std::string kUrdf = repoFile("models/ur5/ur5.urdf");

/// Universal Robots' figures, in the order of the chain.
const std::vector<std::string> kJoints = {
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};
const Eigen::VectorXd kTorque =
    (Eigen::VectorXd(6) << 150, 150, 150, 28, 28, 28).finished();
constexpr double kSpeed = 180.0 * M_PI / 180.0;

tat::Limits ur5Limits() {
  return tat::Limits::fromYaml(repoFile("config/ur5_limits.yaml"));
}

/// The load's shape is made up for this test: 3 kg, 50 mm off the flange.
tat::RobotModel ur5(double payload_kg) {
  return tat::RobotModel(kUrdf, ur5Limits(),
                         {payload_kg, "tool0", {0.0, 0.0, 0.05}});
}

/// A reach out and round, all six joints moving.
Eigen::MatrixXd reach() {
  Eigen::MatrixXd path(3, 6);
  path << 0.0, -1.6, 1.8, -1.8, -1.57, 0.0,  //
      0.7, -1.0, 1.1, -1.5, -1.2, 0.5,       //
      1.4, -0.4, 0.4, -1.2, -0.8, 1.0;
  return path;
}

tat::TrajectoryCertifier::Request requestFor(const tat::RobotModel &arm) {
  tat::TrajectoryCertifier::Request request;
  request.waypoints = reach();
  request.parameterization.velocity_limits = ur5Limits().velocity;
  request.parameterization.acceleration_limits =
      Eigen::VectorXd::Constant(6, 60.0);
  request.parameterization.torque_model = &arm;
  request.parameterization.sample_period = 0.02;
  request.torque_recheck.enabled = true;
  request.controller_recheck.enabled = true;
  return request;
}

/// The largest share of each joint's torque limit, and of the speed limit,
/// on what the controller executes: from the numbers above, not from the
/// limits the certifier was given.
struct Peaks {
  Eigen::VectorXd torque = Eigen::VectorXd::Zero(6);
  Eigen::VectorXd speed = Eigen::VectorXd::Zero(6);
};
Peaks executed(const tat::RobotModel &arm,
               const tat::SampledTrajectory &waypoints) {
  const auto motion = tat::controllerMotion(
      waypoints, tat::probesFor(waypoints, tat::Probing{1e-4, false}));
  Peaks peaks;
  for (int row = 0; row < motion.positions.rows(); ++row) {
    const Eigen::VectorXd torque = arm.inverseDynamics(
        motion.positions.row(row).transpose(),
        motion.velocities.row(row).transpose(),
        motion.accelerations.row(row).transpose());
    peaks.torque =
        peaks.torque.cwiseMax(torque.cwiseAbs().cwiseQuotient(kTorque));
    peaks.speed = peaks.speed.cwiseMax(
        motion.velocities.row(row).transpose().cwiseAbs() / kSpeed);
  }
  return peaks;
}

}  // namespace

TEST(Ur5, HasItsOwnLimitsUnderItsOwnNames) {
  const tat::Limits limits = ur5Limits();
  EXPECT_EQ(limits.joint_names, kJoints);
  EXPECT_EQ(limits.torque, kTorque);
  for (int axis = 0; axis < 6; ++axis)
    EXPECT_NEAR(limits.velocity[axis], kSpeed, 1e-6);
  EXPECT_NE(limits.source.find("Universal Robots"), std::string::npos);
}

TEST(Ur5, IsNotCertifiedWithTheKukasLimits) {
  const auto kuka =
      tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"));
  try {
    const tat::RobotModel arm(kUrdf, kuka);
    FAIL() << "a UR5 was built with the KUKA's limits";
  } catch (const std::exception &error) {
    EXPECT_NE(std::string(error.what()).find("shoulder_pan_joint"),
              std::string::npos)
        << error.what();
  }
}

/// Stretched out level, by hand: each mass times its distance from the
/// joint. The masses and lengths are ur_description's.
TEST(Ur5, HoldsTheTorqueAHandCalculationGives) {
  constexpr double g = 9.81;
  constexpr double upper = 0.425, fore = 0.39225, reach = upper + fore;
  const Eigen::VectorXd level = Eigen::VectorXd::Zero(6);
  const auto still = [&level](double payload_kg) -> Eigen::VectorXd {
    return ur5(payload_kg).inverseDynamics(level, level, level);
  };
  // Both wrists' and the last link's masses hang at the end of the
  // forearm, along the joint axes, so their distance is the reach.
  const double wrists = 1.219 + 1.219 + 0.1879;
  const double shoulder =
      g * (8.393 * 0.2125 + 2.33 * (upper + 0.24225) + wrists * reach);
  const double elbow = g * (2.33 * 0.24225 + wrists * fore);
  EXPECT_NEAR(std::abs(still(0.0)[1]), shoulder, 0.02);
  EXPECT_NEAR(std::abs(still(0.0)[2]), elbow, 0.02);
  // 3 kg adds its own weight at the same distances, and nothing about the
  // vertical first joint.
  EXPECT_NEAR(std::abs(still(3.0)[1]), shoulder + g * 3.0 * reach, 0.02);
  EXPECT_NEAR(std::abs(still(3.0)[2]), elbow + g * 3.0 * fore, 0.02);
  EXPECT_NEAR(still(3.0)[0], 0.0, 1e-6);
}

TEST(Ur5, IsCertifiedAtThreeKilogramsWithinItsLimits) {
  const tat::RobotModel arm = ur5(3.0);
  const auto certificate =
      tat::TrajectoryCertifier::certify(requestFor(arm));
  ASSERT_TRUE(certificate.certified()) << certificate.reason;

  const Peaks peaks = executed(arm, certificate.trajectory);
  std::cout << "duration " << certificate.trajectory.duration
            << " s; share of each torque limit "
            << peaks.torque.transpose() << "; of the speed limit "
            << peaks.speed.transpose() << std::endl;
  EXPECT_LE(peaks.torque.maxCoeff(), 1.0);
  EXPECT_LE(peaks.speed.maxCoeff(), 1.0);
  // It is one of these limits that sets the pace, not some smaller one.
  EXPECT_GT(std::max(peaks.torque.maxCoeff(), peaks.speed.maxCoeff()), 0.9);
  ASSERT_TRUE(certificate.controller);
  EXPECT_NEAR(certificate.controller->torque.front().max_utilization,
              peaks.torque.maxCoeff(), 1e-9);
}

/// The same motion, run faster until it cannot be driven.
TEST(Ur5, IsRefusedAtTheLimitThatIsItsOwn) {
  const tat::RobotModel arm = ur5(3.0);
  auto motion =
      tat::TrajectoryCertifier::certify(requestFor(arm)).trajectory;
  constexpr double faster = 1.5;
  motion.times /= faster;
  motion.velocities *= faster;
  motion.accelerations *= faster * faster;
  const auto verdict = tat::TorqueChecker(arm).check(motion);
  EXPECT_FALSE(verdict.certified);
  ASSERT_TRUE(verdict.firstOver());
  const tat::TorqueViolation first = *verdict.firstOver();
  EXPECT_EQ(first.limit, kTorque[first.axis]) << kJoints[first.axis];
  EXPECT_GT(std::abs(first.torque), first.limit);
}

TEST(Ur5, IsSlowerWithTheLoadThanWithout) {
  const tat::RobotModel empty = ur5(0.0), loaded = ur5(3.0);
  const auto without = tat::TrajectoryCertifier::certify(requestFor(empty));
  const auto with = tat::TrajectoryCertifier::certify(requestFor(loaded));
  ASSERT_TRUE(without.certified()) << without.reason;
  ASSERT_TRUE(with.certified()) << with.reason;
  EXPECT_GT(with.trajectory.duration, without.trajectory.duration);
}
