// Where a trajectory first goes over a limit: when, on which joint and by
// how much.
//
// The list of violations is sorted worst first, which is not the same
// question. What is checked here is checked against a plain search through
// every sample, and that the answer is empty exactly when the trajectory
// passes at the same tolerance.
#include <gtest/gtest.h>

#include <cmath>
#include <optional>
#include <string>

#include "golden.hpp"
#include "tat/controller_interpolation.hpp"
#include "tat/robot_model.hpp"
#include "tat/torque_checker.hpp"

namespace {

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}

tat::RobotModel arm(double payload) {
  return tat::RobotModel(
      repoFile("models/kuka_iiwa/model.urdf"),
      tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml")),
      tat_test::kukaPayload(payload),
      repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));
}

/// The arm straight up and still, then leaning further out and shaking
/// harder and harder, so that several joints go over at different times.
tat::SampledTrajectory shaking() {
  tat::SampledTrajectory w;
  const int samples = 400;
  w.times = Eigen::VectorXd::LinSpaced(samples, 0.5, 2.5);
  w.duration = 2.0;
  w.positions = w.velocities = w.accelerations =
      Eigen::MatrixXd::Zero(samples, 7);
  for (int row = 0; row < samples; ++row) {
    const double part = row / (samples - 1.0);
    for (int axis = 0; axis < 7; ++axis) {
      w.positions(row, axis) = 0.8 * part;
      w.accelerations(row, axis) =
          200.0 * part * part * std::sin(40.0 * part + axis);
    }
  }
  return w;
}

struct Found {
  int row, axis;
};
/// The first sample with something over, and the axis furthest over there.
std::optional<Found> search(const Eigen::MatrixXd &values,
                            const Eigen::VectorXd &limits, double tolerance) {
  for (int row = 0; row < values.rows(); ++row) {
    int worst = 0;
    const double utilization = values.row(row)
                                   .transpose()
                                   .cwiseAbs()
                                   .cwiseQuotient(limits)
                                   .maxCoeff(&worst);
    if (utilization > 1.0 + tolerance) return Found{row, worst};
  }
  return std::nullopt;
}

}  // namespace

TEST(FirstViolation, IsTheEarliestAndNotTheWorst) {
  const auto model = arm(7.0);
  const auto w = shaking();
  const auto certificate = tat::TorqueChecker(model).check(w);
  ASSERT_FALSE(certificate.violations.empty());
  for (const double tolerance : {0.0, 0.05, 0.5}) {
    const auto expected =
        search(certificate.torques, model.limits().torque, tolerance);
    ASSERT_TRUE(expected);
    const auto first = certificate.firstOver(tolerance);
    ASSERT_TRUE(first) << tolerance;
    const double torque = certificate.torques(expected->row, expected->axis);
    const double limit = model.limits().torque(expected->axis);
    EXPECT_EQ(first->time, w.times(expected->row));
    EXPECT_EQ(first->axis, expected->axis);
    EXPECT_EQ(first->torque, torque);
    EXPECT_EQ(first->limit, limit);
    EXPECT_DOUBLE_EQ(first->excess(), std::abs(torque) - limit);
    EXPECT_GT(first->excess(), tolerance * limit);
    EXPECT_LT(first->time, certificate.violations.front().time)
        << "the first is also the worst: this shows nothing";
  }
}

/// Nothing over means no first, at the tolerance the verdict was given at
/// and to the last bit of it.
TEST(FirstViolation, IsThereExactlyWhenTheTrajectoryFails) {
  const auto certificate = tat::TorqueChecker(arm(7.0)).check(shaking());
  const double at = certificate.max_utilization - 1.0;
  ASSERT_GT(at, 0.0);
  for (const double tolerance :
       {0.0, 0.5 * at, std::nextafter(at, 0.0), at, std::nextafter(at, 9.0),
        2.0 * at})
    EXPECT_EQ(certificate.firstOver(tolerance).has_value(),
              certificate.max_utilization > 1.0 + tolerance)
        << tolerance;
  EXPECT_FALSE(certificate.firstOver(2.0 * at));
  tat::SampledTrajectory rest = shaking();
  rest.positions.setZero();
  rest.accelerations.setZero();
  const auto passes = tat::TorqueChecker(arm(7.0)).check(rest);
  ASSERT_TRUE(passes.certified);
  EXPECT_FALSE(passes.firstOver());
  EXPECT_ANY_THROW(certificate.firstOver(-0.1));
  EXPECT_ANY_THROW(certificate.firstOver(std::nan("")));
}

TEST(FirstViolation, IsFoundForSpeedToo) {
  const Eigen::VectorXd limits = arm(0.0).limits().velocity;
  const Eigen::VectorXd times = Eigen::VectorXd::LinSpaced(5, 1.0, 3.0);
  Eigen::MatrixXd velocities = Eigen::MatrixXd::Zero(5, 7);
  EXPECT_FALSE(tat::firstOverSpeed(times, velocities, limits));
  velocities(2, 4) = -1.02 * limits(4);
  velocities(2, 1) = 1.01 * limits(1);
  velocities(3, 0) = 3.0 * limits(0);
  velocities(1, 6) = limits(6);  // at its limit is not over it
  const auto first = tat::firstOverSpeed(times, velocities, limits);
  ASSERT_TRUE(first);
  EXPECT_EQ(first->time, 2.0);
  EXPECT_EQ(first->axis, 4);
  EXPECT_EQ(first->velocity, velocities(2, 4));
  EXPECT_NEAR(first->excess(), 0.02 * limits(4), 1e-12);
  const auto tolerant = tat::firstOverSpeed(times, velocities, limits, 0.05);
  ASSERT_TRUE(tolerant);
  EXPECT_EQ(tolerant->time, 2.5);
  EXPECT_EQ(tolerant->axis, 0);
  velocities(0, 0) = std::nan("");
  EXPECT_ANY_THROW(tat::firstOverSpeed(times, velocities, limits));
  EXPECT_ANY_THROW(tat::firstOverSpeed(times, velocities.leftCols(6), limits));
}

TEST(FirstViolation, IsFoundForAStepInVelocity) {
  tat::SampledTrajectory w;
  w.times = Eigen::VectorXd::LinSpaced(5, 0.0, 2.0);
  w.duration = 2.0;
  w.positions = Eigen::MatrixXd::Zero(5, 7);
  EXPECT_FALSE(tat::firstVelocityStep(w));
  // Joint 3 starts at 1.0 s, joint 6 there too and faster, backwards.
  w.positions(3, 2) = 0.1;
  w.positions(4, 2) = 0.2;
  w.positions(3, 5) = -0.3;
  w.positions(4, 5) = -0.6;
  const auto step = tat::firstVelocityStep(w);
  ASSERT_TRUE(step);
  EXPECT_EQ(step->time, 1.0);
  EXPECT_EQ(step->axis, 5);
  EXPECT_NEAR(step->step, -0.6, 1e-12);
  EXPECT_EQ(tat::velocitySteps(w), 1);
}
