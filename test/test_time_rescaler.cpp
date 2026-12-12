#include <gtest/gtest.h>

#include <cmath>

#include "tat/time_rescaler.hpp"

namespace {

Eigen::VectorXd constantLimits(int dof, double value) {
  return Eigen::VectorXd::Constant(dof, value);
}

/// A trajectory whose velocity is a constant `velocity` and whose
/// acceleration is a constant `acceleration`, so what the rescaler
/// should do is exactly computable by hand.
tat::TrajectorySampler flat(double velocity, double acceleration) {
  return [velocity, acceleration](const Eigen::VectorXd &times,
                                  int derivative) {
    Eigen::MatrixXd values(times.size(), 1);
    for (int row = 0; row < times.size(); ++row) {
      if (derivative == 0) values(row, 0) = velocity * times(row);
      if (derivative == 1) values(row, 0) = velocity;
      if (derivative == 2) values(row, 0) = acceleration;
    }
    return values;
  };
}

TEST(TimeRescaler, LeavesALegalTrajectoryAlone) {
  const auto trajectory = tat::rescaleAndSample(
      flat(1.0, 2.0), 1.0, constantLimits(1, 2.0), constantLimits(1, 4.0),
      0.02);
  EXPECT_DOUBLE_EQ(trajectory.time_scale, 1.0);
  EXPECT_DOUBLE_EQ(trajectory.duration, 1.0);
  EXPECT_EQ(trajectory.passes, 0);
  // ceil(1.0 / 0.02) + 1 samples, first at 0 and last exactly at the end
  EXPECT_EQ(trajectory.times.size(), 51);
  EXPECT_DOUBLE_EQ(trajectory.times(0), 0.0);
  EXPECT_DOUBLE_EQ(trajectory.times(50), 1.0);
}

TEST(TimeRescaler, SlowsDownAVelocityOvershootWithTheMargin) {
  // 10 % over the velocity limit: scale 1.1, times the 0.1 % margin.
  const auto trajectory = tat::rescaleAndSample(
      flat(1.1, 0.0), 2.0, constantLimits(1, 1.0), std::nullopt, 0.02);
  EXPECT_NEAR(trajectory.time_scale, 1.1 * 1.001, 1e-15);
  EXPECT_NEAR(trajectory.duration, 2.0 * 1.1 * 1.001, 1e-14);
  EXPECT_LE(trajectory.maxVelocity(), 1.0);
}

TEST(TimeRescaler, TakesTheSquareRootOfAnAccelerationOvershoot) {
  // Slowing by s divides acceleration by s squared, so a factor-4
  // overshoot needs a factor-2 slowdown, not a factor-4 one.
  const auto trajectory = tat::rescaleAndSample(
      flat(0.0, 4.0), 1.0, constantLimits(1, 10.0), constantLimits(1, 1.0),
      0.02);
  EXPECT_NEAR(trajectory.time_scale, 2.0 * 1.001, 1e-15);
  EXPECT_LE(trajectory.maxAcceleration(), 1.0);
}

TEST(TimeRescaler, UsesTheWorstOfVelocityAndAcceleration) {
  // Velocity asks for 3, acceleration asks for sqrt(4) = 2.
  const auto trajectory = tat::rescaleAndSample(
      flat(3.0, 4.0), 1.0, constantLimits(1, 1.0), constantLimits(1, 1.0),
      0.02);
  EXPECT_NEAR(trajectory.time_scale, 3.0 * 1.001, 1e-15);
}

TEST(TimeRescaler, JudgesEachAxisAgainstItsOwnLimit) {
  const auto sampler = [](const Eigen::VectorXd &times, int derivative) {
    Eigen::MatrixXd values(times.size(), 2);
    values.col(0).setConstant(derivative == 1 ? 1.0 : 0.0);
    values.col(1).setConstant(derivative == 1 ? 1.0 : 0.0);
    return values;
  };
  Eigen::VectorXd limits(2);
  limits << 10.0, 0.5;  // the second axis is the binding one
  const auto trajectory =
      tat::rescaleAndSample(sampler, 1.0, limits, std::nullopt, 0.02);
  EXPECT_NEAR(trajectory.time_scale, 2.0 * 1.001, 1e-15);
}

/// The reason the correction passes exist: a peak that falls between
/// the validation grid's points but lands on the returned grid.
///
/// The sampler is legal everywhere the 2001-point grid looks, and 50 %
/// over the limit at one point that only the returned grid hits.
///
/// The two grids have to be chosen so that one is not a subset of the
/// other: with a sample period of 0.03 over a second the returned grid
/// is linspace(0, 1, 35), whose spacing of 1/34 shares no point with
/// the validation grid's 0.0005 except the two ends.
TEST(TimeRescaler, CorrectsAPeakTheValidationGridMissed) {
  const double duration = 1.0;
  const double sample_period = 0.03;
  const double spike_time = 5.0 / 34.0;  // a returned sample, not a grid one
  const auto sampler = [&](const Eigen::VectorXd &times, int derivative) {
    Eigen::MatrixXd values(times.size(), 1);
    values.setZero();
    if (derivative != 1) return values;
    for (int row = 0; row < times.size(); ++row) {
      const double distance = std::abs(times(row) - spike_time);
      values(row, 0) = distance < 1e-12 ? 1.5 : 0.5;
    }
    return values;
  };
  const Eigen::VectorXd validation = tat::linspace(0.0, duration, 2001);
  bool spike_on_validation_grid = false;
  for (int index = 0; index < validation.size(); ++index)
    if (std::abs(validation(index) - spike_time) < 1e-12)
      spike_on_validation_grid = true;
  ASSERT_FALSE(spike_on_validation_grid) << "the test's premise is gone";

  const auto trajectory = tat::rescaleAndSample(
      sampler, duration, constantLimits(1, 1.0), std::nullopt, sample_period);
  EXPECT_EQ(trajectory.passes, 1) << "the returned grid was not re-checked";
  EXPECT_GT(trajectory.time_scale, 1.0);
}

/// numpy.linspace's exactness at the end, which the sample grid relies
/// on: 0.1 accumulated ten times is not 1.0, but linspace's last point
/// is.
TEST(TimeRescaler, LinspaceEndsExactly) {
  const auto values = tat::linspace(0.0, 1.0, 11);
  EXPECT_EQ(values.size(), 11);
  EXPECT_DOUBLE_EQ(values(0), 0.0);
  EXPECT_DOUBLE_EQ(values(10), 1.0);
  double accumulated = 0.0;
  for (int index = 0; index < 10; ++index) accumulated += 0.1;
  EXPECT_NE(accumulated, 1.0) << "the premise of this test is gone";
  EXPECT_THROW(tat::linspace(0.0, 1.0, 1), std::invalid_argument);
}

TEST(TimeRescaler, RefusesNonsense) {
  EXPECT_THROW(tat::rescaleAndSample(flat(1.0, 1.0), 0.0,
                                     constantLimits(1, 1.0), std::nullopt, 0.02),
               std::invalid_argument);
  EXPECT_THROW(tat::rescaleAndSample(flat(1.0, 1.0), 1.0,
                                     constantLimits(1, 0.0), std::nullopt, 0.02),
               std::invalid_argument);
  EXPECT_THROW(tat::rescaleAndSample(flat(1.0, 1.0), 1.0,
                                     constantLimits(1, 1.0), std::nullopt, 0.0),
               std::invalid_argument);
}

}  // namespace
