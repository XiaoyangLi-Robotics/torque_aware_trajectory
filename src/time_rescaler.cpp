#include "tat/time_rescaler.hpp"

#include <cmath>
#include <stdexcept>

namespace tat {
namespace {

/// The validation grid's size, fixed at the prototype's 2001 points.
constexpr int kValidationSamples = 2001;
/// The margin the prototype adds whenever it rescales at all.
constexpr double kMargin = 1.001;
/// How many correction passes on the returned grid, after the first
/// rescale. Bounded on purpose: a second pass is enough in practice,
/// and anything left over is visible in maxVelocity/maxAcceleration
/// rather than hidden in a loop that runs until it likes the answer.
constexpr int kCorrectionPasses = 2;

double worstRatio(const Eigen::MatrixXd &values,
                  const Eigen::VectorXd &limits) {
  double worst = 0.0;
  for (int row = 0; row < values.rows(); ++row)
    for (int column = 0; column < values.cols(); ++column)
      worst = std::max(worst,
                       std::abs(values(row, column)) / limits(column));
  return worst;
}

}  // namespace

Eigen::VectorXd linspace(double start, double stop, int count) {
  if (count < 2) throw std::invalid_argument("linspace needs at least 2 points");
  Eigen::VectorXd values(count);
  const double step = (stop - start) / (count - 1);
  for (int index = 0; index < count; ++index)
    values(index) = start + step * index;
  values(count - 1) = stop;  // as numpy does, so the end is exact
  return values;
}

SampledTrajectory sampleAtScale(const TrajectorySampler &sampler,
                                double duration_before_rescaling,
                                double time_scale, double sample_period) {
  if (!(time_scale > 0.0))
    throw std::invalid_argument("the time scale must be positive");
  SampledTrajectory result;
  result.duration = duration_before_rescaling * time_scale;
  const int count = std::max(
      2, static_cast<int>(std::ceil(result.duration / sample_period)) + 1);
  result.times = linspace(0.0, result.duration, count);
  const Eigen::VectorXd source_times = result.times / time_scale;
  result.positions = sampler(source_times, 0);
  result.velocities = sampler(source_times, 1) / time_scale;
  result.accelerations =
      sampler(source_times, 2) / (time_scale * time_scale);
  result.time_scale = time_scale;
  return result;
}

SampledTrajectory rescaleAndSample(
    const TrajectorySampler &sampler, double duration_before_rescaling,
    const Eigen::VectorXd &velocity_limits,
    const std::optional<Eigen::VectorXd> &acceleration_limits,
    double sample_period) {
  if (duration_before_rescaling <= 0.0)
    throw std::invalid_argument("the solver's duration must be positive");
  if (sample_period <= 0.0)
    throw std::invalid_argument("the sample period must be positive");
  if ((velocity_limits.array() <= 0.0).any())
    throw std::invalid_argument("velocity limits must be positive");
  if (acceleration_limits && (acceleration_limits->array() <= 0.0).any())
    throw std::invalid_argument("acceleration limits must be positive");

  // Step 1: the fixed validation grid.
  const Eigen::VectorXd validation_times =
      linspace(0.0, duration_before_rescaling, kValidationSamples);
  double ratio = worstRatio(sampler(validation_times, 1), velocity_limits);
  if (acceleration_limits)
    ratio = std::max(
        ratio, std::sqrt(worstRatio(sampler(validation_times, 2),
                                    *acceleration_limits)));
  double time_scale = std::max(1.0, ratio);
  if (time_scale > 1.0) time_scale *= kMargin;

  const auto sample = [&](double scale) {
    return sampleAtScale(sampler, duration_before_rescaling, scale,
                         sample_period);
  };

  // Step 2: the grid that is actually returned.
  SampledTrajectory trajectory = sample(time_scale);

  // Step 3: correct that grid, at most twice.
  for (int pass = 0; pass < kCorrectionPasses; ++pass) {
    double overshoot = worstRatio(trajectory.velocities, velocity_limits);
    if (acceleration_limits)
      overshoot = std::max(
          overshoot, std::sqrt(worstRatio(trajectory.accelerations,
                                          *acceleration_limits)));
    if (overshoot <= 1.0) break;
    time_scale *= overshoot * kMargin;
    trajectory = sample(time_scale);
    trajectory.passes = pass + 1;
  }
  return trajectory;
}

}  // namespace tat
