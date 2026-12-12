#include "tat/parametrizer.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

namespace tat {
namespace {

/// toppra's own threshold, from its constants module.
constexpr double kTiny = 1e-8;
/// What toppra charges for an interval it cannot time, in seconds.
constexpr double kStalledInterval = 5.0;

}  // namespace

SplineTrajectory::SplineTrajectory(const CubicPath &path,
                                   const Eigen::VectorXd &gridpoints,
                                   const Eigen::VectorXd &squared_velocities) {
  if (gridpoints.size() != squared_velocities.size())
    throw std::invalid_argument(
        "one squared path velocity per gridpoint is required");
  if (gridpoints.size() < 2)
    throw std::invalid_argument("a parametrization needs at least 2 gridpoints");
  if ((squared_velocities.array() < 0.0).any())
    throw std::invalid_argument("a squared velocity cannot be negative");

  const int count = static_cast<int>(gridpoints.size());
  const Eigen::VectorXd velocities = squared_velocities.cwiseSqrt();

  // The time each gridpoint is reached, from the average path velocity
  // across the interval leading to it.
  std::vector<double> times{0.0};
  std::vector<int> kept{0};
  for (int index = 1; index < count; ++index) {
    const double average = 0.5 * (velocities(index - 1) + velocities(index));
    const double span = gridpoints(index) - gridpoints(index - 1);
    double step;
    if (average > kTiny) {
      step = span / average;
    } else {
      step = kStalledInterval;
      ++stalled_;
    }
    const double reached = times.back() + step;
    // An interval so short it rounds to nothing would give the spline a
    // zero-length segment, so the gridpoint at its far end is dropped.
    if (step < kTiny) {
      ++dropped_;
      continue;
    }
    times.push_back(reached);
    kept.push_back(index);
  }
  if (times.size() < 2)
    throw std::runtime_error(
        "the whole parametrization collapsed to a single instant");

  Eigen::VectorXd knots(times.size());
  Eigen::MatrixXd positions(times.size(), path.dof());
  for (std::size_t row = 0; row < times.size(); ++row) {
    knots(row) = times[row];
    positions.row(row) = path.evaluate(gridpoints(kept[row]), 0).transpose();
  }

  // The end slopes are joint velocities: the path's tangent at each end
  // of its own interval, times the path velocity the solver asked for
  // there. Those come from the full velocity vector, not the kept one.
  const Eigen::VectorXd start_slope =
      path.evaluate(path.breakpoints()(0), 1) * velocities(0);
  const Eigen::VectorXd end_slope =
      path.evaluate(path.breakpoints()(path.segments()), 1) *
      velocities(count - 1);

  spline_ = std::make_shared<CubicPath>(
      CubicPath::clampedThrough(knots, positions, start_slope, end_slope));
  duration_ = knots(knots.size() - 1) - knots(0);
}

}  // namespace tat
