#include "tat/path.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "tat/time_rescaler.hpp"  // linspace

namespace tat {
namespace {

/// The distance between two configurations, summed in index order.
///
/// The order matters more than it looks. Both the resampling below and
/// the chord-length parameter feed this length into ceil(length /
/// spacing), and on the prototype's own paths a segment length lands
/// within 1e-9 of a whole multiple of the spacing on 66 of 180 trials
/// -- shortcut smoothing leaves long straight runs, and those divide
/// evenly. On such a segment the last bit of the sum decides whether
/// one more waypoint is inserted, which changes the knots, the spline,
/// and from there the duration and the verdict. Eigen's norm() is free
/// to add the squares in a vectorized order; numpy's, as the prototype
/// calls it, adds them in index order, and that is what this
/// reproduces. Measured: 9 of 180 paths resampled differently before
/// this was written explicitly.
double segmentLength(const Eigen::RowVectorXd &difference) {
  double sum = 0.0;
  for (int index = 0; index < difference.size(); ++index)
    sum += difference(index) * difference(index);
  return std::sqrt(sum);
}

}  // namespace

Eigen::MatrixXd removeDuplicateWaypoints(const Eigen::MatrixXd &waypoints,
                                         double tolerance) {
  if (waypoints.rows() == 0)
    throw std::invalid_argument("a path needs at least two configurations");
  std::vector<int> kept{0};
  for (int row = 1; row < waypoints.rows(); ++row)
    if (segmentLength(waypoints.row(row) - waypoints.row(kept.back())) >
        tolerance)
      kept.push_back(row);
  if (kept.size() < 2)
    throw std::invalid_argument(
        "a path needs at least two distinct configurations");
  Eigen::MatrixXd result(kept.size(), waypoints.cols());
  for (std::size_t index = 0; index < kept.size(); ++index)
    result.row(index) = waypoints.row(kept[index]);
  return result;
}

Eigen::MatrixXd densify(const Eigen::MatrixXd &waypoints,
                        double max_segment_length) {
  if (max_segment_length <= 0.0)
    throw std::invalid_argument("the maximum spacing must be positive");
  std::vector<Eigen::RowVectorXd> dense{waypoints.row(0)};
  for (int row = 0; row + 1 < waypoints.rows(); ++row) {
    const Eigen::RowVectorXd start = waypoints.row(row);
    const Eigen::RowVectorXd end = waypoints.row(row + 1);
    const double length = segmentLength(end - start);
    const int steps =
        std::max(1, static_cast<int>(std::ceil(length / max_segment_length)));
    for (int step = 1; step <= steps; ++step)
      dense.push_back(start +
                      (static_cast<double>(step) / steps) * (end - start));
  }
  Eigen::MatrixXd result(dense.size(), waypoints.cols());
  for (std::size_t index = 0; index < dense.size(); ++index)
    result.row(index) = dense[index];
  return result;
}

Eigen::VectorXd normalizedChordLength(const Eigen::MatrixXd &waypoints) {
  Eigen::VectorXd positions(waypoints.rows());
  positions(0) = 0.0;
  for (int row = 1; row < waypoints.rows(); ++row)
    positions(row) = positions(row - 1) +
                     segmentLength(waypoints.row(row) - waypoints.row(row - 1));
  const double total = positions(positions.size() - 1);
  if (!(total > 0.0))
    throw std::invalid_argument("the path has zero length");
  positions /= total;
  return positions;
}

Eigen::VectorXd gridpointsFor(int waypoint_count) {
  const int count = std::min(std::max(101, waypoint_count * 10), 3000);
  return linspace(0.0, 1.0, count);
}

}  // namespace tat
