#ifndef TAT_PATH_HPP
#define TAT_PATH_HPP

#include <Eigen/Core>

namespace tat {

/// The steps the prototype takes on a geometric path before a spline is
/// fitted to it. They are small, but each one changes the curve, so
/// they are here rather than inside the parameterizer, where they would
/// be easy to forget and impossible to test on their own.

/// Drop consecutive waypoints that are the same point.
///
/// A repeated waypoint gives the spline a zero-length segment, which no
/// amount of care further down recovers from.
Eigen::MatrixXd removeDuplicateWaypoints(const Eigen::MatrixXd &waypoints,
                                         double tolerance = 1e-10);

/// Split long segments so that no two consecutive waypoints are further
/// apart than max_segment_length, by linear interpolation.
///
/// The point is not accuracy for its own sake: a spline through sparse
/// waypoints bulges away from the straight segments that were actually
/// collision-checked, and can cut a corner through an obstacle the
/// checked path went around. Deviation falls with the square of the
/// spacing, so resampling the polyline first keeps the spline close to
/// what was checked without changing the geometric path.
Eigen::MatrixXd densify(const Eigen::MatrixXd &waypoints,
                        double max_segment_length);

/// Cumulative chord length, scaled to [0, 1] -- the path parameter the
/// spline is fitted against.
Eigen::VectorXd normalizedChordLength(const Eigen::MatrixXd &waypoints);

/// The solver's grid: as many points as the prototype asks for, which is
/// ten per waypoint, never fewer than 101 and never more than 3000.
Eigen::VectorXd gridpointsFor(int waypoint_count);

}  // namespace tat

#endif  // TAT_PATH_HPP
