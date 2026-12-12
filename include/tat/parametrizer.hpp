#ifndef TAT_PARAMETRIZER_HPP
#define TAT_PARAMETRIZER_HPP

#include <Eigen/Core>
#include <memory>

#include "tat/spline.hpp"

namespace tat {

/// The trajectory that TOPP-RA's answer describes: joint position as a
/// function of time.
///
/// TOPP-RA returns a path velocity at each gridpoint, which fixes the
/// time each gridpoint is reached but says nothing about what happens
/// between them. toppra offers two readings of that, and they are not
/// close enough to swap:
///
///   * ParametrizeConstAccel holds the path acceleration constant
///     across each interval, which makes joint acceleration
///     discontinuous at every gridpoint;
///   * ParametrizeSpline fits a cubic spline through the gridpoints in
///     time, with the end slopes the solver asked for, which makes
///     acceleration continuous everywhere.
///
/// The Python prototype uses the second one -- it is toppra's default,
/// and nothing in the prototype asks for the other -- while toppra's
/// C++ side offers only the first. Measured on the prototype's own 180
/// trajectories, the two agree on position to 1e-7 rad and on duration
/// to 2e-8 s, but differ by up to 4 rad/s^2 in acceleration. That
/// sounds harmless until the time rescaling downstream, which keys off
/// the largest acceleration on the trajectory and so turned the
/// difference into several per cent of duration, and from there into
/// different torques and different verdicts.
///
/// So this is a port of ParametrizeSpline, including the two guards it
/// carries for degenerate grids, which are counted rather than hidden.
class SplineTrajectory {
 public:
  /// squared_velocities: TOPP-RA's output, the square of the path
  /// velocity at each gridpoint.
  SplineTrajectory(const CubicPath &path, const Eigen::VectorXd &gridpoints,
                   const Eigen::VectorXd &squared_velocities);

  double duration() const { return duration_; }

  /// derivative: 0 joint position, 1 joint velocity, 2 joint
  /// acceleration; one row per time.
  Eigen::MatrixXd eval(const Eigen::VectorXd &times, int derivative) const {
    return spline_->evaluate(times, derivative);
  }

  /// Gridpoints dropped because the time to reach them from the
  /// previous one rounded to nothing.
  int droppedGridpoints() const { return dropped_; }
  /// Intervals where the path velocity was so small that the
  /// prototype's parametrizer gives up and charges a flat 5 seconds.
  /// Anything other than zero here means a trajectory whose duration is
  /// an artifact of that guard, not a solution.
  int stalledIntervals() const { return stalled_; }

 private:
  std::shared_ptr<CubicPath> spline_;  ///< joint position against time
  double duration_ = 0.0;
  int dropped_ = 0;
  int stalled_ = 0;
};

}  // namespace tat

#endif  // TAT_PARAMETRIZER_HPP
