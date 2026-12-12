#ifndef TAT_SPLINE_HPP
#define TAT_SPLINE_HPP

#include <Eigen/Core>
#include <array>

namespace tat {

/// A piecewise cubic curve through joint space, in scipy's coefficient
/// convention: on segment i the value is
///   sum_k coefficients(k)(i, j) * (s - breakpoint(i))^(3 - k)
/// so index 0 is the cubic term and index 3 the constant.
///
/// Two ways in: adopt coefficients someone else produced (which is how
/// the prototype's own splines are replayed in the tests), or fit one
/// through waypoints with notAKnotThrough.
class CubicPath {
 public:
  CubicPath(const Eigen::VectorXd &breakpoints,
            const std::array<Eigen::MatrixXd, 4> &coefficients);

  /// Fit a cubic spline through the waypoints with the not-a-knot end
  /// condition: the third derivative is continuous across the second
  /// and the second-to-last breakpoint, which is the same as saying the
  /// first two segments are one cubic and the last two are another.
  ///
  /// This is here because the two libraries disagree. The Python
  /// prototype fits its paths with scipy's CubicSpline, whose default
  /// end condition is not-a-knot; toppra's C++ CubicSpline documents
  /// fixed end derivatives. Fitting the path differently would change
  /// its shape, and a shape difference would surface later as a
  /// duration difference that looks like a solver difference. So the
  /// fitting is done here, to scipy's formulation, and tested against
  /// scipy's own coefficients.
  static CubicPath notAKnotThrough(const Eigen::VectorXd &breakpoints,
                                   const Eigen::MatrixXd &waypoints);

  /// Fit a cubic spline through the waypoints with the first derivative
  /// prescribed at both ends -- scipy's bc_type=((1, d0), (1, d1)).
  ///
  /// This is the end condition toppra uses when it turns a solved
  /// parametrization into a trajectory: the trajectory is a spline
  /// through the gridpoints in time, and its end slopes are the joint
  /// velocities the solver asked for there.
  static CubicPath clampedThrough(const Eigen::VectorXd &breakpoints,
                                  const Eigen::MatrixXd &waypoints,
                                  const Eigen::VectorXd &start_slope,
                                  const Eigen::VectorXd &end_slope);

  /// derivative: 0 value, 1 first derivative, 2 second. Evaluating
  /// outside the breakpoints extrapolates with the end segment, as
  /// scipy does.
  Eigen::VectorXd evaluate(double s, int derivative = 0) const;
  /// One row per requested position.
  Eigen::MatrixXd evaluate(const Eigen::VectorXd &positions,
                           int derivative) const;

  const Eigen::MatrixXd &coefficients(int power) const {
    return coefficients_[power];
  }
  const std::array<Eigen::MatrixXd, 4> &coefficients() const {
    return coefficients_;
  }
  int segments() const { return static_cast<int>(breakpoints_.size()) - 1; }
  int dof() const { return static_cast<int>(coefficients_[0].cols()); }
  const Eigen::VectorXd &breakpoints() const { return breakpoints_; }

 private:
  int segmentFor(double s) const;

  Eigen::VectorXd breakpoints_;
  std::array<Eigen::MatrixXd, 4> coefficients_;
};

}  // namespace tat

#endif  // TAT_SPLINE_HPP
