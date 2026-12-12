#ifndef TAT_TIME_RESCALER_HPP
#define TAT_TIME_RESCALER_HPP

#include <Eigen/Core>
#include <functional>
#include <optional>

namespace tat {

/// A timed trajectory, sampled on a fixed period.
struct SampledTrajectory {
  double duration = 0.0;
  double time_scale = 1.0;  ///< how much slower than the solver's answer
  Eigen::VectorXd times;
  Eigen::MatrixXd positions;      ///< one row per sample, one column per axis
  Eigen::MatrixXd velocities;
  Eigen::MatrixXd accelerations;
  int passes = 0;  ///< how many correction passes were needed, 0 to 3

  double maxVelocity() const { return velocities.cwiseAbs().maxCoeff(); }
  double maxAcceleration() const { return accelerations.cwiseAbs().maxCoeff(); }
};

/// Evaluates a parameterized trajectory: `derivative` 0, 1 or 2, one row
/// of the result per time, one column per axis.
using TrajectorySampler =
    std::function<Eigen::MatrixXd(const Eigen::VectorXd &times, int derivative)>;

/// Slow a trajectory down until the samples that are actually returned
/// respect the velocity and acceleration limits, then sample it.
///
/// This is a separate module because it is a separate algorithm, and
/// not an obvious one. TOPP-RA returns a trajectory that satisfies its
/// constraints at its own gridpoints; resampling that trajectory on a
/// different, coarser grid can land on a spline peak the solver's grid
/// straddled. The prototype therefore does three things after the
/// solver, all of which the C++ side has to do identically or its
/// durations will not match:
///
///   1. measure the worst velocity and acceleration overshoot on a
///      fixed 2001-point grid and divide time by it, with a 0.1 %
///      margin on top;
///   2. resample on the grid that will actually be returned;
///   3. if that grid is still over a limit, correct again -- at most
///      twice, not until convergence.
///
/// Acceleration enters as a square root because slowing a trajectory by
/// a factor s divides velocity by s and acceleration by s squared.
///
/// Torque is deliberately not part of this. Slowing down divides the
/// inertial and Coriolis terms but leaves gravity untouched, so a
/// gravity-dominated torque violation cannot be fixed by going slower;
/// torque belongs in the solver, where the velocity profile can be
/// reshaped rather than merely stretched.
SampledTrajectory rescaleAndSample(
    const TrajectorySampler &sampler, double duration_before_rescaling,
    const Eigen::VectorXd &velocity_limits,
    const std::optional<Eigen::VectorXd> &acceleration_limits,
    double sample_period);

/// Sample the solver's trajectory stretched by `time_scale`, on the
/// grid `sample_period` implies. This is the step rescaleAndSample
/// repeats; it is public because slowing a trajectory down for a
/// reason the rescaler knows nothing about -- torque, say -- has to
/// produce exactly the same samples, or the two would disagree about
/// what the trajectory is.
///
/// Under a time scale s the path is unchanged, velocity divides by s
/// and acceleration by s squared. Inverse dynamics is quadratic in
/// velocity, so the inertial and Coriolis terms divide by s squared
/// too; gravity does not move at all.
SampledTrajectory sampleAtScale(const TrajectorySampler &sampler,
                                double duration_before_rescaling,
                                double time_scale, double sample_period);

/// numpy.linspace, including its last-element exactness: the end point
/// is assigned, not accumulated, so a duration divides without drift.
Eigen::VectorXd linspace(double start, double stop, int count);

}  // namespace tat

#endif  // TAT_TIME_RESCALER_HPP
