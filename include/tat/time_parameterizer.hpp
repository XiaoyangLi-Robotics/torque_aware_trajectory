#ifndef TAT_TIME_PARAMETERIZER_HPP
#define TAT_TIME_PARAMETERIZER_HPP

#include <Eigen/Core>
#include <array>
#include <optional>
#include <string>

#include "tat/robot_model.hpp"
#include "tat/spline.hpp"
#include "tat/time_rescaler.hpp"

namespace tat {

/// Time-parameterize a geometric path under velocity, acceleration and
/// actuator-torque limits, with TOPP-RA.
///
/// Four things here are settings rather than defaults, because the two
/// toppra builds disagree on all four and a mismatch shows up as a
/// duration difference that looks like a solver bug:
///
///   * the discretization scheme, per constraint (velocity is
///     Collocation, acceleration and torque are Interpolation);
///   * the solver (Seidel, not toppra C++'s default qpOASES);
///   * the gridpoints, passed in full rather than as a count;
///   * what happens after the solver, which is rescaleAndSample.
class TimeParameterizer {
 public:
  struct Options {
    Eigen::VectorXd velocity_limits;
    /// Absent is allowed only with a torque constraint: without either
    /// there is no second-order constraint at all.
    std::optional<Eigen::VectorXd> acceleration_limits;
    /// The arm the torque constraint is built on -- carrying the
    /// payload, if the trajectory is being timed for a loaded arm. Null
    /// leaves torque out of the optimization entirely. It must outlive
    /// the call: toppra's constraint keeps a reference to the model.
    const RobotModel *torque_model = nullptr;
    /// The solver's grid. Empty means gridpointsFor(waypoint count).
    Eigen::VectorXd gridpoints;
    double sample_period = 0.02;
  };

  struct Result {
    bool success = false;
    std::string reason;
    /// What TOPP-RA itself returned, before any rescaling.
    /// How long TOPP-RA's own answer lasts, in seconds, before the
    /// rescaling loop lengthens it. Not how long solving took: this is
    /// a property of the trajectory, and it is the number the golden
    /// data records as toppra_duration_sec.
    double duration_before_rescaling = 0.0;
    /// What comes out after rescaleAndSample; its `duration` is what the
    /// prototype reports as the trajectory's duration.
    SampledTrajectory trajectory;
    /// The solver's trajectory itself, before any rescaling, so a
    /// caller can resample it on its own grid -- which is how the
    /// rescaling can be compared separately from the solver.
    TrajectorySampler sampler;
    /// TOPP-RA's own output: the grid it solved on and the squared path
    /// velocity it found at each point.
    Eigen::VectorXd gridpoints, squared_path_velocities;
    /// The parametrizer's two degenerate-grid guards; see
    /// SplineTrajectory. Anything other than zero deserves a look.
    int dropped_gridpoints = 0, stalled_intervals = 0;
  };

  /// The path must outlive the call; the returned sampler keeps
  /// referring to it.
  static Result run(const CubicPath &path, const Options &options);
};

}  // namespace tat

#endif  // TAT_TIME_PARAMETERIZER_HPP
