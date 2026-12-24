#ifndef TAT_CONTROLLER_INTERPOLATION_HPP
#define TAT_CONTROLLER_INTERPOLATION_HPP

#include <Eigen/Core>
#include <optional>
#include <vector>

#include "tat/robot_model.hpp"
#include "tat/time_rescaler.hpp"
#include "tat/torque_checker.hpp"

namespace tat {

/// What a controller does between the waypoints it is given.
///
/// A trajectory reaches the motors as timed waypoints, and between them
/// the controller interpolates. joint_trajectory_controller -- checked
/// against ros2_controllers 4.43.1, and against its compiled code in
/// the demo package's tests -- fits, per segment and per joint, the
/// quintic that matches position, velocity and acceleration at both
/// ends, when every waypoint carries all three. This library's do.
/// Waypoints with velocity but no acceleration get the cubic that
/// matches position and velocity, and waypoints with position alone a
/// straight line, whose velocity steps at every waypoint where the
/// slope changes.
///
/// Certifying the waypoints says nothing about the motion between them,
/// and the quintic can swing past both ends: when the time-optimal
/// profile stops accelerating partway through a segment, the two end
/// accelerations do not describe that segment, and the polynomial
/// forced through them overshoots. On the demo's test queries at 7 kg,
/// 20 ms waypoints that are all inside the torque limits come out more
/// than 40 % over in between. See docs/followup_results.md.

/// Which of the three the controller uses, decided as it decides: from
/// what the waypoints carry. An empty matrix means a field is absent.
enum class Interpolation { kLinear, kCubic, kQuintic };

/// Throws unless every time is a finite number later than the one
/// before. Two waypoints at one instant are a jump, not a motion, and
/// joint_trajectory_controller refuses such a trajectory too. Everything
/// below that takes waypoints holds them to this.
void requireIncreasing(const Eigen::VectorXd &times);

/// Throws when the waypoints carry accelerations without velocities,
/// which the controller does not interpolate, or a field for some
/// waypoints and not others.
Interpolation interpolationFor(const SampledTrajectory &waypoints);
const char *nameOf(Interpolation interpolation);

/// Where to look at the interpolated motion. Both ends of every segment
/// are always looked at.
struct Probing {
  /// Every multiple of this many seconds from the start; zero for none.
  double grid_step = 1e-3;
  /// Also wherever an axis's acceleration peaks inside a segment: the
  /// real roots of that axis's jerk, which for a quintic is quadratic.
  /// A cubic's acceleration is linear and a line's is zero, so for
  /// those the ends already hold the peaks.
  bool acceleration_extrema = true;
};

/// Instants to evaluate the interpolation at, and the segment that
/// interpolates each one. A waypoint shared by two segments appears once
/// for each; the quintic is twice differentiable there, so the two agree
/// up to rounding, but the cost is small and it keeps every segment
/// self-contained.
struct Probes {
  Eigen::VectorXd times;
  Eigen::VectorXi segments;
  int size() const { return static_cast<int>(times.size()); }
};

Probes probesFor(const SampledTrajectory &waypoints, const Probing &probing);

/// The controller's interpolation at the probes. The result's
/// velocities and accelerations are the interpolant's own, so it can go
/// straight into a TorqueChecker. Its times are the probes', which
/// repeat at shared waypoints. For straight lines the acceleration is
/// zero inside each segment; the steps at the waypoints are not in it,
/// and velocitySteps counts them.

SampledTrajectory controllerMotion(const SampledTrajectory &waypoints,
                                   const Probes &probes);

/// How many interior waypoints of a straight-line interpolation have
/// a velocity step on some axis larger than `tolerance`, in rad/s.
/// Zero for the other two, which are continuous in velocity.
int velocitySteps(const SampledTrajectory &waypoints, double tolerance = 1e-9);

/// The first of them, and of the axes that step there the one that steps
/// most.
struct VelocityStep {
  double time = 0.0;
  int axis = 0;
  double step = 0.0;  ///< signed, rad/s
};
std::optional<VelocityStep> firstVelocityStep(
    const SampledTrajectory &waypoints, double tolerance = 1e-9);

/// The same waypoints, slower: times multiplied by `scale`, velocities
/// divided by it, accelerations by its square. The quintic through the
/// stretched waypoints is the old one with time stretched -- a quintic
/// is fixed by its six end values -- so between the waypoints, too,
/// velocity divides by `scale` and acceleration by its square, and
/// torque minus gravity by its square. Nothing is resampled: the
/// waypoints stay where they were on the path, and only their spacing
/// in time grows.
SampledTrajectory stretched(const SampledTrajectory &waypoints, double scale);

/// Slow a trajectory down until the motion a controller would execute
/// from it -- not just its waypoints -- stays inside every arm's torque
/// limits and the velocity limits.
struct ControllerRecheck {
  /// Probing stages, run in order. Each one stretches the trajectory
  /// until its own probes are inside, and the next starts from there.
  ///
  /// The default, every 0.1 ms, was chosen by measurement on the demo's
  /// 60 test queries, five runs, judged every 0.02 ms through the
  /// controller's own code (docs/followup_results.md, section 5):
  ///   * every 0.1 ms: never over, worst 0.9992 of a limit;
  ///   * every 1 ms plus each axis's acceleration peaks: about seven
  ///     times cheaper, but over on up to 2 of 60 at 7 kg, worst
  ///     1.0015 -- an acceleration peak is not quite a torque peak,
  ///     which also depends on velocity and configuration;
  ///   * every 1 ms, then 0.1 ms: never over, a little cheaper, but
  ///     worst 0.99999, because the second stage stretches only when it
  ///     finds something over and so adds no margin.
  /// A 1 ms grid alone is not enough: between its probes the quintic
  /// still peaks over the limit.
  std::vector<Probing> stages{Probing{1e-4, false}};
  /// Per stage. Each pass solves tau(s) = g + (tau - g) / s^2 for the
  /// stretch that would bring the worst torque to its limit, takes the
  /// largest |velocity| / limit as the one speed needs, and applies the
  /// larger; the probes on the grid move when time stretches, so another
  /// pass may be needed.
  int max_iterations = 8;
  /// On top of each solved stretch, as the waypoint recheck does.
  double margin = 1.001;

  struct Result {
    SampledTrajectory trajectory;
    /// The total stretch applied, 1 when nothing was needed.
    double scale = 1.0;
    int passes = 0;
    /// Gravity alone takes an axis past its limit at some probe: no
    /// stretch can help, and the trajectory is left as it was.
    bool limited_by_gravity = false;
    /// One per arm, on the last stage's probes of the final trajectory.
    std::vector<TorqueCertificate> torque;
    /// The largest |velocity| / limit on the same probes, and the first of
    /// them over a limit, if one is.
    double max_velocity_fraction = 0.0;
    std::optional<SpeedViolation> first_over_speed;
    int probes = 0;
    /// Torque and speed both, on those probes.
    bool certified() const {
      if (limited_by_gravity || torque.empty()) return false;
      if (!(max_velocity_fraction <= 1.0)) return false;
      for (const auto &result : torque)
        if (!result.certified) return false;
      return true;
    }
  };

  /// `velocity_limits` is the arm's, or less if less was asked for: a
  /// request at half speed is held to half the limits.
  Result run(const SampledTrajectory &waypoints,
             const std::vector<const RobotModel *> &arms,
             const Eigen::VectorXd &velocity_limits) const;
};

}  // namespace tat

#endif  // TAT_CONTROLLER_INTERPOLATION_HPP
