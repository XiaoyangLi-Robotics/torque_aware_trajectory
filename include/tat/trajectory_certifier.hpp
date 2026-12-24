#ifndef TAT_TRAJECTORY_CERTIFIER_HPP
#define TAT_TRAJECTORY_CERTIFIER_HPP

#include <Eigen/Core>
#include <optional>
#include <string>
#include <vector>

#include "tat/collision_checker.hpp"
#include "tat/controller_interpolation.hpp"
#include "tat/time_parameterizer.hpp"
#include "tat/torque_checker.hpp"

namespace tat {

/// Everything known about one timed trajectory.
struct Certificate {
  bool parameterized = false;
  std::string reason;
  SampledTrajectory trajectory;
  /// What TOPP-RA returned before the rescaling, for comparison with
  /// the final duration.
  /// The duration of the solver's own answer, before rescaling. A
  /// trajectory, not a stopwatch; see TimeParameterizer::Result.
  double duration_before_rescaling = 0.0;
  /// One per arm the trajectory was certified against, in the order
  /// they were requested -- empty and at rated load, typically.
  std::vector<TorqueCertificate> torque;
  /// The velocity limits it was timed for and is held to: the request's,
  /// scaled down if the request said so.
  Eigen::VectorXd velocity_limits;
  /// The largest |velocity| / limit at the waypoints. Between them it is
  /// controller->max_velocity_fraction.
  double max_velocity_fraction = 0.0;
  /// How many times the torque recheck slowed the trajectory further.
  /// Zero means it was off, or had nothing to do.
  int torque_recheck_passes = 0;
  /// The duration before the torque recheck lengthened it. Equal to
  /// trajectory.duration when no pass ran.
  double duration_before_torque_recheck = 0.0;
  /// True when the recheck stopped because no amount of slowing down
  /// would help: gravity alone is over a limit at some configuration
  /// on the path. The trajectory is not certified in that case and the
  /// reason says which axis.
  bool torque_limited_by_gravity = false;
  /// The controller recheck, when it ran: how much it stretched the
  /// trajectory and what it found on its last probes. Its own copy of
  /// the trajectory is left empty; the result is `trajectory` above.
  std::optional<ControllerRecheck::Result> controller;
  /// The duration before the controller recheck lengthened it.
  double duration_before_controller_recheck = 0.0;
  /// Absent when no collision checker was supplied.
  std::optional<CollisionChecker::TrajectoryCheck> collision;

  /// Certified means: it was parameterized, every arm it was checked
  /// against stays inside its actuator limits, no axis turns faster than
  /// `velocity_limits` allows, and the rechecks that ran found the motion
  /// clear -- the controller's, of torque and speed both.
  bool certified() const {
    if (!parameterized || torque.empty()) return false;
    for (const auto &result : torque)
      if (!result.certified) return false;
    if (!(max_velocity_fraction <= 1.0)) return false;
    if (controller && !controller->certified()) return false;
    return !collision.has_value() || collision->feasible;
  }
};

/// The whole job, end to end: take the geometric path a planner
/// produced, time it under the arm's real limits, and say whether the
/// result is safe to run -- empty, loaded, or both.
class TrajectoryCertifier {
 public:
  struct Request {
    /// The planner's path, one row per configuration.
    Eigen::MatrixXd waypoints;
    /// How far apart consecutive waypoints may be after resampling.
    double max_waypoint_spacing = 0.01;
    /// Limits, the arm the torque constraint is built on, the grid and
    /// the sampling period.
    TimeParameterizer::Options parameterization;
    /// The arms to certify the finished trajectory against. Empty means
    /// the one the parameterization used, if any.
    std::vector<const RobotModel *> certify_against;
    /// Optional; built against the same scene the path was planned in.
    const CollisionChecker *collision = nullptr;
    double collision_resolution = 0.02;

    /// Check torque again after the velocity and acceleration
    /// rescaling, and if an axis is over its limit, slow the whole
    /// trajectory down further and check again.
    ///
    /// Off by default, and deliberately so: the Python prototype this
    /// library is aligned against does not do it, and the alignment
    /// tests compare durations to 1e-4. Turning it on changes those
    /// durations -- that is the point of it -- so it is the caller's
    /// decision, and the ROS adapter makes the opposite one.
    ///
    /// Why it is needed at all: TOPP-RA enforces the torque constraint
    /// at its own gridpoints, and the rescaling afterwards stretches
    /// time for velocity and acceleration without looking at torque
    /// again. A sample that lands between two gridpoints can come out
    /// slightly over.
    ///
    /// Why it is not a tolerance: slowing down divides the inertial
    /// and Coriolis terms by the square of the scale and leaves
    /// gravity exactly where it was. So a violation the motion caused
    /// can be driven out, and one gravity caused cannot -- and that
    /// second case stays a failure, however many iterations are
    /// allowed. Confusing the two is how a trajectory that no arm can
    /// hold still in gets certified.
    struct TorqueRecheck {
      bool enabled = false;
      /// Each pass solves for the scale that would bring the worst
      /// sample to its limit and applies it. Resampling moves the
      /// samples, so the answer shifts a little and another pass may
      /// be needed; in practice two or three suffice.
      int max_iterations = 8;
      /// Applied on top of each solved scale, so that a sample landing
      /// exactly on its limit does not fail on a rounding difference.
      double margin = 1.001;
    };
    TorqueRecheck torque_recheck;

    /// Then check the motion a controller would actually execute from
    /// the returned waypoints -- the quintic joint_trajectory_controller
    /// fits between them -- and stretch the whole trajectory until that
    /// is inside every arm's torque limits and the velocity limits the
    /// parameterization was given too. See ControllerRecheck.
    ///
    /// Off by default for the same reason as the torque recheck: the
    /// prototype does not do it, and the alignment tests compare
    /// durations. The ROS adapter turns it on.
    ///
    /// The waypoint recheck above looks only at the waypoints; between
    /// them the interpolated motion can be well over a limit the
    /// waypoints respect, because the time-optimal profile switches
    /// acceleration inside a sample interval.
    struct ControllerRecheckOption {
      bool enabled = false;
      ControllerRecheck recheck;
    };
    ControllerRecheckOption controller_recheck;
  };

  static Certificate certify(const Request &request);
};

}  // namespace tat

#endif  // TAT_TRAJECTORY_CERTIFIER_HPP
