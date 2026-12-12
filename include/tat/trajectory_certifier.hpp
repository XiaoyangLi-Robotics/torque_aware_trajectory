#ifndef TAT_TRAJECTORY_CERTIFIER_HPP
#define TAT_TRAJECTORY_CERTIFIER_HPP

#include <Eigen/Core>
#include <optional>
#include <string>
#include <vector>

#include "tat/collision_checker.hpp"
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
  /// Absent when no collision checker was supplied.
  std::optional<CollisionChecker::TrajectoryCheck> collision;

  /// Certified means: it was parameterized, every arm it was checked
  /// against stays inside its actuator limits, and the recheck, if one
  /// ran, found the motion clear.
  bool certified() const {
    if (!parameterized || torque.empty()) return false;
    for (const auto &result : torque)
      if (!result.certified) return false;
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
  };

  static Certificate certify(const Request &request);
};

}  // namespace tat

#endif  // TAT_TRAJECTORY_CERTIFIER_HPP
