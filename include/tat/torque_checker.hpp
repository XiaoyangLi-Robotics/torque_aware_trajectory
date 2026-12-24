#ifndef TAT_TORQUE_CHECKER_HPP
#define TAT_TORQUE_CHECKER_HPP

#include <Eigen/Core>
#include <cmath>
#include <optional>
#include <vector>

#include "tat/robot_model.hpp"
#include "tat/time_rescaler.hpp"

namespace tat {

struct TorqueViolation {
  double time = 0.0;
  int axis = 0;
  double torque = 0.0;       ///< signed, Nm
  double limit = 0.0;        ///< Nm
  double utilization = 0.0;  ///< |torque| / limit
  /// How far past the limit, Nm.
  double excess() const { return std::abs(torque) - limit; }
};

struct TorqueCertificate {
  int samples = 0;
  /// False for an empty trajectory: nothing checked must never read the
  /// same as checked and safe.
  bool certified = false;
  /// The largest |torque| / limit over every sample and every axis.
  /// 1.0 is exactly at the limit.
  double max_utilization = 0.0;
  Eigen::VectorXd peak_torque;       ///< largest |torque| per axis, Nm
  Eigen::VectorXd peak_utilization;  ///< and as a fraction of its limit
  Eigen::MatrixXd torques;           ///< samples x dof, signed, Nm
  /// Every sample and axis over its limit, worst first.
  std::vector<TorqueViolation> violations;

  /// The first moment an axis is over its limit by more than `tolerance`,
  /// a fraction of it: the earliest sample that is, and of the axes over
  /// there the one furthest over. Nothing exactly when max_utilization is
  /// within 1 + tolerance. The arm was inside at the sample before, so
  /// the crossing itself is up to one sample earlier. Throws for a
  /// tolerance below zero.
  std::optional<TorqueViolation> firstOver(double tolerance = 0.0) const;
};

struct SpeedViolation {
  double time = 0.0;
  int axis = 0;
  double velocity = 0.0;     ///< signed, rad/s
  double limit = 0.0;        ///< rad/s
  double utilization = 0.0;  ///< |velocity| / limit
  double excess() const { return std::abs(velocity) - limit; }
};

/// The largest |velocity| / limit there is in it. Nothing in it is over
/// its limit exactly when this is at most 1.
double maxVelocityFraction(const Eigen::MatrixXd &velocities,
                           const Eigen::VectorXd &limits);

/// The same question about speed: the first sample at which an axis turns
/// faster than its limit allows, and by how much.
std::optional<SpeedViolation> firstOverSpeed(const Eigen::VectorXd &times,
                                             const Eigen::MatrixXd &velocities,
                                             const Eigen::VectorXd &limits,
                                             double tolerance = 0.0);

/// Does this trajectory stay inside the arm's actuator limits?
///
/// The torque constraint inside the time parameterization answers that
/// for the arm it was given. This answers it again afterwards, on the
/// sampled trajectory, for any arm: the same motion certified empty and
/// at rated load, which is the question a cell integrator actually has.
///
/// Each sample is judged by itself. Whether one can follow the other in
/// the time between them is not looked at; ControllerRecheck and
/// requireIncreasing are for that. A time, position, velocity,
/// acceleration or torque that is not a finite number throws.
class TorqueChecker {
 public:
  explicit TorqueChecker(const RobotModel &model);

  TorqueCertificate check(const SampledTrajectory &trajectory) const;
  TorqueCertificate check(const Eigen::VectorXd &times,
                          const Eigen::MatrixXd &positions,
                          const Eigen::MatrixXd &velocities,
                          const Eigen::MatrixXd &accelerations) const;

 private:
  const RobotModel &model_;
};

}  // namespace tat

#endif  // TAT_TORQUE_CHECKER_HPP
