#include "tat/torque_checker.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace tat {
namespace {

/// Every comparison with NaN is false, "over the limit" included, so a
/// sample that is not a number has to be refused before it is judged.
void requireFinite(const Eigen::MatrixXd &values, const char *what) {
  if (values.allFinite()) return;
  for (int row = 0; row < values.rows(); ++row)
    if (!values.row(row).allFinite())
      throw std::invalid_argument(std::string("sample ") +
                                  std::to_string(row + 1) + " has a " + what +
                                  " that is not a finite number");
}

/// With one, "over" would begin below the limit, where no violation is
/// recorded, and "nothing over" would not mean what it says.
void requireTolerance(double tolerance) {
  if (!std::isfinite(tolerance) || tolerance < 0.0)
    throw std::invalid_argument(
        "a tolerance has to be a finite number, zero or more");
}

}  // namespace

std::optional<TorqueViolation> TorqueCertificate::firstOver(
    double tolerance) const {
  requireTolerance(tolerance);
  std::optional<TorqueViolation> first;
  for (const TorqueViolation &violation : violations) {
    if (!(violation.utilization > 1.0 + tolerance)) continue;
    // Worst first, so of several at one time the worst is met first.
    if (!first || violation.time < first->time) first = violation;
  }
  return first;
}

double maxVelocityFraction(const Eigen::MatrixXd &velocities,
                           const Eigen::VectorXd &limits) {
  if (velocities.cols() != limits.size())
    throw std::invalid_argument("a velocity is needed for every axis");
  requireFinite(velocities, "velocity");
  if (!limits.allFinite() || (limits.array() <= 0.0).any())
    throw std::invalid_argument(
        "every velocity limit must be finite and strictly positive");
  double largest = 0.0;
  for (int axis = 0; axis < limits.size(); ++axis)
    for (int row = 0; row < velocities.rows(); ++row)
      largest = std::max(largest,
                         std::abs(velocities(row, axis)) / limits(axis));
  return largest;
}

std::optional<SpeedViolation> firstOverSpeed(const Eigen::VectorXd &times,
                                             const Eigen::MatrixXd &velocities,
                                             const Eigen::VectorXd &limits,
                                             double tolerance) {
  requireTolerance(tolerance);
  if (velocities.rows() != times.size() || velocities.cols() != limits.size())
    throw std::invalid_argument(
        "a velocity is needed for every time and every axis");
  requireFinite(times, "time");
  requireFinite(velocities, "velocity");
  if (!limits.allFinite() || (limits.array() <= 0.0).any())
    throw std::invalid_argument(
        "every velocity limit must be finite and strictly positive");
  std::optional<SpeedViolation> first;
  for (int row = 0; row < times.size(); ++row)
    for (int axis = 0; axis < limits.size(); ++axis) {
      const double utilization = std::abs(velocities(row, axis)) / limits(axis);
      if (!(utilization > 1.0 + tolerance)) continue;
      if (!first || times(row) < first->time ||
          (times(row) == first->time && utilization > first->utilization))
        first = SpeedViolation{times(row), axis, velocities(row, axis),
                               limits(axis), utilization};
    }
  return first;
}

TorqueChecker::TorqueChecker(const RobotModel &model) : model_(model) {}

TorqueCertificate TorqueChecker::check(
    const SampledTrajectory &trajectory) const {
  return check(trajectory.times, trajectory.positions, trajectory.velocities,
               trajectory.accelerations);
}

TorqueCertificate TorqueChecker::check(
    const Eigen::VectorXd &times, const Eigen::MatrixXd &positions,
    const Eigen::MatrixXd &velocities,
    const Eigen::MatrixXd &accelerations) const {
  const int dof = model_.dof();
  if (positions.rows() != times.size() || velocities.rows() != times.size() ||
      accelerations.rows() != times.size())
    throw std::invalid_argument(
        "times, positions, velocities and accelerations must have the same "
        "number of samples");
  if (positions.cols() != dof || velocities.cols() != dof ||
      accelerations.cols() != dof)
    throw std::invalid_argument("every sample needs one entry per joint");
  requireFinite(times, "time");
  requireFinite(positions, "position");
  requireFinite(velocities, "velocity");
  requireFinite(accelerations, "acceleration");
  const Eigen::VectorXd &limits = model_.limits().torque;
  if (!limits.allFinite() || (limits.array() <= 0.0).any())
    throw std::invalid_argument(
        "every torque limit must be finite and strictly positive; any other "
        "one turns utilization into nonsense rather than a check");

  TorqueCertificate certificate;
  certificate.samples = static_cast<int>(times.size());
  certificate.torques.resize(times.size(), dof);
  certificate.peak_torque = Eigen::VectorXd::Zero(dof);
  for (int row = 0; row < times.size(); ++row) {
    const Eigen::VectorXd tau = model_.inverseDynamics(
        positions.row(row).transpose(), velocities.row(row).transpose(),
        accelerations.row(row).transpose());
    certificate.torques.row(row) = tau.transpose();
    for (int axis = 0; axis < dof; ++axis) {
      const double magnitude = std::abs(tau(axis));
      certificate.peak_torque(axis) =
          std::max(certificate.peak_torque(axis), magnitude);
      const double utilization = magnitude / limits(axis);
      certificate.max_utilization =
          std::max(certificate.max_utilization, utilization);
      if (utilization > 1.0)
        certificate.violations.push_back(
            {times(row), axis, tau(axis), limits(axis), utilization});
    }
  }
  certificate.peak_utilization = certificate.peak_torque.cwiseQuotient(limits);
  std::sort(certificate.violations.begin(), certificate.violations.end(),
            [](const TorqueViolation &left, const TorqueViolation &right) {
              return left.utilization > right.utilization;
            });
  certificate.certified =
      certificate.samples > 0 && certificate.max_utilization <= 1.0;
  return certificate;
}

}  // namespace tat
