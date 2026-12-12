#include "tat/torque_checker.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tat {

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
  const Eigen::VectorXd &limits = model_.limits().torque;
  if ((limits.array() <= 0.0).any())
    throw std::invalid_argument(
        "every torque limit must be strictly positive; a zero or negative "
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
