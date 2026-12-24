#include "tat/trajectory_certifier.hpp"

#include <cmath>
#include <stdexcept>

#include "tat/path.hpp"
#include "tat/spline.hpp"

namespace tat {
namespace {

/// The torque each axis needs to hold this path still: the same
/// configurations at zero velocity and zero acceleration.
///
/// This is the part of the torque that slowing down cannot touch. It is
/// what separates "going too fast" from "too heavy to hold", and the
/// two must not be answered the same way.
Eigen::MatrixXd gravityTorques(const RobotModel &arm,
                               const Eigen::VectorXd &times,
                               const Eigen::MatrixXd &positions) {
  const Eigen::MatrixXd still =
      Eigen::MatrixXd::Zero(positions.rows(), positions.cols());
  return TorqueChecker(arm).check(times, positions, still, still).torques;
}

/// The smallest time scale that would bring every axis inside its
/// limit, given the torque at the current scale and the torque at
/// rest.
///
/// Under a time scale s the path does not move, so gravity g does not
/// move either, while everything else -- inertia and the Coriolis
/// terms, both quadratic in the time derivative -- divides by s
/// squared. So tau(s) = g + (tau - g) / s^2, and the s that puts a
/// sample exactly on its limit follows directly.
///
/// Returns 1.0 when nothing is over its limit. Returns nothing when an
/// axis is over its limit with the arm standing still, because then no
/// s exists.
std::optional<double> scaleThatWouldFit(const Eigen::MatrixXd &torque,
                                        const Eigen::MatrixXd &gravity,
                                        const Eigen::VectorXd &limits) {
  double needed = 1.0;
  for (int row = 0; row < torque.rows(); ++row) {
    for (int axis = 0; axis < torque.cols(); ++axis) {
      const double limit = limits(axis);
      if (std::abs(torque(row, axis)) <= limit) continue;
      const double rest = gravity(row, axis);
      if (std::abs(rest) >= limit) return std::nullopt;
      const double moving = torque(row, axis) - rest;
      // moving / s^2 must land inside [-limit - rest, limit - rest],
      // and both ends of that interval have the right sign because
      // |rest| < limit.
      const double room = moving > 0.0 ? limit - rest : limit + rest;
      needed = std::max(needed, std::sqrt(std::abs(moving) / room));
    }
  }
  return needed;
}

}  // namespace

Certificate TrajectoryCertifier::certify(const Request &request) {
  Certificate certificate;

  // Before anything looks at them. A NaN waypoint is no distance from its
  // neighbour as far as a comparison can tell, so it would be dropped as
  // a repeat and the rest certified; a NaN limit is one never exceeded.
  const TimeParameterizer::Options &options = request.parameterization;
  if (!request.waypoints.allFinite())
    throw std::invalid_argument(
        "the path has a position that is not a finite number");
  if (!std::isfinite(request.max_waypoint_spacing) ||
      !std::isfinite(options.sample_period) ||
      !options.velocity_limits.allFinite() ||
      (options.acceleration_limits && !options.acceleration_limits->allFinite()))
    throw std::invalid_argument(
        "the waypoint spacing, the sample period and the velocity and "
        "acceleration limits have to be finite numbers");

  // The path, prepared the way the parameterization needs it: no
  // repeated waypoints, no segment longer than the spacing, and chord
  // length as the parameter.
  const Eigen::MatrixXd dense =
      densify(removeDuplicateWaypoints(request.waypoints),
              request.max_waypoint_spacing);
  const CubicPath path =
      CubicPath::notAKnotThrough(normalizedChordLength(dense), dense);

  const auto timed = TimeParameterizer::run(path, request.parameterization);
  certificate.reason = timed.reason;
  certificate.duration_before_rescaling = timed.duration_before_rescaling;
  if (!timed.success) return certificate;
  certificate.parameterized = true;
  certificate.trajectory = timed.trajectory;
  certificate.velocity_limits = options.velocity_limits;
  certificate.duration_before_torque_recheck = timed.trajectory.duration;

  std::vector<const RobotModel *> arms = request.certify_against;
  if (arms.empty() && request.parameterization.torque_model != nullptr)
    arms.push_back(request.parameterization.torque_model);
  if (arms.empty())
    throw std::invalid_argument(
        "no arm to certify against: give certify_against at least one "
        "model, or a torque model in the parameterization -- a trajectory "
        "nothing was checked against must not come back certified");

  const auto checkAll = [&arms](const SampledTrajectory &trajectory) {
    std::vector<TorqueCertificate> results;
    results.reserve(arms.size());
    for (const RobotModel *arm : arms)
      results.push_back(TorqueChecker(*arm).check(trajectory));
    return results;
  };
  const auto allCertified = [](const std::vector<TorqueCertificate> &results) {
    for (const auto &result : results)
      if (!result.certified) return false;
    return true;
  };

  certificate.torque = checkAll(certificate.trajectory);

  if (request.torque_recheck.enabled && !allCertified(certificate.torque)) {
    if (request.torque_recheck.max_iterations < 1)
      throw std::invalid_argument(
          "the torque recheck needs at least one iteration");
    double scale = certificate.trajectory.time_scale;
    for (int pass = 1; pass <= request.torque_recheck.max_iterations; ++pass) {
      // Solve each arm separately and take the slowest answer: the
      // trajectory has to suit all of them, and an arm carrying a
      // payload needs more time than the same arm empty.
      double wanted = 1.0;
      bool hopeless = false;
      for (std::size_t index = 0; index < arms.size(); ++index) {
        const Eigen::MatrixXd gravity =
            gravityTorques(*arms[index], certificate.trajectory.times,
                           certificate.trajectory.positions);
        const auto solved = scaleThatWouldFit(certificate.torque[index].torques,
                                              gravity,
                                              arms[index]->limits().torque);
        if (!solved) {
          hopeless = true;
          break;
        }
        wanted = std::max(wanted, *solved);
      }
      if (hopeless) {
        certificate.torque_limited_by_gravity = true;
        certificate.reason =
            "gravity alone takes an axis past its torque limit somewhere on "
            "this path, so no amount of slowing down would make it "
            "certifiable";
        break;
      }
      // Already inside, and not because of anything this loop did.
      if (wanted <= 1.0) break;

      scale *= wanted * request.torque_recheck.margin;
      certificate.trajectory =
          sampleAtScale(timed.sampler, timed.duration_before_rescaling, scale,
                        request.parameterization.sample_period);
      certificate.torque = checkAll(certificate.trajectory);
      certificate.torque_recheck_passes = pass;
      if (allCertified(certificate.torque)) break;
    }
  }

  certificate.duration_before_controller_recheck = certificate.trajectory.duration;
  if (request.controller_recheck.enabled && !certificate.torque_limited_by_gravity) {
    ControllerRecheck::Result result =
        request.controller_recheck.recheck.run(
            certificate.trajectory, arms, options.velocity_limits);
    if (result.limited_by_gravity) {
      certificate.torque_limited_by_gravity = true;
      certificate.reason =
          "gravity alone takes an axis past its torque limit somewhere "
          "between the waypoints, so no amount of slowing down would make "
          "the controller's motion certifiable";
    } else if (result.scale > 1.0) {
      certificate.trajectory = std::move(result.trajectory);
      certificate.torque = checkAll(certificate.trajectory);
    }
    result.trajectory = SampledTrajectory{};
    certificate.controller = std::move(result);
  }

  certificate.max_velocity_fraction = maxVelocityFraction(
      certificate.trajectory.velocities, options.velocity_limits);

  if (request.collision != nullptr)
    certificate.collision = request.collision->checkTrajectory(
        certificate.trajectory.times, certificate.trajectory.positions,
        request.collision_resolution);
  return certificate;
}

}  // namespace tat
