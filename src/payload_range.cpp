#include "tat/payload_range.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace tat {
namespace {

/// A torque that changes by less than this per kilogram does not depend
/// on the payload, as far as a payload can tell: 1e-6 Nm in a tonne.
/// Rounding alone gives some 1e-14.
constexpr double kNoEffect = 1e-9;

}  // namespace

PayloadRange payloadRange(const ArmWith &arm,
                          const SampledTrajectory &waypoints, double tolerance,
                          const std::vector<SampledTrajectory> &also) {
  if (!std::isfinite(tolerance) || tolerance < 0.0)
    throw std::invalid_argument(
        "a tolerance has to be a finite number, zero or more");
  std::vector<SampledTrajectory> motions;
  motions.push_back(controllerMotion(
      waypoints,
      probesFor(waypoints, ControllerRecheck().stages.back())));
  motions.insert(motions.end(), also.begin(), also.end());

  PayloadRange range;
  // Two loads, because a straight line has two numbers in it. Neither is
  // zero: an empty arm has no payload link, and a point mass has a tensor
  // that does not all scale with its mass.
  const RobotModel one = arm(1.0), two = arm(2.0);
  for (const SampledTrajectory &motion : motions) {
    range.samples += static_cast<int>(motion.times.size());
    const auto speed = firstOverSpeed(motion.times, motion.velocities,
                                      one.limits().velocity, tolerance);
    if (speed && (!range.speed || speed->time < range.speed->time))
      range.speed = speed;
  }
  range.step = firstVelocityStep(waypoints);
  if (range.step || range.speed) {
    range.status = range.step ? PayloadRange::Status::kVelocityStep
                              : PayloadRange::Status::kOverSpeed;
    return range;
  }

  double low = 0.0, high = std::numeric_limits<double>::infinity();
  const Eigen::VectorXd allowed = one.limits().torque * (1.0 + tolerance);
  for (const SampledTrajectory &motion : motions) {
    const Eigen::MatrixXd with_one = TorqueChecker(one).check(motion).torques;
    const Eigen::MatrixXd with_two = TorqueChecker(two).check(motion).torques;
    for (int row = 0; row < with_one.rows(); ++row)
      for (int axis = 0; axis < with_one.cols(); ++axis) {
        const double per_kg = with_two(row, axis) - with_one(row, axis);
        const double empty = with_one(row, axis) - per_kg;
        const PayloadRange::Where here{motion.times(row), axis};
        if (std::abs(per_kg) <= kNoEffect) {
          if (std::abs(empty) > allowed(axis)) {
            range.min_from = range.max_from = std::nullopt;
            return range;  // kNoPayload
          }
          continue;
        }
        const double one_end = (-allowed(axis) - empty) / per_kg;
        const double other_end = (allowed(axis) - empty) / per_kg;
        if (std::min(one_end, other_end) > low) {
          low = std::min(one_end, other_end);
          range.min_from = here;
        }
        if (std::max(one_end, other_end) < high) {
          high = std::max(one_end, other_end);
          range.max_from = here;
        }
      }
  }

  // The verdict has the last word on both ends.
  const auto passes = [&](double mass) {
    const RobotModel loaded = arm(mass);
    const TorqueChecker checker(loaded);
    return std::all_of(motions.begin(), motions.end(),
                       [&](const SampledTrajectory &motion) {
                         return checker.check(motion).max_utilization <=
                                1.0 + tolerance;
                       });
  };
  const auto settle = [&](double end, double inwards) {
    for (double part = 0.0; part <= 1.0000001e-6;
         part = part == 0.0 ? 1e-12 : 10.0 * part) {
      const double mass = end + inwards * part * std::max(end, 1.0);
      if (mass < low || mass > high) break;
      if (passes(mass)) return std::optional<double>(mass);
    }
    return std::optional<double>();
  };
  range.min_from = low > 0.0 ? range.min_from : std::nullopt;
  if (low <= high) {
    const auto least = settle(low, 1.0);
    const auto most =
        std::isfinite(high) ? settle(high, -1.0) : std::optional<double>();
    if (least && (most || !std::isfinite(high)) &&
        (!most || *least <= *most)) {
      range.status = PayloadRange::Status::kRange;
      range.min_kg = *least;
      range.max_kg = most;
      return range;
    }
    // A range narrower than rounding is none. One that is not, and whose
    // ends do not pass, is not a range of payloads on one arm.
    if (high - low > 1e-5 * std::max(high, 1.0))
      throw std::runtime_error(
          "the ends of the payload range do not pass the check they were "
          "worked out from, so torque is not linear in the payload here");
  }
  range.min_from = range.max_from = std::nullopt;
  return range;
}

}  // namespace tat
