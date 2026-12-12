#include "tat/trajectory_certifier.hpp"

#include <stdexcept>

#include "tat/path.hpp"
#include "tat/spline.hpp"

namespace tat {

Certificate TrajectoryCertifier::certify(const Request &request) {
  Certificate certificate;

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

  std::vector<const RobotModel *> arms = request.certify_against;
  if (arms.empty() && request.parameterization.torque_model != nullptr)
    arms.push_back(request.parameterization.torque_model);
  if (arms.empty())
    throw std::invalid_argument(
        "no arm to certify against: give certify_against at least one "
        "model, or a torque model in the parameterization -- a trajectory "
        "nothing was checked against must not come back certified");
  for (const RobotModel *arm : arms)
    certificate.torque.push_back(TorqueChecker(*arm).check(timed.trajectory));

  if (request.collision != nullptr)
    certificate.collision = request.collision->checkTrajectory(
        timed.trajectory.times, timed.trajectory.positions,
        request.collision_resolution);
  return certificate;
}

}  // namespace tat
