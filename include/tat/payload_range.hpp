#ifndef TAT_PAYLOAD_RANGE_HPP
#define TAT_PAYLOAD_RANGE_HPP

#include <functional>
#include <optional>
#include <vector>

#include "tat/controller_interpolation.hpp"
#include "tat/robot_model.hpp"
#include "tat/time_rescaler.hpp"
#include "tat/torque_checker.hpp"

namespace tat {

/// Which payloads an arm can carry through a trajectory whose timing is
/// fixed.
///
/// At any one instant every torque is linear in the payload's mass, so the
/// masses that keep an axis inside its limit there are an interval, and
/// the masses that do so everywhere are one too. It need not start at
/// zero: a load can balance an arm that is over its limit without it.
struct PayloadRange {
  enum class Status {
    /// min_kg to max_kg, both included, and nothing outside by more than
    /// 1e-6 of the end it is outside of.
    kRange,
    /// Some torque is over its limit whatever the payload weighs.
    kNoPayload,
    /// An axis turns too fast. No payload changes that, so torque was not
    /// looked at and there is no range: this is not kNoPayload.
    kOverSpeed,
    /// The velocity steps at a waypoint, positions being all it carries.
    kVelocityStep,
  };
  Status status = Status::kNoPayload;
  double min_kg = 0.0;
  /// Unset when there is no upper bound: no torque depends on the payload
  /// by more than 1e-9 Nm per kilogram, as in an arm standing straight up
  /// under its load.
  std::optional<double> max_kg;

  /// Where the bound comes from. Unset for a bound no torque sets.
  struct Where {
    double time = 0.0;
    int axis = 0;
  };
  std::optional<Where> min_from, max_from;
  /// What is too fast, or steps, in those two cases.
  std::optional<SpeedViolation> speed;
  std::optional<VelocityStep> step;
  int samples = 0;

  bool contains(double payload_kg) const {
    return status == Status::kRange && payload_kg >= min_kg &&
           (!max_kg || payload_kg <= *max_kg);
  }
};

/// The arm carrying this many kilograms, of a load whose centre of mass
/// and inertia per kilogram do not depend on how many.
using ArmWith = std::function<RobotModel(double payload_kg)>;

/// The range for the motion a controller executes from these waypoints,
/// sampled as the controller recheck samples it, every 0.1 ms. `also` is
/// for further samples that have to hold, such as the waypoints with
/// velocities and accelerations they do not carry themselves.
///
/// `tolerance` is the verdict's: a fraction of each limit, zero or more,
/// for torque and for speed. Both ends of the range are put to
/// TorqueChecker before they are returned, and moved inwards, by at most
/// 1e-6 of themselves, if rounding has left them outside.
PayloadRange payloadRange(const ArmWith &arm,
                          const SampledTrajectory &waypoints,
                          double tolerance = 0.0,
                          const std::vector<SampledTrajectory> &also = {});

}  // namespace tat

#endif  // TAT_PAYLOAD_RANGE_HPP
