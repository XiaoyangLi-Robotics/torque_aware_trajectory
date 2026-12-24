#include "torque_aware_trajectory_ros/certification.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/parameter.hpp>
#include <tat/path.hpp>
#include <tat/spline.hpp>
#include <tat/time_parameterizer.hpp>
#include <tat/torque_checker.hpp>

namespace torque_aware_trajectory_ros {
namespace {

/// Declare a parameter unless somebody already has. MoveIt declares
/// robot_description on the nodes this adapter is loaded into, and
/// declaring it twice throws.
template <typename T>
T parameterOr(const rclcpp::Node::SharedPtr &node, const std::string &name,
              const T &fallback) {
  if (!node->has_parameter(name)) node->declare_parameter<T>(name, fallback);
  return node->get_parameter(name).get_value<T>();
}

/// Declare a number that has no default. Throws if nobody set it.
double required(const rclcpp::Node::SharedPtr &node, const std::string &name,
                const std::string &why) {
  if (!node->has_parameter(name))
    node->declare_parameter(name, rclcpp::ParameterType::PARAMETER_DOUBLE);
  rclcpp::Parameter value;
  if (!node->get_parameter(name, value) ||
      value.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET)
    throw std::runtime_error("no " + name + ": " + why);
  return value.get_value<double>();
}

Eigen::VectorXd toVector(const std::vector<double> &values) {
  Eigen::VectorXd vector(static_cast<int>(values.size()));
  for (std::size_t index = 0; index < values.size(); ++index)
    vector(static_cast<int>(index)) = values[index];
  return vector;
}

/// NaN passes every "is it too small" test below, and an infinite
/// tolerance passes every trajectory.
void requireFinite(double value, const std::string &name) {
  if (!std::isfinite(value))
    throw std::runtime_error(name + " has to be a finite number");
}

std::string joined(const std::vector<std::string> &names) {
  std::string text;
  for (const auto &name : names) text += (text.empty() ? "" : ", ") + name;
  return text;
}

}  // namespace

Certification::Parameters Certification::Parameters::declare(
    const rclcpp::Node::SharedPtr &node, const std::string &prefix) {
  const std::string scope = prefix.empty() ? "" : prefix + ".";
  Parameters parameters;

  // The description is shared with the rest of the system, so it is
  // read from the global name first; a scoped one overrides it, which
  // is useful for a node that certifies an arm it is not driving.
  parameters.robot_description =
      parameterOr<std::string>(node, scope + "robot_description", "");
  if (parameters.robot_description.empty())
    parameters.robot_description =
        parameterOr<std::string>(node, "robot_description", "");
  if (parameters.robot_description.empty())
    throw std::runtime_error(
        "no robot_description: there is nothing to compute torque for. "
        "Pass the URDF as the robot_description parameter, as the rest of "
        "a MoveIt system does.");

  parameters.limits_yaml =
      parameterOr<std::string>(node, scope + "limits_yaml", "");
  parameters.inertia_yaml =
      parameterOr<std::string>(node, scope + "inertia_yaml", "");
  parameters.end_effector_link =
      parameterOr<std::string>(node, scope + "end_effector_link", "");
  parameters.limits_joint_names = parameterOr<std::vector<std::string>>(
      node, scope + "limits_joint_names", {});
  parameters.limits_source =
      parameterOr<std::string>(node, scope + "limits_source", "");
  parameters.torque_limits_nm = toVector(parameterOr<std::vector<double>>(
      node, scope + "torque_limits_nm", {}));
  parameters.velocity_limits_rad_s = toVector(parameterOr<std::vector<double>>(
      node, scope + "velocity_limits_rad_s", {}));
  parameters.acceleration_limit_rad_s2 = parameterOr<double>(
      node, scope + "acceleration_limit_rad_s2", 0.0);
  const auto offset = parameterOr<std::vector<double>>(
      node, scope + "payload_offset_m", {});
  if (!offset.empty()) {
    if (offset.size() != 3)
      throw std::runtime_error("payload_offset_m needs three numbers");
    parameters.payload_offset_m =
        Eigen::Vector3d(offset[0], offset[1], offset[2]);
  }
  const auto inertia = parameterOr<std::vector<double>>(
      node, scope + "payload_inertia_per_kg_m2",
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  if (inertia.size() != 6)
    throw std::runtime_error(
        "payload_inertia_per_kg_m2 needs six numbers: ixx, iyy, izz, ixy, "
        "ixz, iyz");
  parameters.payload_inertia_per_kg_m2 << inertia[0], inertia[3], inertia[4],
      inertia[3], inertia[1], inertia[5],  //
      inertia[4], inertia[5], inertia[2];
  parameters.sample_period_s =
      parameterOr<double>(node, scope + "sample_period_s", 0.02);
  parameters.max_waypoint_spacing_rad =
      parameterOr<double>(node, scope + "max_waypoint_spacing_rad", 0.01);
  parameters.tolerance = parameterOr<double>(node, scope + "tolerance", 0.0);
  parameters.torque_recheck =
      parameterOr<bool>(node, scope + "torque_recheck", true);
  parameters.torque_recheck_max_iterations = static_cast<int>(
      parameterOr<long>(node, scope + "torque_recheck_max_iterations", 8L));
  parameters.controller_recheck =
      parameterOr<bool>(node, scope + "controller_recheck", true);
  parameters.controller_recheck_max_iterations = static_cast<int>(
      parameterOr<long>(node, scope + "controller_recheck_max_iterations", 8L));

  if (parameters.limits_yaml.empty() &&
      (parameters.torque_limits_nm.size() == 0 ||
       parameters.velocity_limits_rad_s.size() == 0))
    throw std::runtime_error(
        "no limits: give either limits_yaml, or limits_joint_names, "
        "limits_source, torque_limits_nm and velocity_limits_rad_s. The "
        "URDF's own effort limits are not used -- on the bundled arm they "
        "are a 300 Nm placeholder on every axis, which would certify "
        "almost anything.");
  if (!parameters.limits_yaml.empty() &&
      (!parameters.limits_joint_names.empty() ||
       !parameters.limits_source.empty() ||
       parameters.torque_limits_nm.size() != 0 ||
       parameters.velocity_limits_rad_s.size() != 0))
    throw std::runtime_error(
        "limits are given twice, as limits_yaml (" + parameters.limits_yaml +
        ") and as parameters; give one of the two");
  if (parameters.limits_yaml.empty() && parameters.limits_joint_names.empty())
    throw std::runtime_error(
        "torque_limits_nm and velocity_limits_rad_s are given without "
        "limits_joint_names, so there is no telling whose limits they are: "
        "name the joints, in the order of the numbers, or give limits_yaml");
  if (parameters.inertia_yaml.empty())
    throw std::runtime_error(
        "no inertia source: give inertia_yaml, either a file of per-link "
        "inertias or the word urdf for the ones in robot_description");
  parameters.payload_kg = required(
      node, scope + "payload_kg",
      "say what the arm carries, in kilograms, with 0.0 for nothing");
  requireFinite(parameters.acceleration_limit_rad_s2,
                "acceleration_limit_rad_s2");
  requireFinite(parameters.payload_kg, "payload_kg");
  for (const double value : offset) requireFinite(value, "payload_offset_m");
  requireFinite(parameters.sample_period_s, "sample_period_s");
  requireFinite(parameters.max_waypoint_spacing_rad,
                "max_waypoint_spacing_rad");
  requireFinite(parameters.tolerance, "tolerance");
  if (parameters.sample_period_s <= 0.0)
    throw std::runtime_error("sample_period_s must be positive");
  if (parameters.max_waypoint_spacing_rad <= 0.0)
    throw std::runtime_error("max_waypoint_spacing_rad must be positive");
  if (parameters.tolerance < 0.0)
    throw std::runtime_error(
        "a negative tolerance is not a stricter limit, it is a mistake; "
        "lower the limits instead");
  if (parameters.torque_recheck &&
      parameters.torque_recheck_max_iterations < 1)
    throw std::runtime_error(
        "torque_recheck_max_iterations must be at least 1 when the recheck "
        "is on; set torque_recheck to false to turn it off instead");
  if (parameters.controller_recheck &&
      parameters.controller_recheck_max_iterations < 1)
    throw std::runtime_error(
        "controller_recheck_max_iterations must be at least 1 when the "
        "controller recheck is on; set controller_recheck to false to turn "
        "it off instead");
  return parameters;
}

Certification::Certification(Parameters parameters)
    : parameters_(std::move(parameters)),
      limits_(parameters_.limits_yaml.empty()
                  ? tat::Limits::checked(parameters_.limits_joint_names,
                                         parameters_.velocity_limits_rad_s,
                                         parameters_.torque_limits_nm,
                                         parameters_.limits_source)
                  : tat::Limits::fromYaml(parameters_.limits_yaml)) {
  setPayload(parameters_.payload_kg);
  const tat::RobotModel &arm = modelFor(payload_kg_);
  joint_names_ = arm.jointNames();
  // The model has matched them to its joints; from here on they are in
  // its order, which is the order everything in this class works in.
  limits_ = arm.limits();
}

std::string Certification::describe() const {
  std::ostringstream text;
  text << "limits from: " << limits_.source << "; inertias from: "
       << (parameters_.inertia_yaml == Parameters::kUrdfInertia
               ? std::string("the URDF")
               : parameters_.inertia_yaml)
       << "; ";
  if (parameters_.end_effector_link.empty() || !parameters_.payload_offset_m) {
    text << "no "
         << (parameters_.end_effector_link.empty() ? "end_effector_link"
                                                   : "payload_offset_m")
         << ", so no payload";
    return text.str();
  }
  const Eigen::Vector3d &offset = *parameters_.payload_offset_m;
  text << "payload on link " << parameters_.end_effector_link
       << " with its centre of mass at (" << offset.x() << ", " << offset.y()
       << ", " << offset.z() << ") m";
  const Eigen::Matrix3d &inertia = parameters_.payload_inertia_per_kg_m2;
  if (inertia.isZero(0.0))
    text << ", as a point mass";
  else
    text << " and an inertia per kg of (" << inertia(0, 0) << ", "
         << inertia(1, 1) << ", " << inertia(2, 2) << ", " << inertia(0, 1)
         << ", " << inertia(0, 2) << ", " << inertia(1, 2) << ") m^2";
  return text.str();
}

double Certification::payloadOrDefault(double requested) const {
  if (!std::isfinite(requested))
    throw std::invalid_argument("a payload has to be a finite mass");
  return requested < 0.0 ? payload() : requested;
}

double Certification::payload() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return payload_kg_;
}

void Certification::requirePayload(double payload_kg) const {
  if (!std::isfinite(payload_kg))
    throw std::invalid_argument("a payload has to be a finite mass");
  if (payload_kg < 0.0)
    throw std::invalid_argument("a payload cannot have negative mass");
  if (payload_kg > 0.0 && parameters_.end_effector_link.empty())
    throw std::invalid_argument(
        "a payload needs end_effector_link, the link it is fixed to");
  if (payload_kg > 0.0 && !parameters_.payload_offset_m)
    throw std::invalid_argument(
        "a payload needs payload_offset_m, its centre of mass in the frame "
        "of end_effector_link. It is read when the node starts");
}

void Certification::setPayload(double payload_kg) {
  requirePayload(payload_kg);
  const std::lock_guard<std::mutex> lock(mutex_);
  payload_kg_ = payload_kg;
}

rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
Certification::followPayloadParameter(const rclcpp::Node::SharedPtr &node,
                                      const std::string &prefix) {
  const std::string scope = prefix.empty() ? "" : prefix + ".";
  const std::string name = scope + "payload_kg";
  const std::vector<std::string> fixed = {
      scope + "payload_offset_m", scope + "payload_inertia_per_kg_m2",
      scope + "end_effector_link"};
  return node->add_on_set_parameters_callback(
      [this, name, fixed](const std::vector<rclcpp::Parameter> &parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const rclcpp::Parameter &parameter : parameters) {
          if (std::find(fixed.begin(), fixed.end(), parameter.get_name()) !=
              fixed.end()) {
            result.successful = false;
            result.reason = parameter.get_name() +
                            " is read when the node starts; restart it with "
                            "the new value";
            break;
          }
          if (parameter.get_name() != name) continue;
          if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
            result.successful = false;
            result.reason = "payload_kg has to be a double, in kilograms";
            break;
          }
          try {
            // The callback runs before the parameter is stored, so
            // throwing here is how the new value is refused -- and the
            // old payload stays in force, which is the safe direction:
            // a rejected change must never leave the arm certified
            // against a load nobody asked for.
            setPayload(parameter.as_double());
          } catch (const std::exception &error) {
            result.successful = false;
            result.reason = error.what();
            break;
          }
        }
        return result;
      });
}

tat::RobotModel Certification::build(double payload_kg) const {
  requirePayload(payload_kg);
  return tat::RobotModel::fromXml(
      parameters_.robot_description, limits_,
      {payload_kg, parameters_.end_effector_link,
       // Only an empty arm gets here without one.
       parameters_.payload_offset_m.value_or(Eigen::Vector3d::Zero()),
       parameters_.payload_inertia_per_kg_m2},
      parameters_.inertia_yaml == Parameters::kUrdfInertia
          ? std::string()
          : parameters_.inertia_yaml);
}

const tat::RobotModel &Certification::modelFor(double payload_kg) const {
  // Checked here as well as in the model: NaN has no place in the order
  // the models are kept in.
  requirePayload(payload_kg);
  const std::lock_guard<std::mutex> lock(mutex_);
  const auto found = models_.find(payload_kg);
  if (found != models_.end()) return *found->second;
  auto model = std::make_unique<tat::RobotModel>(build(payload_kg));
  const tat::RobotModel &reference = *model;
  models_.emplace(payload_kg, std::move(model));
  return reference;
}

Eigen::MatrixXd Certification::reorder(const std::vector<std::string> &names,
                                      const Eigen::MatrixXd &values) const {
  if (values.cols() != static_cast<int>(names.size()))
    throw std::invalid_argument(
        "one column per named joint is required, got " +
        std::to_string(values.cols()) + " columns for " +
        std::to_string(names.size()) + " names");
  for (std::size_t given = 0; given < names.size(); ++given) {
    if (std::find(joint_names_.begin(), joint_names_.end(), names[given]) ==
        joint_names_.end())
      throw std::invalid_argument(
          "the arm has no joint " + names[given] + "; its joints are " +
          joined(joint_names_) +
          ". Leaving it out would judge a different motion from the one "
          "given.");
    if (std::find(names.begin(), names.begin() + static_cast<long>(given),
                  names[given]) != names.begin() + static_cast<long>(given))
      throw std::invalid_argument("the joint " + names[given] +
                                  " is given twice");
  }
  Eigen::MatrixXd reordered(values.rows(),
                            static_cast<int>(joint_names_.size()));
  for (std::size_t axis = 0; axis < joint_names_.size(); ++axis) {
    const auto found =
        std::find(names.begin(), names.end(), joint_names_[axis]);
    if (found == names.end())
      throw std::invalid_argument(
          "the arm's joint " + joint_names_[axis] +
          " is not among the joints given (" + joined(names) +
          "). Every movable joint has to be there: a torque computed from "
          "a partial configuration is not the robot's torque.");
    reordered.col(static_cast<int>(axis)) =
        values.col(static_cast<int>(std::distance(names.begin(), found)));
  }
  return reordered;
}

Scaling Scaling::clamped(
    double velocity, double acceleration, std::string *complaint) {
  const auto fix = [complaint](double value, const char *what) {
    if (value > 0.0 && value <= 1.0) return value;
    if (complaint != nullptr) {
      if (!complaint->empty()) *complaint += "; ";
      *complaint += std::string(what) + " scaling factor " +
                    std::to_string(value) + " is outside (0, 1], using 1.0";
    }
    return 1.0;
  };
  Scaling scaling;
  scaling.velocity = fix(velocity, "velocity");
  scaling.acceleration = fix(acceleration, "acceleration");
  return scaling;
}

tat::Certificate Certification::fromPath(const Eigen::MatrixXd &waypoints,
                                         double payload_kg,
                                         const Scaling &scaling) const {
  if (!(scaling.velocity > 0.0) || !(scaling.acceleration > 0.0))
    throw std::invalid_argument(
        "scaling factors must be positive; use Scaling::clamped to turn a "
        "request's own values into usable ones");
  tat::TrajectoryCertifier::Request request;
  request.waypoints = waypoints;
  request.max_waypoint_spacing = parameters_.max_waypoint_spacing_rad;
  request.parameterization.velocity_limits =
      limits_.velocity * scaling.velocity;
  if (parameters_.acceleration_limit_rad_s2 > 0.0)
    request.parameterization.acceleration_limits = Eigen::VectorXd::Constant(
        waypoints.cols(),
        parameters_.acceleration_limit_rad_s2 * scaling.acceleration);
  request.parameterization.torque_model = &modelFor(payload_kg);
  request.parameterization.sample_period = parameters_.sample_period_s;
  request.torque_recheck.enabled = parameters_.torque_recheck;
  request.torque_recheck.max_iterations =
      parameters_.torque_recheck_max_iterations;
  request.controller_recheck.enabled = parameters_.controller_recheck;
  request.controller_recheck.recheck.max_iterations =
      parameters_.controller_recheck_max_iterations;
  return tat::TrajectoryCertifier::certify(request);
}

tat::TorqueCertificate Certification::asGiven(
    const Eigen::VectorXd &times, const Eigen::MatrixXd &positions,
    const Eigen::MatrixXd &velocities, const Eigen::MatrixXd &accelerations,
    double payload_kg) const {
  tat::SampledTrajectory trajectory;
  trajectory.times = times;
  trajectory.duration = times.size() > 0 ? times(times.size() - 1) : 0.0;
  trajectory.positions = positions;
  trajectory.velocities = velocities;
  trajectory.accelerations = accelerations;
  return tat::TorqueChecker(modelFor(payload_kg)).check(trajectory);
}

namespace {
Certification::Violation torqueViolation(const tat::TorqueViolation &over,
                                         const std::string &joint) {
  return {"torque", over.time, joint, over.torque, over.limit, over.excess()};
}
Certification::Violation speedViolation(const tat::SpeedViolation &over,
                                        const std::string &joint) {
  return {"speed", over.time, joint, over.velocity, over.limit, over.excess()};
}
}  // namespace

std::string Certification::Violation::describe() const {
  std::ostringstream text;
  text << std::fixed << std::setprecision(4) << "over at " << time << " s: "
       << joint;
  if (kind == "velocity_step") {
    text << "'s velocity jumps by " << value << " rad/s";
    return text.str();
  }
  const char *unit = kind == "torque" ? " Nm" : " rad/s";
  text << (kind == "torque" ? " needs " : " turns at ") << value << unit
       << " of " << limit << unit << ", " << excess << unit << " over";
  return text.str();
}

Certification::Violations Certification::earliest(const Violations &one,
                                                  const Violations &other) {
  Violations all = one;
  for (const Violation &violation : other) {
    const auto same =
        std::find_if(all.begin(), all.end(), [&](const Violation &known) {
          return known.kind == violation.kind;
        });
    if (same == all.end())
      all.push_back(violation);
    else if (violation.time < same->time)
      *same = violation;
  }
  std::stable_sort(all.begin(), all.end(),
                   [](const Violation &left, const Violation &right) {
                     return left.time < right.time;
                   });
  return all;
}

Certification::Violations Certification::firstViolations(
    const tat::TorqueCertificate &torque, const Eigen::VectorXd &times,
    const Eigen::MatrixXd &velocities) const {
  Violations torques, speeds;
  if (const auto over = torque.firstOver(parameters_.tolerance))
    torques.push_back(torqueViolation(
        *over, joint_names_[static_cast<std::size_t>(over->axis)]));
  if (const auto over = tat::firstOverSpeed(times, velocities, limits_.velocity,
                                            parameters_.tolerance))
    speeds.push_back(speedViolation(
        *over, joint_names_[static_cast<std::size_t>(over->axis)]));
  return earliest(torques, speeds);
}

Certification::Violations Certification::firstViolations(
    const tat::Certificate &retimed) const {
  Violations found;
  const auto addSpeed = [&](const std::optional<tat::SpeedViolation> &over) {
    if (over)
      found = earliest(
          found,
          {speedViolation(*over,
                          joint_names_[static_cast<std::size_t>(over->axis)])});
  };
  const auto add = [&](const std::vector<tat::TorqueCertificate> &checked) {
    for (const auto &torque : checked)
      if (const auto over = torque.firstOver())
        found = earliest(
            found, {torqueViolation(
                       *over,
                       joint_names_[static_cast<std::size_t>(over->axis)])});
  };
  add(retimed.torque);
  addSpeed(tat::firstOverSpeed(retimed.trajectory.times,
                               retimed.trajectory.velocities,
                               retimed.velocity_limits));
  if (retimed.controller) {
    add(retimed.controller->torque);
    addSpeed(retimed.controller->first_over_speed);
  }
  return found;
}

Certification::Executed Certification::asExecuted(
    const Eigen::VectorXd &times, const Eigen::MatrixXd &positions,
    const Eigen::MatrixXd &velocities, const Eigen::MatrixXd &accelerations,
    double payload_kg) const {
  tat::SampledTrajectory waypoints;
  waypoints.times = times;
  waypoints.duration = times.size() > 0 ? times(times.size() - 1) : 0.0;
  waypoints.positions = positions;
  waypoints.velocities = velocities;
  waypoints.accelerations = accelerations;

  Executed executed;
  executed.interpolation = tat::interpolationFor(waypoints);
  executed.velocity_steps = tat::velocitySteps(waypoints);
  // The same probing the controller recheck uses on a retiming.
  const tat::Probes probes =
      tat::probesFor(waypoints, tat::ControllerRecheck().stages.back());
  const tat::SampledTrajectory motion = tat::controllerMotion(waypoints, probes);
  executed.probes = probes.size();
  executed.torque = tat::TorqueChecker(modelFor(payload_kg)).check(motion);
  executed.max_velocity_fraction = maxVelocityFraction(motion.velocities);
  executed.first_violations =
      firstViolations(executed.torque, motion.times, motion.velocities);
  if (const auto step = tat::firstVelocityStep(waypoints))
    executed.first_violations = earliest(
        {{"velocity_step", step->time,
          joint_names_[static_cast<std::size_t>(step->axis)], step->step, 0.0,
          std::abs(step->step)}},
        executed.first_violations);
  return executed;
}

tat::PayloadRange Certification::payloadRange(
    const Eigen::VectorXd &times, const Eigen::MatrixXd &positions,
    const Eigen::MatrixXd &velocities, const Eigen::MatrixXd &accelerations,
    const tat::SampledTrajectory &judged) const {
  tat::SampledTrajectory waypoints;
  waypoints.times = times;
  waypoints.duration = times.size() > 0 ? times(times.size() - 1) : 0.0;
  waypoints.positions = positions;
  waypoints.velocities = velocities;
  waypoints.accelerations = accelerations;
  return tat::payloadRange([this](double mass) { return build(mass); },
                           waypoints, parameters_.tolerance, {judged});
}

std::string Certification::describe(const tat::PayloadRange &range) const {
  const auto name = [this](int axis) {
    return joint_names_[static_cast<std::size_t>(axis)];
  };
  std::ostringstream text;
  text << std::fixed << std::setprecision(4);
  const auto from = [&](const tat::PayloadRange::Where &where) {
    text << " (" << name(where.axis) << " at " << where.time << " s)";
  };
  switch (range.status) {
    case tat::PayloadRange::Status::kRange:
      text << "on this timing the arm could carry " << range.min_kg << " kg";
      if (range.min_from) from(*range.min_from);
      if (range.max_kg) {
        text << " to " << *range.max_kg << " kg";
        if (range.max_from) from(*range.max_from);
      } else {
        text << " or any more";
      }
      break;
    case tat::PayloadRange::Status::kNoPayload:
      text << "on this timing a torque is over its limit whatever the arm "
              "carries";
      break;
    case tat::PayloadRange::Status::kOverSpeed:
      text << "no payload range: " << name(range.speed->axis)
           << " is too fast at " << range.speed->time
           << " s, whatever the arm carries";
      break;
    case tat::PayloadRange::Status::kVelocityStep:
      text << "no payload range: the velocity of " << name(range.step->axis)
           << " jumps at " << range.step->time
           << " s, whatever the arm carries";
      break;
  }
  return text.str();
}

double Certification::maxVelocityFraction(
    const Eigen::MatrixXd &velocities) const {
  if (velocities.cols() != limits_.velocity.size())
    throw std::invalid_argument("one velocity per axis is required");
  if (!velocities.allFinite())
    throw std::invalid_argument("a velocity is not a finite number");
  double largest = 0.0;
  for (int row = 0; row < velocities.rows(); ++row)
    for (int axis = 0; axis < velocities.cols(); ++axis)
      largest = std::max(largest, std::abs(velocities(row, axis)) /
                                      limits_.velocity(axis));
  return largest;
}

Certification::Derivatives Certification::differentiate(
    const Eigen::VectorXd &times, const Eigen::MatrixXd &positions) {
  // Not what the sender meant, necessarily -- only the sender knows
  // that -- which is why every answer built on this says so.
  if (times.size() != positions.rows())
    throw std::invalid_argument("one instant per configuration is required");
  tat::requireIncreasing(times);

  Derivatives derivatives;
  const int samples = static_cast<int>(times.size());
  if (samples >= 4) {
    // A not-a-knot cubic, the same fit the parameterization uses, so
    // that a trajectory judged as given and the same path retimed are
    // not being read through two different lenses.
    const tat::CubicPath path =
        tat::CubicPath::notAKnotThrough(times, positions);
    derivatives.velocities = path.evaluate(times, 1);
    derivatives.accelerations = path.evaluate(times, 2);
    derivatives.method = "a not-a-knot cubic spline through the instants";
  } else if (samples == 3) {
    // Three points determine a parabola, which is the interpolant, not
    // a choice: no cubic is defined and a cubic spline needs four
    // breakpoints. Lagrange form, differentiated.
    const double first = times(1) - times(0), second = times(2) - times(1),
                 span = times(2) - times(0);
    derivatives.velocities.resize(3, positions.cols());
    derivatives.accelerations.resize(3, positions.cols());
    for (int axis = 0; axis < positions.cols(); ++axis) {
      const double left = positions(0, axis), middle = positions(1, axis),
                   right = positions(2, axis);
      // q(t) = a t^2 + b t + c about times(0).
      const double a = ((right - left) / span - (middle - left) / first) /
                       second;
      const double b = (middle - left) / first - a * first;
      for (int row = 0; row < 3; ++row) {
        const double t = times(row) - times(0);
        derivatives.velocities(row, axis) = 2.0 * a * t + b;
        derivatives.accelerations(row, axis) = 2.0 * a;
      }
    }
    derivatives.method = "a parabola through the three instants";
  } else if (samples == 2) {
    // Two points are a straight line: constant velocity, no
    // acceleration. Which is almost certainly not what will be driven,
    // and is the only thing the data supports.
    derivatives.velocities = Eigen::MatrixXd::Constant(2, positions.cols(), 0.0);
    const double gap = times(1) - times(0);
    for (int axis = 0; axis < positions.cols(); ++axis) {
      const double rate = (positions(1, axis) - positions(0, axis)) / gap;
      derivatives.velocities(0, axis) = rate;
      derivatives.velocities(1, axis) = rate;
    }
    derivatives.accelerations =
        Eigen::MatrixXd::Zero(2, positions.cols());
    derivatives.method =
        "a straight line between the two instants, so constant velocity and "
        "no acceleration at all";
  } else {
    throw std::invalid_argument(
        "a single instant has no velocity; nothing can be judged");
  }
  return derivatives;
}

}  // namespace torque_aware_trajectory_ros
