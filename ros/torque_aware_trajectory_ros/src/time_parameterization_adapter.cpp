// Replaces MoveIt's time parameterization with one that knows what the
// motors can do.
//
// MoveIt's planners return a path: an ordered list of configurations
// with no timing. Something then has to decide how fast to traverse it,
// and the stock adapters do that from velocity and acceleration limits
// alone. Those are properties of the joints, not of the arm: the torque
// an axis needs depends on the whole configuration, on gravity, and on
// what the arm is carrying. An arm holding 7 kg at full extension can
// be inside every velocity and acceleration limit and still be asking
// its elbow for more than it has.
//
// This adapter runs the same TOPP-RA formulation the stock ones do, with
// the arm's inverse dynamics added as a constraint, and writes the
// result back into the response. It also logs what fraction of each
// actuator the answer uses, which is the number a reviewer actually
// wants.
#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>

#include "torque_aware_trajectory_ros/certification.hpp"

namespace torque_aware_trajectory_ros {

class TorqueAwareTimeParameterization
    : public planning_interface::PlanningResponseAdapter {
 public:
  void initialize(const rclcpp::Node::SharedPtr &node,
                  const std::string &parameter_namespace) override {
    logger_ = node->get_logger();
    // A failure here is left to surface on first use rather than
    // thrown: a planning pipeline that cannot load one adapter should
    // say so on the trajectory it refuses, not die at startup with a
    // stack trace from inside pluginlib.
    try {
      certification_ = std::make_unique<Certification>(
          Certification::Parameters::declare(node, parameter_namespace));
      // The payload is the one thing that changes between motions in a
      // real cell -- the gripper picks something up -- so it is
      // settable at runtime rather than only at launch. Everything
      // else about the arm is fixed and stays a launch parameter.
      payload_subscription_ =
          certification_->followPayloadParameter(node, parameter_namespace);
      const auto &settings = certification_->parameters();
      const std::string recheck =
          settings.torque_recheck
              ? "on, at most " +
                    std::to_string(settings.torque_recheck_max_iterations) +
                    " passes"
              : std::string("off");
      const std::string between =
          settings.controller_recheck
              ? std::string("on: the controller's quintic between the "
                            "waypoints is certified too")
              : std::string("off: only the waypoints are certified, not "
                            "the motion a controller interpolates between "
                            "them");
      RCLCPP_INFO(*logger_,
                  "torque-aware time parameterization ready: %zu axes, "
                  "payload %.3f kg (set %s.payload_kg to change it "
                  "without a restart), torque recheck %s, controller "
                  "recheck %s",
                  certification_->jointNames().size(),
                  certification_->payload(), parameter_namespace.c_str(),
                  recheck.c_str(), between.c_str());
      RCLCPP_INFO(*logger_, "%s", certification_->describe().c_str());
    } catch (const std::exception &error) {
      unusable_ = error.what();
      RCLCPP_ERROR(*logger_, "torque-aware time parameterization is not "
                             "usable: %s", error.what());
    }
  }

  std::string getDescription() const override {
    return "TorqueAwareTimeParameterization";
  }

  void adapt(const planning_scene::PlanningSceneConstPtr & /*scene*/,
             const planning_interface::MotionPlanRequest &request,
             planning_interface::MotionPlanResponse &response) const override {
    if (!response.trajectory || response.trajectory->empty()) {
      // Nothing was planned. Not our failure, and not ours to report.
      return;
    }
    if (!certification_) {
      fail(response, "not configured: " + unusable_);
      return;
    }
    try {
      retime(request, response);
    } catch (const std::exception &error) {
      fail(response, error.what());
    }
  }

 private:
  void fail(planning_interface::MotionPlanResponse &response,
            const std::string &why) const {
    RCLCPP_ERROR(*logger_, "torque-aware time parameterization failed: %s",
                 why.c_str());
    // The path is left in place but the response is marked failed: a
    // trajectory whose timing nobody vouched for must not be handed to
    // a controller as if it had been.
    response.error_code =
        moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::
                                          FAILURE);
  }

  void retime(const planning_interface::MotionPlanRequest &request,
              planning_interface::MotionPlanResponse &response) const {
    robot_trajectory::RobotTrajectory &trajectory = *response.trajectory;
    const moveit::core::JointModelGroup *group =
        trajectory.getGroup() != nullptr
            ? trajectory.getGroup()
            : trajectory.getRobotModel()->getJointModelGroup(
                  request.group_name);
    if (group == nullptr)
      throw std::runtime_error("the response names no joint model group");

    // The group's joints, in the group's order, which is not the
    // model's order. Names reconcile them; see Certification::reorder.
    const std::vector<std::string> &group_joints =
        group->getActiveJointModelNames();
    const std::size_t waypoints = trajectory.getWayPointCount();
    Eigen::MatrixXd path(static_cast<int>(waypoints),
                         static_cast<int>(group_joints.size()));
    for (std::size_t row = 0; row < waypoints; ++row) {
      std::vector<double> values;
      trajectory.getWayPoint(row).copyJointGroupPositions(group, values);
      for (std::size_t axis = 0; axis < values.size(); ++axis)
        path(static_cast<int>(row), static_cast<int>(axis)) = values[axis];
    }

    // What the caller asked for. MoveGroupInterface sets these from
    // setMaxVelocityScalingFactor and friends, and a request that says
    // half speed and gets full speed is not a subtle failure.
    std::string complaint;
    const Certification::Scaling scaling = Certification::Scaling::clamped(
        request.max_velocity_scaling_factor,
        request.max_acceleration_scaling_factor, &complaint);
    if (!complaint.empty())
      RCLCPP_WARN(*logger_, "%s", complaint.c_str());

    // Read once, so that a payload change landing mid-retime cannot
    // produce a trajectory timed for one load and reported as another.
    const double payload = certification_->payload();
    const tat::Certificate certificate =
        certification_->fromPath(certification_->reorder(group_joints, path),
                                 payload, scaling);
    if (!certificate.parameterized)
      throw std::runtime_error("no feasible timing for this path: " +
                               certificate.reason);

    // Hand back the retimed trajectory whatever the verdict, and say
    // what the verdict was. A path that cannot be driven inside the
    // torque limits at any speed is a planning failure, not a timing
    // one: TOPP-RA slowing down cannot help if gravity alone exceeds a
    // limit.
    write(trajectory, group, group_joints, certificate);
    const tat::TorqueCertificate &torque = certificate.torque.front();
    // The trajectory is there to be looked at, so say where to look.
    std::string where;
    for (const auto &violation : certification_->firstViolations(certificate))
      where += "; first " + violation.describe();
    if (!torque.certified) {
      fail(response,
           certificate.torque_limited_by_gravity
               ? "the path cannot be driven inside the torque limits at any "
                 "speed: " +
                     certificate.reason
               : std::string(certification_->parameters().torque_recheck
                                 ? "this path is still over an actuator "
                                   "limit after " +
                                       std::to_string(
                                           certificate.torque_recheck_passes) +
                                       " slow-down(s)"
                                 : "this path is over an actuator limit and "
                                   "the torque recheck is off") +
                     ": axis " +
                     std::to_string(torque.violations.front().axis + 1) +
                     " would need up to " +
                     std::to_string(torque.violations.front().torque) +
                     " Nm of " +
                     std::to_string(torque.violations.front().limit) + " Nm" +
                     where);
      return;
    }
    if (certificate.controller && !certificate.controller->certified()) {
      const tat::TorqueCertificate &between =
          certificate.controller->torque.front();
      fail(response,
           "the motion a controller would interpolate between the waypoints "
           "is still over a limit after " +
               std::to_string(certificate.controller->passes) +
               " stretch(es): " + std::to_string(100.0 * between.max_utilization) +
               "% of a torque limit and " +
               std::to_string(100.0 *
                              certificate.controller->max_velocity_fraction) +
               "% of a velocity limit" + where);
      return;
    }
    // Whatever is left, the waypoints' own speed for one. The verdict is
    // the certificate's, not this function's list of reasons.
    if (!certificate.certified()) {
      fail(response, "the retiming is not certified: its waypoints reach " +
                         std::to_string(100.0 *
                                        certificate.max_velocity_fraction) +
                         "% of a velocity limit" + where);
      return;
    }
    RCLCPP_INFO(*logger_,
                "retimed %zu waypoints to %.3f s carrying %.3f kg; peak "
                "actuator use %.1f%% (axis %d); the solver's own answer "
                "was %.3f s before rescaling",
                waypoints, certificate.trajectory.duration, payload,
                100.0 * torque.max_utilization,
                1 + argmax(torque.peak_utilization),
                certificate.duration_before_rescaling);
    if (certificate.torque_recheck_passes > 0)
      RCLCPP_INFO(*logger_,
                  "  the torque recheck lengthened it from %.3f s in %d "
                  "pass(es): the rescaling for velocity and acceleration "
                  "had left a sample over its torque limit",
                  certificate.duration_before_torque_recheck,
                  certificate.torque_recheck_passes);
    if (certificate.controller && certificate.controller->scale > 1.0)
      RCLCPP_INFO(*logger_,
                  "  the controller recheck stretched it from %.3f s by "
                  "%.2f%%: between the waypoints, the quintic a controller "
                  "fits went over a torque or a velocity limit",
                  certificate.duration_before_controller_recheck,
                  100.0 * (certificate.controller->scale - 1.0));
    if (scaling.velocity < 1.0 || scaling.acceleration < 1.0)
      RCLCPP_INFO(*logger_,
                  "  at %.0f%% of the velocity limits and %.0f%% of the "
                  "acceleration limits, as the request asked",
                  100.0 * scaling.velocity, 100.0 * scaling.acceleration);
  }

  /// Replace the trajectory's waypoints with the timed samples.
  void write(robot_trajectory::RobotTrajectory &trajectory,
             const moveit::core::JointModelGroup *group,
             const std::vector<std::string> &group_joints,
             const tat::Certificate &certificate) const {
    // Start from a copy of the first waypoint so that joints outside
    // the group keep whatever they had: this adapter retimes a group's
    // motion and has no business changing the rest of the robot.
    const moveit::core::RobotState reference = trajectory.getWayPoint(0);
    const auto &model_joints = certification_->jointNames();
    std::vector<int> model_of_group(group_joints.size());
    for (std::size_t axis = 0; axis < group_joints.size(); ++axis) {
      const auto found = std::find(model_joints.begin(), model_joints.end(),
                                   group_joints[axis]);
      model_of_group[axis] =
          static_cast<int>(std::distance(model_joints.begin(), found));
    }

    const auto &sampled = certificate.trajectory;
    trajectory.clear();
    std::vector<double> positions(group_joints.size()),
        velocities(group_joints.size()), accelerations(group_joints.size());
    for (int row = 0; row < sampled.times.size(); ++row) {
      moveit::core::RobotState state(reference);
      for (std::size_t axis = 0; axis < group_joints.size(); ++axis) {
        const int column = model_of_group[axis];
        positions[axis] = sampled.positions(row, column);
        velocities[axis] = sampled.velocities(row, column);
        accelerations[axis] = sampled.accelerations(row, column);
      }
      state.setJointGroupPositions(group, positions);
      state.setJointGroupVelocities(group, velocities);
      state.setJointGroupAccelerations(group, accelerations);
      state.update();
      const double previous = row == 0 ? 0.0 : sampled.times(row - 1);
      trajectory.addSuffixWayPoint(state, sampled.times(row) - previous);
    }
  }

  static int argmax(const Eigen::VectorXd &values) {
    int index = 0;
    values.maxCoeff(&index);
    return index;
  }

  std::unique_ptr<Certification> certification_;
  /// Kept because rclcpp unregisters the callback when it dies.
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      payload_subscription_;
  std::string unusable_;
  std::optional<rclcpp::Logger> logger_;
};

}  // namespace torque_aware_trajectory_ros

PLUGINLIB_EXPORT_CLASS(
    torque_aware_trajectory_ros::TorqueAwareTimeParameterization,
    planning_interface::PlanningResponseAdapter)
