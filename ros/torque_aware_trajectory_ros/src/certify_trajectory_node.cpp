// A node that answers one question: can this arm drive this trajectory?
//
// The service takes a JointTrajectory and a payload. If the trajectory
// carries timing, it is judged on that timing -- the honest reading of
// "can the arm do this" -- and if a retiming was asked for, the same
// path comes back timed so that it can. Everything is reported per
// axis, named, because a trajectory that uses 98% of axis 4 and 12% of
// axis 1 is a different engineering situation from one that uses 55% of
// everything.
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "torque_aware_trajectory_ros/certification.hpp"
#include "torque_aware_trajectory_ros/srv/certify_trajectory.hpp"

namespace torque_aware_trajectory_ros {
namespace {

using CertifyTrajectory = srv::CertifyTrajectory;

double toSeconds(const builtin_interfaces::msg::Duration &duration) {
  return static_cast<double>(duration.sec) +
         1e-9 * static_cast<double>(duration.nanosec);
}

builtin_interfaces::msg::Duration toDuration(double seconds) {
  builtin_interfaces::msg::Duration duration;
  duration.sec = static_cast<int32_t>(seconds);
  duration.nanosec = static_cast<uint32_t>(
      std::lround((seconds - static_cast<double>(duration.sec)) * 1e9));
  return duration;
}

/// Pull one field out of every point into a matrix, or return an empty
/// matrix if any point is missing it. Partially filled velocities are
/// treated as absent: guessing which half to trust is worse than
/// saying the field was not usable.
Eigen::MatrixXd column(
    const std::vector<trajectory_msgs::msg::JointTrajectoryPoint> &points,
    const std::vector<double> &(*field)(
        const trajectory_msgs::msg::JointTrajectoryPoint &),
    std::size_t width) {
  for (const auto &point : points)
    if (field(point).size() != width) return {};
  Eigen::MatrixXd values(static_cast<int>(points.size()),
                         static_cast<int>(width));
  for (std::size_t row = 0; row < points.size(); ++row)
    for (std::size_t axis = 0; axis < width; ++axis)
      values(static_cast<int>(row), static_cast<int>(axis)) =
          field(points[row])[axis];
  return values;
}

/// Refuse a message with a number in it that is not one, wherever it is:
/// column() leaves out a field that only some points carry, and with it
/// whatever that field holds.
void requireFinite(
    const std::vector<trajectory_msgs::msg::JointTrajectoryPoint> &points) {
  for (std::size_t row = 0; row < points.size(); ++row) {
    const auto check = [row](const std::vector<double> &values,
                             const char *what) {
      for (const double value : values)
        if (!std::isfinite(value))
          throw std::invalid_argument("point " + std::to_string(row + 1) +
                                      " has a " + what +
                                      " that is not a finite number");
    };
    check(points[row].positions, "position");
    check(points[row].velocities, "velocity");
    check(points[row].accelerations, "acceleration");
  }
}

const std::vector<double> &positionsOf(
    const trajectory_msgs::msg::JointTrajectoryPoint &point) {
  return point.positions;
}
const std::vector<double> &velocitiesOf(
    const trajectory_msgs::msg::JointTrajectoryPoint &point) {
  return point.velocities;
}
const std::vector<double> &accelerationsOf(
    const trajectory_msgs::msg::JointTrajectoryPoint &point) {
  return point.accelerations;
}

std::vector<double> toStdVector(const Eigen::VectorXd &values) {
  return std::vector<double>(values.data(), values.data() + values.size());
}

}  // namespace

std::vector<msg::LimitViolation> toMessages(
    const Certification::Violations &violations) {
  std::vector<msg::LimitViolation> messages;
  for (const auto &violation : violations) {
    msg::LimitViolation message;
    message.kind = violation.kind;
    message.time_from_start_sec = violation.time;
    message.joint = violation.joint;
    message.value = violation.value;
    message.limit = violation.limit;
    message.excess = violation.excess;
    messages.push_back(std::move(message));
  }
  return messages;
}

class CertifyTrajectoryNode {
 public:
  explicit CertifyTrajectoryNode(const rclcpp::Node::SharedPtr &node)
      : node_(node),
        certification_(Certification::Parameters::declare(node, "")) {
    service_ = node_->create_service<CertifyTrajectory>(
        "certify_trajectory",
        [this](const std::shared_ptr<CertifyTrajectory::Request> request,
               std::shared_ptr<CertifyTrajectory::Response> response) {
          serve(*request, *response);
        });
    // A request may name its own payload, but the default is settable
    // at runtime too, for the caller who certifies a whole shift's
    // worth of motions after one tool change.
    payload_subscription_ = certification_.followPayloadParameter(node_, "");
    RCLCPP_INFO(node_->get_logger(),
                "certify_trajectory ready: %zu axes, default payload %.3f kg "
                "(ros2 param set %s payload_kg <value> changes it)",
                certification_.jointNames().size(), certification_.payload(),
                node_->get_fully_qualified_name());
    RCLCPP_INFO(node_->get_logger(), "%s",
                certification_.describe().c_str());
  }

 private:
  void serve(const CertifyTrajectory::Request &request,
             CertifyTrajectory::Response &response) {
    try {
      answer(request, response);
    } catch (const std::exception &error) {
      // A bad request is not a certified trajectory. Everything stays
      // false and the reason goes in the message.
      response.certified = false;
      response.message = std::string("rejected: ") + error.what();
      RCLCPP_WARN(node_->get_logger(), "%s", response.message.c_str());
    }
  }

  void answer(const CertifyTrajectory::Request &request,
              CertifyTrajectory::Response &response) {
    const auto &points = request.trajectory.points;
    if (points.size() < 2)
      throw std::invalid_argument(
          "a trajectory needs at least two points; one point is a pose");
    requireFinite(points);
    const std::size_t width = request.trajectory.joint_names.size();
    const Eigen::MatrixXd given_positions =
        column(points, &positionsOf, width);
    if (given_positions.size() == 0)
      throw std::invalid_argument(
          "every point must carry one position per name in joint_names");

    const double payload = certification_.payloadOrDefault(request.payload_kg);
    const Eigen::MatrixXd positions =
        certification_.reorder(request.trajectory.joint_names,
                               given_positions);
    response.joint_names = certification_.jointNames();
    response.torque_limit_nm = toStdVector(
        certification_.modelFor(payload).limits().torque);

    Eigen::VectorXd times(static_cast<int>(points.size()));
    for (std::size_t row = 0; row < points.size(); ++row)
      times(static_cast<int>(row)) = toSeconds(points[row].time_from_start);
    // Only a trajectory with every time at zero is a path. Going by the
    // last time alone let one that runs backwards to zero pass for one.
    response.had_timing = (times.array() != 0.0).any();

    std::string message;
    std::string range_message;
    if (request.payload_range) {
      response.payload_range_status = "unavailable";
      range_message = "; no payload range: there is no timing to judge";
    }
    if (response.had_timing) {
      try {
        // Before the points are judged one by one, which cannot see it:
        // two poses at one instant look like an arm at rest.
        tat::requireIncreasing(times);
        // A point may carry velocities and accelerations or may not;
        // column() gives back nothing unless every point carries the
        // field in full, because trusting half of one is worse than
        // admitting it was not usable.
        const Eigen::MatrixXd given_velocities =
            column(points, &velocitiesOf, width);
        const Eigen::MatrixXd given_accelerations =
            column(points, &accelerationsOf, width);
        const bool derived =
            given_velocities.size() == 0 || given_accelerations.size() == 0;
        Eigen::MatrixXd velocities, accelerations;
        std::string derivative_source;
        if (!derived) {
          velocities = certification_.reorder(request.trajectory.joint_names,
                                              given_velocities);
          accelerations = certification_.reorder(
              request.trajectory.joint_names, given_accelerations);
          derivative_source = "velocity and acceleration as given";
        } else {
          const auto derivatives =
              Certification::differentiate(times, positions);
          velocities = derivatives.velocities;
          accelerations = derivatives.accelerations;
          derivative_source =
              "velocity and acceleration from " + derivatives.method +
              ", not from the message";
        }
        const auto certificate = certification_.asGiven(
            times, positions, velocities, accelerations, payload);
        const double slack = 1.0 + certification_.parameters().tolerance;
        response.max_utilization_as_given = certificate.max_utilization;
        response.max_velocity_fraction_as_given =
            certification_.maxVelocityFraction(velocities);
        // Torque is what this library computes, but the question asked
        // is whether the arm can drive this, and an axis asked to turn
        // faster than it can is a no whatever the torque says.
        const bool within_torque = certificate.max_utilization <= slack;
        const bool within_speed =
            response.max_velocity_fraction_as_given <= slack;
        response.certified_as_given = within_torque && within_speed;
        Certification::Violations over =
            certification_.firstViolations(certificate, times, velocities);
        // The fields as the message carries them: the controller
        // interpolates what it is sent, and differentiates nothing.
        const Eigen::MatrixXd sent_velocities =
            given_velocities.size() == 0
                ? Eigen::MatrixXd()
                : certification_.reorder(request.trajectory.joint_names,
                                         given_velocities);
        const Eigen::MatrixXd sent_accelerations =
            given_accelerations.size() == 0
                ? Eigen::MatrixXd()
                : certification_.reorder(request.trajectory.joint_names,
                                         given_accelerations);
        if (request.payload_range) {
          tat::SampledTrajectory judged;
          judged.times = times;
          judged.duration = times(times.size() - 1);
          judged.positions = positions;
          judged.velocities = velocities;
          judged.accelerations = accelerations;
          range_message = "; " + rangeFor(times, positions, sent_velocities,
                                          sent_accelerations, judged, response);
        }
        std::string executed_message;
        if (certification_.parameters().controller_recheck) {
          response.controller_judged = true;
          try {
            const auto executed = certification_.asExecuted(
                times, positions, sent_velocities, sent_accelerations,
                payload);
            response.controller_interpolation =
                tat::nameOf(executed.interpolation);
            response.max_utilization_as_executed =
                executed.torque.max_utilization;
            response.max_velocity_fraction_as_executed =
                executed.max_velocity_fraction;
            response.certified_as_executed =
                executed.within(certification_.parameters().tolerance);
            over = Certification::earliest(over, executed.first_violations);
            executed_message =
                "; as joint_trajectory_controller would execute it (" +
                response.controller_interpolation + ", " +
                std::to_string(executed.probes) +
                " probes): torque peaks at " +
                std::to_string(executed.torque.max_utilization) +
                " of limit and speed at " +
                std::to_string(executed.max_velocity_fraction) +
                " of limit";
            if (executed.velocity_steps > 0)
              executed_message +=
                  ", and the velocity steps at " +
                  std::to_string(executed.velocity_steps) +
                  " points, so acceleration is unbounded there: send "
                  "velocities and accelerations, or ask for a retiming";
            executed_message += response.certified_as_executed
                                    ? ", so within limits"
                                    : ", so not certified";
            if (times(0) > 0.0)
              executed_message +=
                  " (the move from the arm's state to the first point is "
                  "not judged)";
          } catch (const std::exception &error) {
            response.certified_as_executed = false;
            executed_message =
                std::string("; could not judge what the controller would "
                            "execute: ") +
                error.what();
          }
          response.certified_as_given =
              response.certified_as_given && response.certified_as_executed;
        }
        response.peak_torque_nm = toStdVector(certificate.peak_torque);
        response.peak_utilization = toStdVector(certificate.peak_utilization);
        message = "judged on its own timing (" + derivative_source +
                  "): torque peaks at " +
                  std::to_string(certificate.max_utilization) +
                  " of limit and speed at " +
                  std::to_string(response.max_velocity_fraction_as_given) +
                  " of limit, so " +
                  (within_torque && within_speed
                       ? "within limits"
                       : std::string("over the ") +
                             (within_torque ? "velocity"
                                            : (within_speed ? "torque"
                                                            : "torque and "
                                                              "velocity")) +
                             " limits") +
                  " at its points" + executed_message;
        for (const auto &violation : over)
          message += "; first " + violation.describe();
        response.first_violations = toMessages(over);
      } catch (const std::exception &error) {
        // Judging the timing it came with and offering a timing that
        // works are two separate services. Failing at the first is
        // worth saying and is no reason to withhold the second.
        message = std::string("could not judge its own timing: ") +
                  error.what();
      }
    } else {
      message = "no timing: all points are at zero time, so this is a path "
                "and has no torque. ";
      message += request.retime
                     ? "Nothing was judged as given"
                     : "No retiming was asked for either, so nothing was "
                       "checked and nothing is certified";
    }

    message += range_message;

    if (request.retime) {
      const auto certificate = certification_.fromPath(positions, payload);
      if (!certificate.parameterized) {
        message += "; retiming failed: " + certificate.reason;
      } else {
        response.retimed_available = true;
        response.certified_retimed = certificate.certified();
        response.max_utilization_retimed =
            certificate.torque.front().max_utilization;
        response.max_velocity_fraction_retimed = std::max(
            certificate.max_velocity_fraction,
            certificate.controller ? certificate.controller->max_velocity_fraction
                                   : 0.0);
        response.duration_sec = certificate.trajectory.duration;
        response.duration_before_rescaling_sec =
            certificate.duration_before_rescaling;
        response.retimed = toMessage(certificate.trajectory,
                                     request.trajectory.header);
        response.peak_torque_nm =
            toStdVector(certificate.torque.front().peak_torque);
        response.peak_utilization =
            toStdVector(certificate.torque.front().peak_utilization);
        message += "; retimed to " +
                   std::to_string(certificate.trajectory.duration) +
                   " s at " +
                   std::to_string(
                       certificate.torque.front().max_utilization) +
                   " of a torque limit at its points and " +
                   std::to_string(response.max_velocity_fraction_retimed) +
                   " of a velocity limit";
        const auto over = certification_.firstViolations(certificate);
        for (const auto &violation : over)
          message += ", not certified: first " + violation.describe();
        response.first_violations_retimed = toMessages(over);
      }
    }

    // Certified means something was judged and all of it passed. A path
    // with no timing is not evidence either way: with a retiming the
    // answer is the retiming's, and without one there is no answer.
    response.certified =
        (response.had_timing || request.retime) &&
        (!response.had_timing || response.certified_as_given) &&
        (!request.retime ||
         (response.retimed_available && response.certified_retimed));
    response.message = message;
    RCLCPP_INFO(node_->get_logger(), "certify_trajectory: %s",
                message.c_str());
  }

  /// Fill in the range, and say it in words. A range that cannot be had is
  /// no reason to withhold the verdict.
  std::string rangeFor(const Eigen::VectorXd &times,
                       const Eigen::MatrixXd &positions,
                       const Eigen::MatrixXd &velocities,
                       const Eigen::MatrixXd &accelerations,
                       const tat::SampledTrajectory &judged,
                       CertifyTrajectory::Response &response) const {
    using Status = tat::PayloadRange::Status;
    try {
      const auto range = certification_.payloadRange(
          times, positions, velocities, accelerations, judged);
      switch (range.status) {
        case Status::kRange:
          response.payload_range_status = "range";
          response.payload_min_kg = range.min_kg;
          response.payload_max_kg = range.max_kg.value_or(
              std::numeric_limits<double>::infinity());
          break;
        case Status::kNoPayload:
          response.payload_range_status = "no_payload";
          break;
        case Status::kOverSpeed:
          response.payload_range_status = "over_speed";
          break;
        case Status::kVelocityStep:
          response.payload_range_status = "velocity_step";
          break;
      }
      return certification_.describe(range);
    } catch (const std::exception &error) {
      response.payload_range_status = "unavailable";
      return std::string("no payload range: ") + error.what();
    }
  }

  trajectory_msgs::msg::JointTrajectory toMessage(
      const tat::SampledTrajectory &trajectory,
      const std_msgs::msg::Header &header) const {
    trajectory_msgs::msg::JointTrajectory message;
    message.header = header;
    message.joint_names = certification_.jointNames();
    message.points.reserve(static_cast<std::size_t>(trajectory.times.size()));
    for (int row = 0; row < trajectory.times.size(); ++row) {
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.time_from_start = toDuration(trajectory.times(row));
      point.positions = toStdVector(trajectory.positions.row(row).transpose());
      point.velocities =
          toStdVector(trajectory.velocities.row(row).transpose());
      point.accelerations =
          toStdVector(trajectory.accelerations.row(row).transpose());
      message.points.push_back(std::move(point));
    }
    return message;
  }

  rclcpp::Node::SharedPtr node_;
  Certification certification_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      payload_subscription_;
  rclcpp::Service<CertifyTrajectory>::SharedPtr service_;
};

}  // namespace torque_aware_trajectory_ros

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("torque_certifier");
  try {
    torque_aware_trajectory_ros::CertifyTrajectoryNode certifier(node);
    rclcpp::spin(node);
  } catch (const std::exception &error) {
    // Starting up without usable limits or a description is fatal: a
    // certifier that cannot certify should not sit there accepting
    // requests.
    RCLCPP_FATAL(node->get_logger(), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
