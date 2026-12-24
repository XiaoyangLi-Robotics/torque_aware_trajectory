// The certify_trajectory service as a user gets it: the installed node,
// started as a process with a parameter file, and asked over ROS.
//
// test_certification covers the class both entry points share. This
// covers what is only in the node: whether it starts at all, and what it
// does to a request before and after the class sees it.
#include <gtest/gtest.h>

#include <algorithm>

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>

#include "torque_aware_trajectory_ros/srv/certify_trajectory.hpp"

#include "over_speed_paths.hpp"

namespace {

using CertifyTrajectory = torque_aware_trajectory_ros::srv::CertifyTrajectory;
using std::chrono::steady_clock;

std::string read(const std::string &path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open " + path);
  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

std::string kukaUrdf() {
  return read(std::string(TAT_MODEL_DIR) + "/models/kuka_iiwa/model.urdf");
}

std::string kukaLimits() {
  return std::string(TAT_MODEL_DIR) + "/config/kuka_iiwa_limits.yaml";
}

std::string replaced(std::string text, const std::string &from,
                     const std::string &to) {
  for (auto at = text.find(from); at != std::string::npos;
       at = text.find(from, at + to.size()))
    text.replace(at, from.size(), to);
  return text;
}

/// A double-quoted YAML scalar.
std::string quoted(const std::string &text) {
  std::string out = "\"";
  for (const char c : text) {
    if (c == '"' || c == '\\') out += '\\';
    if (c == '\n') out += "\\n";
    else if (c == '\t') out += "\\t";
    else if (c != '\r') out += c;
  }
  return out + "\"";
}

/// The node, running with the shipped configuration plus `extra`, which
/// is lines of "name: value".
class Service {
 public:
  Service(const std::string &urdf, const std::string &extra) {
    static int counter = 0;
    const std::string stem = testing::TempDir() + "tat_service_" +
                             std::to_string(getpid()) + "_" +
                             std::to_string(counter++);
    parameters_ = stem + ".yaml";
    log_ = stem + ".log";
    std::ofstream(parameters_)
        << "/**:\n  ros__parameters:\n    robot_description: "
        << quoted(urdf) << "\n" << extra;
    const std::string shipped =
        std::string(TAT_PACKAGE_DIR) + "/config/torque_certification.yaml";
    child_ = fork();
    if (child_ == 0) {
      const int log = open(log_.c_str(), O_CREAT | O_TRUNC | O_WRONLY, 0600);
      dup2(log, 1);
      dup2(log, 2);
      execl(TAT_SERVICE_NODE, TAT_SERVICE_NODE, "--ros-args", "--params-file",
            shipped.c_str(), "--params-file", parameters_.c_str(),
            static_cast<char *>(nullptr));
      _exit(127);
    }
    node_ = std::make_shared<rclcpp::Node>("service_test_" +
                                           std::to_string(counter));
    client_ = node_->create_client<CertifyTrajectory>("certify_trajectory");
  }

  ~Service() {
    if (child_ > 0 && !exited_) {
      kill(child_, SIGINT);
      waitpid(child_, nullptr, 0);
    }
    std::remove(parameters_.c_str());
    std::remove(log_.c_str());
  }

  /// True once the service answers; false if the node gave up first.
  bool ready() {
    const auto until = steady_clock::now() + std::chrono::seconds(30);
    while (steady_clock::now() < until) {
      if (waitpid(child_, &status_, WNOHANG) == child_) {
        exited_ = true;
        return false;
      }
      if (client_->wait_for_service(std::chrono::milliseconds(100)))
        return true;
    }
    ADD_FAILURE() << "neither ready nor gone after 30 s:\n" << log();
    return false;
  }

  bool failed() const {
    return exited_ && !(WIFEXITED(status_) && WEXITSTATUS(status_) == 0);
  }
  std::string log() const { return read(log_); }

  CertifyTrajectory::Response ask(const CertifyTrajectory::Request &request) {
    auto future = client_->async_send_request(
        std::make_shared<CertifyTrajectory::Request>(request));
    if (rclcpp::spin_until_future_complete(node_, future,
                                           std::chrono::seconds(30)) !=
        rclcpp::FutureReturnCode::SUCCESS)
      throw std::runtime_error("no answer from the service:\n" + log());
    return *future.get();
  }

  rcl_interfaces::msg::SetParametersResult set(
      const rclcpp::Parameter &parameter) {
    rclcpp::AsyncParametersClient client(node_, "torque_certifier");
    if (!client.wait_for_service(std::chrono::seconds(10)))
      throw std::runtime_error("no parameter service:\n" + log());
    auto future = client.set_parameters({parameter});
    if (rclcpp::spin_until_future_complete(node_, future,
                                           std::chrono::seconds(10)) !=
        rclcpp::FutureReturnCode::SUCCESS)
      throw std::runtime_error("the parameter was not answered:\n" + log());
    return future.get().front();
  }

 private:
  std::string parameters_, log_;
  pid_t child_ = -1;
  int status_ = 0;
  bool exited_ = false;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<CertifyTrajectory>::SharedPtr client_;
};

std::string limitsFile(const std::string &path) {
  return "    limits_yaml: " + quoted(path) + "\n";
}

const std::string kEmpty = "    payload_kg: 0.0\n";
const std::string kOffset = "    payload_offset_m: [0.0, 0.0, 0.05]\n";

/// The arm's inertias, what its payload hangs on and where, as the launch
/// file fills them in. It starts empty.
std::string kukaBody() {
  return "    inertia_yaml: " +
         quoted(std::string(TAT_MODEL_DIR) +
                "/config/kuka_iiwa_pybullet_inertia.yaml") +
         "\n    end_effector_link: lbr_iiwa_link_7\n" + kEmpty + kOffset;
}

/// The arm with a 5 kg tool fixed to its last link, in the URDF.
std::string withTool(std::string urdf) {
  urdf.insert(urdf.rfind("</robot>"),
              "<link name=\"tool\"><inertial><mass value=\"5\"/>"
              "<origin xyz=\"0 0 0.1\" rpy=\"0 0 0\"/>"
              "<inertia ixx=\"0.05\" ixy=\"0\" ixz=\"0\" iyy=\"0.05\" "
              "iyz=\"0\" izz=\"0.02\"/></inertial></link>"
              "<joint name=\"tool_joint\" type=\"fixed\">"
              "<parent link=\"lbr_iiwa_link_7\"/><child link=\"tool\"/>"
              "<origin xyz=\"0 0 0.045\" rpy=\"0 0 0\"/></joint>");
  return urdf;
}

/// A small move from rest to rest, slow enough for the empty arm.
CertifyTrajectory::Request slowMove(const std::string &joint_prefix) {
  CertifyTrajectory::Request request;
  request.payload_kg = 0.0;
  request.retime = false;
  for (int axis = 1; axis <= 7; ++axis)
    request.trajectory.joint_names.push_back(joint_prefix +
                                             std::to_string(axis));
  for (int second : {0, 1, 2}) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {0.1 * second, 0.3, 0.0, -1.2, 0.0, 1.0, 0.0};
    point.velocities.assign(7, 0.0);
    point.accelerations.assign(7, 0.0);
    point.time_from_start.sec = second;
    request.trajectory.points.push_back(point);
  }
  return request;
}

}  // namespace

TEST(Service, CertifiesTheArmItsLimitsAreFor) {
  Service service(kukaUrdf(), limitsFile(kukaLimits()) + kukaBody());
  ASSERT_TRUE(service.ready()) << service.log();
  const auto response = service.ask(slowMove("lbr_iiwa_joint_"));
  EXPECT_TRUE(response.certified) << response.message;
  EXPECT_EQ(response.torque_limit_nm,
            (std::vector<double>{176, 176, 110, 110, 110, 40, 40}));
}

/// A second arm: a UR5 with 3 kg. Its joints are sent in alphabetical
/// order, as joint_state_broadcaster publishes them, which is not the
/// order they have on the arm. The limits it is held to are Universal
/// Robots', written down again here.
TEST(Service, CertifiesAUr5WithThreeKilogramsByItsOwnLimits) {
  const std::string share = TAT_MODEL_DIR;
  const std::string urdf = read(share + "/models/ur5/ur5.urdf");
  const std::string load =
      "    inertia_yaml: urdf\n    end_effector_link: tool0\n"
      "    payload_kg: 3.0\n" + kOffset;
  {
    Service wrong(urdf, limitsFile(kukaLimits()) + load);
    EXPECT_FALSE(wrong.ready()) << "a UR5 with the KUKA's limits started";
  }
  Service service(urdf, limitsFile(share + "/config/ur5_limits.yaml") + load);
  ASSERT_TRUE(service.ready()) << service.log();

  const std::vector<std::pair<std::string, double>> own = {
      {"elbow_joint", 150},   {"shoulder_lift_joint", 150},
      {"shoulder_pan_joint", 150}, {"wrist_1_joint", 28},
      {"wrist_2_joint", 28},  {"wrist_3_joint", 28}};
  CertifyTrajectory::Request request;
  for (const auto &[joint, limit] : own)
    request.trajectory.joint_names.push_back(joint);
  for (const std::vector<double> &positions :
       {std::vector<double>{1.8, -1.6, 0.0, -1.8, -1.57, 0.0},
        std::vector<double>{1.1, -1.0, 0.7, -1.5, -1.2, 0.5},
        std::vector<double>{0.4, -0.4, 1.4, -1.2, -0.8, 1.0}}) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = positions;
    request.trajectory.points.push_back(point);
  }
  const auto planned = service.ask(request);
  ASSERT_TRUE(planned.certified) << planned.message;
  ASSERT_TRUE(planned.certified_retimed);
  ASSERT_EQ(planned.joint_names.size(), own.size());
  for (std::size_t axis = 0; axis < own.size(); ++axis) {
    const auto limit = std::find_if(own.begin(), own.end(), [&](const auto &o) {
      return o.first == planned.joint_names[axis];
    });
    ASSERT_NE(limit, own.end()) << planned.joint_names[axis];
    EXPECT_EQ(planned.torque_limit_nm[axis], limit->second) << limit->first;
    EXPECT_LE(planned.peak_torque_nm[axis], limit->second) << limit->first;
  }

  // The timing it gave passes as it is. Run half as fast again, it is over
  // a limit that is this arm's, on a joint that is this arm's.
  request.trajectory = planned.retimed;
  request.retime = false;
  EXPECT_TRUE(service.ask(request).certified);
  constexpr double faster = 1.5;
  for (auto &point : request.trajectory.points) {
    const auto time =
        rclcpp::Duration(point.time_from_start).seconds() / faster;
    point.time_from_start = rclcpp::Duration::from_seconds(time);
    for (double &velocity : point.velocities) velocity *= faster;
    for (double &acceleration : point.accelerations)
      acceleration *= faster * faster;
  }
  const auto refused = service.ask(request);
  EXPECT_FALSE(refused.certified);
  ASSERT_FALSE(refused.first_violations.empty());
  bool torque_seen = false;
  for (const auto &violation : refused.first_violations) {
    const auto limit = std::find_if(own.begin(), own.end(), [&](const auto &o) {
      return o.first == violation.joint;
    });
    ASSERT_NE(limit, own.end()) << violation.joint;
    if (violation.kind == "torque") {
      torque_seen = true;
      EXPECT_EQ(violation.limit, limit->second) << violation.joint;
    } else {
      EXPECT_EQ(violation.kind, "speed");
      EXPECT_NEAR(violation.limit, M_PI, 1e-6) << violation.joint;
    }
  }
  EXPECT_TRUE(torque_seen) << refused.message;
}

/// The shipped configuration names no arm, so on its own it is not enough
/// to start with: there are no KUKA limits to fall back to.
TEST(Service, DoesNotStartWithoutLimits) {
  Service service(kukaUrdf(), kukaBody());
  ASSERT_FALSE(service.ready());
  EXPECT_TRUE(service.failed());
  EXPECT_NE(service.log().find("no limits"), std::string::npos)
      << service.log();
}

/// Without a word about inertias the node used the URDF's, which on this
/// arm are not the ones it is certified with.
TEST(Service, DoesNotStartWithoutAnInertiaSource) {
  for (const std::string &extra :
       {std::string(), std::string("    inertia_yaml: \"\"\n")}) {
    Service service(kukaUrdf(),
                    limitsFile(kukaLimits()) +
                        "    end_effector_link: lbr_iiwa_link_7\n" + kEmpty +
                        kOffset + extra);
    ASSERT_FALSE(service.ready());
    EXPECT_TRUE(service.failed());
    EXPECT_NE(service.log().find("inertia_yaml"), std::string::npos)
        << service.log();
  }
}

TEST(Service, RefusesAPayloadWithNowhereToHangIt) {
  Service service(kukaUrdf(), limitsFile(kukaLimits()) +
                                  "    inertia_yaml: urdf\n"
                                  "    payload_kg: 0.0\n" + kOffset);
  ASSERT_TRUE(service.ready()) << service.log();
  auto request = slowMove("lbr_iiwa_joint_");
  EXPECT_TRUE(service.ask(request).certified);
  request.payload_kg = 2.0;
  const auto response = service.ask(request);
  EXPECT_FALSE(response.certified);
  EXPECT_NE(response.message.find("end_effector_link"), std::string::npos)
      << response.message;
}

/// The shipped configuration says nothing about a load, because it is for
/// any arm: 7 kg at 50 mm used to be in it.
TEST(Service, RefusesALoadNobodyDescribed) {
  const std::string arm =
      limitsFile(kukaLimits()) +
      "    inertia_yaml: urdf\n    end_effector_link: lbr_iiwa_link_7\n";
  for (const auto &[load, word] : std::vector<std::pair<std::string,
                                                         std::string>>{
           {kOffset, "payload_kg"},
           {"    payload_kg: 2.0\n", "payload_offset_m"}}) {
    Service service(kukaUrdf(), arm + load);
    ASSERT_FALSE(service.ready()) << load;
    EXPECT_TRUE(service.failed());
    EXPECT_NE(service.log().find(word), std::string::npos) << service.log();
  }

  // Started empty, it takes neither a request's load nor a new default.
  Service service(kukaUrdf(), arm + kEmpty);
  ASSERT_TRUE(service.ready()) << service.log();
  auto request = slowMove("lbr_iiwa_joint_");
  EXPECT_TRUE(service.ask(request).certified);
  const auto result = service.set(rclcpp::Parameter("payload_kg", 2.0));
  EXPECT_FALSE(result.successful);
  EXPECT_NE(result.reason.find("payload_offset_m"), std::string::npos)
      << result.reason;
  request.payload_kg = 2.0;
  const auto response = service.ask(request);
  EXPECT_FALSE(response.certified);
  EXPECT_NE(response.message.find("payload_offset_m"), std::string::npos)
      << response.message;
}

/// When, which joint and how much. The joints are sent in the opposite
/// order, so a joint picked by its place in the message comes out wrong.
TEST(Service, SaysWhereALimitIsFirstExceeded) {
  Service service(kukaUrdf(), limitsFile(kukaLimits()) + kukaBody());
  ASSERT_TRUE(service.ready()) << service.log();
  auto request = slowMove("lbr_iiwa_joint_");
  EXPECT_TRUE(service.ask(request).first_violations.empty());

  // Joint 3 swings through 1.5 rad in the second second: at its limit of
  // 1.75 rad/s after a while, and over it until it slows down.
  request.trajectory.points[2].positions[2] = 1.5;
  auto &joints = request.trajectory.joint_names;
  std::reverse(joints.begin(), joints.end());
  for (auto &point : request.trajectory.points)
    for (auto *field : {&point.positions, &point.velocities,
                        &point.accelerations})
      std::reverse(field->begin(), field->end());
  auto response = service.ask(request);
  EXPECT_FALSE(response.certified);
  ASSERT_EQ(response.first_violations.size(), 1u) << response.message;
  const auto speed = response.first_violations.front();
  EXPECT_EQ(speed.kind, "speed");
  EXPECT_EQ(speed.joint, "lbr_iiwa_joint_3");
  EXPECT_NEAR(speed.limit, 1.75, 0.05);
  // Rest to rest in a second, a quintic turns at 1.5 * 30 x^2 (1 - x)^2.
  const auto turning = [](double x) {
    return 1.5 * 30.0 * x * x * (1.0 - x) * (1.0 - x);
  };
  const double x = speed.time_from_start_sec - 1.0;
  EXPECT_NEAR(speed.value, turning(x), 1e-6);
  EXPECT_GT(speed.value, speed.limit);
  EXPECT_LE(turning(x - 1.01e-4), speed.limit);
  EXPECT_NEAR(speed.excess, speed.value - speed.limit, 1e-12);
  EXPECT_NE(response.message.find("lbr_iiwa_joint_3"), std::string::npos)
      << response.message;

  // The same swing in a tenth of the time: torque goes first, being
  // needed to start, and speed after it.
  request.trajectory.points[2].time_from_start.sec = 1;
  request.trajectory.points[2].time_from_start.nanosec = 100000000;
  response = service.ask(request);
  ASSERT_EQ(response.first_violations.size(), 2u) << response.message;
  EXPECT_EQ(response.first_violations[0].kind, "torque");
  EXPECT_EQ(response.first_violations[1].kind, "speed");
  EXPECT_LT(response.first_violations[0].time_from_start_sec,
            response.first_violations[1].time_from_start_sec);
  for (const auto &violation : response.first_violations) {
    EXPECT_GT(violation.time_from_start_sec, 1.0);
    EXPECT_LT(violation.time_from_start_sec, 1.1);
    EXPECT_NEAR(violation.excess, std::abs(violation.value) - violation.limit,
                1e-9);
    EXPECT_GT(violation.excess, 0.0);
  }

  // Positions alone: a straight line, and joint 3 sets off at a bend.
  request.trajectory.points[2].time_from_start.sec = 2;
  request.trajectory.points[2].time_from_start.nanosec = 0;
  for (auto &point : request.trajectory.points) {
    point.velocities.clear();
    point.accelerations.clear();
  }
  response = service.ask(request);
  ASSERT_FALSE(response.first_violations.empty()) << response.message;
  const auto &step = response.first_violations.front();
  EXPECT_EQ(step.kind, "velocity_step");
  EXPECT_EQ(step.joint, "lbr_iiwa_joint_3");
  EXPECT_DOUBLE_EQ(step.time_from_start_sec, 1.0);
  EXPECT_NEAR(step.value, 1.5, 1e-9);
}

/// The node's tolerance decides what is over, for the list as for the
/// verdict.
TEST(Service, SaysNothingIsExceededExactlyWhenItCertifies) {
  auto request = slowMove("lbr_iiwa_joint_");
  request.trajectory.points[2].positions[2] = 0.95;  // peaks 2 % over
  for (const auto &[tolerance, passes] :
       std::vector<std::pair<std::string, bool>>{{"0.0", false},
                                                 {"0.1", true}}) {
    Service service(kukaUrdf(), limitsFile(kukaLimits()) + kukaBody() +
                                    "    tolerance: " + tolerance + "\n");
    ASSERT_TRUE(service.ready()) << service.log();
    const auto response = service.ask(request);
    EXPECT_EQ(response.certified, passes) << response.message;
    EXPECT_EQ(response.first_violations.empty(), passes);
  }
}

/// A retiming it certifies, sent back to be judged as given, passes.
TEST(Service, StandsByTheRetimingItCertified) {
  Service service(kukaUrdf(), limitsFile(kukaLimits()) + kukaBody());
  ASSERT_TRUE(service.ready()) << service.log();
  for (const auto &path : overSpeedPaths()) {
    CertifyTrajectory::Request request;
    request.payload_kg = path.payload_kg;
    request.retime = true;
    request.trajectory.joint_names = slowMove("lbr_iiwa_joint_").trajectory.joint_names;
    for (const auto &waypoint : path.waypoints) {
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions = waypoint;
      request.trajectory.points.push_back(point);
    }
    const auto timed = service.ask(request);
    EXPECT_TRUE(timed.certified) << path.name << ": " << timed.message;
    EXPECT_TRUE(timed.first_violations_retimed.empty());
    EXPECT_GT(timed.max_velocity_fraction_retimed, 0.9) << path.name;
    EXPECT_LE(timed.max_velocity_fraction_retimed, 1.0) << path.name;
    request.trajectory = timed.retimed;
    request.retime = false;
    const auto judged = service.ask(request);
    EXPECT_TRUE(judged.certified) << path.name << ": " << judged.message;
  }
}

/// The range is what the service itself would say, mass by mass.
TEST(Service, SaysHowMuchTheArmCouldCarry) {
  for (const std::string tolerance : {"0.0", "0.1"}) {
    Service service(kukaUrdf(), limitsFile(kukaLimits()) + kukaBody() +
                                    "    tolerance: " + tolerance + "\n");
    ASSERT_TRUE(service.ready()) << service.log();
    auto request = slowMove("lbr_iiwa_joint_");
    EXPECT_EQ(service.ask(request).payload_range_status, "");
    request.payload_range = true;
    const auto response = service.ask(request);
    ASSERT_EQ(response.payload_range_status, "range") << response.message;
    EXPECT_EQ(response.payload_min_kg, 0.0);
    const double most = response.payload_max_kg;
    EXPECT_GT(most, 5.0);
    EXPECT_LT(most, 50.0);
    request.payload_range = false;
    for (const auto &[mass, passes] : std::vector<std::pair<double, bool>>{
             {0.0, true}, {0.5 * most, true}, {most, true},
             {most * (1.0 + 3e-6), false}, {1.5 * most, false}}) {
      request.payload_kg = mass;
      EXPECT_EQ(service.ask(request).certified, passes)
          << mass << " kg of " << most << ", tolerance " << tolerance;
    }
    // Straight up, no load pulls at any joint.
    auto upright = request;
    upright.payload_range = true;
    for (auto &point : upright.trajectory.points) point.positions.assign(7, 0.0);
    const auto unbounded = service.ask(upright);
    EXPECT_EQ(unbounded.payload_range_status, "range") << unbounded.message;
    EXPECT_EQ(unbounded.payload_min_kg, 0.0);
    EXPECT_EQ(unbounded.payload_max_kg,
              std::numeric_limits<double>::infinity());
    // Points without accelerations are judged with derived ones as well.
    request.payload_range = true;
    request.payload_kg = 0.0;
    for (auto &point : request.trajectory.points) point.accelerations.clear();
    const auto cubic = service.ask(request);
    ASSERT_EQ(cubic.payload_range_status, "range") << cubic.message;
    request.payload_kg = cubic.payload_max_kg;
    EXPECT_TRUE(service.ask(request).certified);
    request.payload_kg *= 1.0 + 3e-6;
    EXPECT_FALSE(service.ask(request).certified);
  }
}

/// Nothing says where a load would be, so nothing says how heavy.
TEST(Service, HasNoRangeForALoadNobodyDescribed) {
  const std::string link = "    end_effector_link: lbr_iiwa_link_7\n";
  for (const auto &[extra, missing] :
       std::vector<std::pair<std::string, std::string>>{
           {kOffset, "end_effector_link"}, {link, "payload_offset_m"}}) {
    Service service(kukaUrdf(), limitsFile(kukaLimits()) +
                                    "    inertia_yaml: urdf\n" + kEmpty +
                                    extra);
    ASSERT_TRUE(service.ready()) << service.log();
    auto request = slowMove("lbr_iiwa_joint_");
    request.payload_range = true;
    const auto response = service.ask(request);
    EXPECT_TRUE(response.certified) << "the empty arm it asked about passes";
    EXPECT_EQ(response.payload_range_status, "unavailable");
    EXPECT_NE(response.message.find("needs " + missing), std::string::npos)
        << response.message;
  }
}

TEST(Service, SaysWhyThereIsNoRange) {
  Service service(kukaUrdf(), limitsFile(kukaLimits()) + kukaBody());
  ASSERT_TRUE(service.ready()) << service.log();
  auto request = slowMove("lbr_iiwa_joint_");
  request.payload_range = true;
  const auto status = [&service](const CertifyTrajectory::Request &asked) {
    const auto response = service.ask(asked);
    EXPECT_EQ(response.payload_min_kg, 0.0);
    EXPECT_EQ(response.payload_max_kg, 0.0);
    return response.payload_range_status;
  };
  auto fast = request;
  fast.trajectory.points[2].positions[2] = 1.5;
  EXPECT_EQ(status(fast), "over_speed");
  auto stepping = request;
  for (auto &point : stepping.trajectory.points) {
    point.velocities.clear();
    point.accelerations.clear();
  }
  stepping.trajectory.points[2].positions[2] = 0.5;
  EXPECT_EQ(status(stepping), "velocity_step");
  // Shaken so hard that the arm alone is over: 200 rad/s^2 at the shoulder,
  // which only a point can say, so its speed stays inside.
  auto shaken = request;
  for (auto &point : shaken.trajectory.points) point.accelerations[1] = 200.0;
  shaken.trajectory.points[1].time_from_start.sec = 0;
  shaken.trajectory.points[1].time_from_start.nanosec = 20000000;
  shaken.trajectory.points[2].time_from_start.sec = 0;
  shaken.trajectory.points[2].time_from_start.nanosec = 40000000;
  for (auto &point : shaken.trajectory.points)
    point.positions = shaken.trajectory.points[0].positions;
  EXPECT_EQ(status(shaken), "no_payload");
  auto path = request;
  for (auto &point : path.trajectory.points) point.time_from_start.sec = 0;
  EXPECT_EQ(status(path), "unavailable");
  auto backwards = request;
  backwards.trajectory.points[2].time_from_start.sec = 1;
  EXPECT_EQ(status(backwards), "unavailable");
}

/// 5 kg fixed to the flange in the URDF, with either source of inertias:
/// what is fixed to the arm counts, and what it carries comes on top.
TEST(Service, CountsAToolFixedToTheArm) {
  for (const std::string &body :
       {kukaBody(), std::string("    inertia_yaml: urdf\n"
                                "    end_effector_link: lbr_iiwa_link_7\n") +
                        kEmpty + kOffset}) {
    const auto asked = [&body](const std::string &urdf, double payload) {
      Service service(urdf, limitsFile(kukaLimits()) + body);
      if (!service.ready()) throw std::runtime_error(service.log());
      auto request = slowMove("lbr_iiwa_joint_");
      request.payload_kg = payload;
      return service.ask(request).max_utilization_as_given;
    };
    const double bare = asked(kukaUrdf(), 0.0);
    const double tool = asked(withTool(kukaUrdf()), 0.0);
    const double carried = asked(kukaUrdf(), 3.3);
    const double both = asked(withTool(kukaUrdf()), 3.3);
    EXPECT_GT(tool, bare + 0.1) << body;
    EXPECT_GT(carried, bare + 0.05) << body;
    EXPECT_NEAR(both - tool, carried - bare, 0.02) << body;
  }
}

/// The failure this guards against: seven numbers fit any seven axes, so
/// the node came up and certified another arm against KUKA's limits.
TEST(Service, DoesNotStartForAnArmItsLimitsAreNotFor) {
  const std::string other =
      replaced(kukaUrdf(), "lbr_iiwa_joint_", "other_arm_joint_");
  Service service(other, limitsFile(kukaLimits()) + kukaBody());
  if (service.ready()) {
    const auto response = service.ask(slowMove("other_arm_joint_"));
    FAIL() << "the node came up for an arm it has no limits for, and answered "
              "certified="
           << (response.certified ? "true" : "false") << " against "
           << response.torque_limit_nm.front() << " Nm on joint 1";
  }
  EXPECT_TRUE(service.failed()) << "it must say so with its exit code";
  EXPECT_NE(service.log().find("other_arm_joint_1"), std::string::npos)
      << service.log();
}

namespace {
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();
}  // namespace

/// Whatever is not a number is refused in the answer, with nothing
/// judged and nothing retimed from it.
TEST(Service, RefusesWhatIsNotANumber) {
  Service service(kukaUrdf(), limitsFile(kukaLimits()) + kukaBody());
  ASSERT_TRUE(service.ready()) << service.log();
  const auto refused = [&service](const CertifyTrajectory::Request &request,
                                  const std::string &what) {
    const auto response = service.ask(request);
    EXPECT_FALSE(response.certified) << what << ": " << response.message;
    EXPECT_FALSE(response.retimed_available) << what;
    EXPECT_EQ(response.message.rfind("rejected: ", 0), 0u)
        << what << ": " << response.message;
  };
  for (const bool retime : {false, true}) {
    for (const double bad : {kNan, kInf, -kInf}) {
      const std::string value = std::to_string(bad);
      auto request = slowMove("lbr_iiwa_joint_");
      request.retime = retime;
      request.payload_kg = bad;
      refused(request, "payload " + value);
      for (int field = 0; field < 3; ++field) {
        request = slowMove("lbr_iiwa_joint_");
        request.retime = retime;
        auto &point = request.trajectory.points[1];
        (field == 0 ? point.positions
                    : field == 1 ? point.velocities : point.accelerations)[2] =
            bad;
        refused(request, "field " + std::to_string(field) + " " + value);
      }
    }
    // A field only some points carry is not used, but NaN in it still
    // says the message is broken.
    auto request = slowMove("lbr_iiwa_joint_");
    request.retime = retime;
    request.trajectory.points[0].velocities.clear();
    request.trajectory.points[1].velocities[0] = kNan;
    refused(request, "velocity on some points only");
  }
}

/// With and without the controller's interpolation: at the points alone
/// two poses at one instant look like an arm standing still.
TEST(Service, RefusesTimesThatDoNotAdvance) {
  for (const std::string recheck : {"true", "false"}) {
    Service service(kukaUrdf(), limitsFile(kukaLimits()) + kukaBody() +
                                    "    controller_recheck: " + recheck +
                                    "\n");
    ASSERT_TRUE(service.ready()) << service.log();
    const std::vector<std::vector<int>> bad = {
        {0, 1, 1}, {0, 0, 1}, {0, 2, 1}, {0, 1, 0}, {1, 1, 1}};
    for (const auto &seconds : bad) {
      for (const bool retime : {false, true}) {
        auto request = slowMove("lbr_iiwa_joint_");
        request.retime = retime;
        for (int point = 0; point < 3; ++point) {
          request.trajectory.points[point].time_from_start.sec =
              seconds[point];
          request.trajectory.points[point].positions[0] = 1.0 * point;
        }
        const auto response = service.ask(request);
        const std::string what =
            "controller_recheck " + recheck + ", times " +
            std::to_string(seconds[0]) + " " + std::to_string(seconds[1]) +
            " " + std::to_string(seconds[2]) + ": " + response.message;
        EXPECT_FALSE(response.certified) << what;
        EXPECT_FALSE(response.certified_as_given) << what;
        EXPECT_TRUE(response.had_timing) << what;
      }
    }
  }
}

/// A path without timing has no torque, and without a retiming there is
/// nothing left to check. It came back certified.
TEST(Service, DoesNotCertifyWhatItDidNotCheck) {
  Service service(kukaUrdf(), limitsFile(kukaLimits()) + kukaBody());
  ASSERT_TRUE(service.ready()) << service.log();
  auto request = slowMove("lbr_iiwa_joint_");
  for (auto &point : request.trajectory.points) point.time_from_start.sec = 0;
  const auto response = service.ask(request);
  EXPECT_FALSE(response.certified) << response.message;
  EXPECT_FALSE(response.had_timing);
  EXPECT_FALSE(response.retimed_available);
  EXPECT_NE(response.message.find("nothing was checked"), std::string::npos)
      << response.message;
}

/// With a retiming, the retiming is what is judged.
TEST(Service, RetimesAPathWithoutTimingAndGoesByThat) {
  Service service(kukaUrdf(), limitsFile(kukaLimits()) + kukaBody());
  ASSERT_TRUE(service.ready()) << service.log();
  auto request = slowMove("lbr_iiwa_joint_");
  request.retime = true;
  for (auto &point : request.trajectory.points) point.time_from_start.sec = 0;
  const auto response = service.ask(request);
  EXPECT_FALSE(response.had_timing);
  EXPECT_FALSE(response.certified_as_given);
  EXPECT_TRUE(response.retimed_available) << response.message;
  EXPECT_TRUE(response.certified_retimed) << response.message;
  EXPECT_TRUE(response.certified) << response.message;
}

int main(int argc, char **argv) {
  // A domain of its own and nothing beyond this machine: another node of
  // the same name must not be what answers.
  setenv("ROS_DOMAIN_ID", std::to_string(1 + getpid() % 100).c_str(), 1);
  setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
