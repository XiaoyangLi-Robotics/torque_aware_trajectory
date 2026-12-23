// The certify_trajectory service as a user gets it: the installed node,
// started as a process with a parameter file, and asked over ROS.
//
// test_certification covers the class both entry points share. This
// covers what is only in the node: whether it starts at all, and what it
// does to a request before and after the class sees it.
#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <fstream>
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
  Service service(kukaUrdf(), limitsFile(kukaLimits()));
  ASSERT_TRUE(service.ready()) << service.log();
  const auto response = service.ask(slowMove("lbr_iiwa_joint_"));
  EXPECT_TRUE(response.certified) << response.message;
  EXPECT_EQ(response.torque_limit_nm,
            (std::vector<double>{176, 176, 110, 110, 110, 40, 40}));
}

/// The shipped configuration names no arm, so on its own it is not enough
/// to start with: there are no KUKA limits to fall back to.
TEST(Service, DoesNotStartWithoutLimits) {
  Service service(kukaUrdf(), "");
  ASSERT_FALSE(service.ready());
  EXPECT_TRUE(service.failed());
  EXPECT_NE(service.log().find("no limits"), std::string::npos)
      << service.log();
}

/// The failure this guards against: seven numbers fit any seven axes, so
/// the node came up and certified another arm against KUKA's limits.
TEST(Service, DoesNotStartForAnArmItsLimitsAreNotFor) {
  const std::string other =
      replaced(kukaUrdf(), "lbr_iiwa_joint_", "other_arm_joint_");
  Service service(other, limitsFile(kukaLimits()));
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
