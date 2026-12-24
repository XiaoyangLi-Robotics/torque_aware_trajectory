// The adapter, loaded the way MoveIt loads it and asked to do its job.
//
// Compiling a pluginlib class proves nothing: the class has to be
// findable by name through the base class MoveIt looks it up by, it has
// to survive initialize() with only a node and a parameter namespace to
// work from, and adapt() has to leave behind a trajectory a controller
// could follow. This test does all three without a move_group, a
// planner or a planning scene, because none of those are what could be
// wrong here.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <utility>
#include <sstream>
#include <cstdarg>
#include <cstdio>
#include <optional>
#include <rcutils/logging.h>
#include <regex>
#include <string>
#include <vector>

#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <srdfdom/model.h>
#include <tat/controller_interpolation.hpp>
#include <tat/torque_checker.hpp>
#include <urdf_parser/urdf_parser.h>

#include "over_speed_paths.hpp"

namespace {

constexpr const char *kPluginName =
    "torque_aware_trajectory_ros/TorqueAwareTimeParameterization";

std::string read(const std::string &path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open " + path);
  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

std::string urdfText() {
  return read(std::string(TAT_MODEL_DIR) + "/models/kuka_iiwa/model.urdf");
}

/// The same text about an arm whose joints have other names: a robot
/// nobody has given limits for.
std::string renamed(std::string text) {
  const std::string from = "lbr_iiwa_joint_", to = "other_arm_joint_";
  for (auto at = text.find(from); at != std::string::npos;
       at = text.find(from, at + to.size()))
    text.replace(at, from.size(), to);
  return text;
}

moveit::core::RobotModelPtr robotModel(bool other_arm = false) {
  const auto named = [other_arm](const std::string &text) {
    return other_arm ? renamed(text) : text;
  };
  const urdf::ModelInterfaceSharedPtr urdf =
      urdf::parseURDF(named(urdfText()));
  if (!urdf) throw std::runtime_error("the URDF did not parse");
  auto srdf = std::make_shared<srdf::Model>();
  if (!srdf->initString(*urdf, named(read(std::string(TAT_PACKAGE_DIR) +
                                          "/config/kuka_iiwa.srdf"))))
    throw std::runtime_error("the SRDF did not parse");
  return std::make_shared<moveit::core::RobotModel>(urdf, srdf);
}

/// A path of a few waypoints with no timing at all, which is what a planner
/// hands back.
std::shared_ptr<robot_trajectory::RobotTrajectory> plannedPath(
    const moveit::core::RobotModelPtr &model,
    const std::vector<std::vector<double>> &waypoints = {
        {0.0, 0.3, 0.0, -1.2, 0.0, 1.0, 0.0},
        {0.4, 0.6, 0.0, -1.0, 0.0, 0.8, 0.0},
        {0.8, 0.9, 0.0, -0.8, 0.0, 0.6, 0.0}}) {
  auto trajectory =
      std::make_shared<robot_trajectory::RobotTrajectory>(model, "manipulator");
  for (const auto &waypoint : waypoints) {
    moveit::core::RobotState state(model);
    state.setToDefaultValues();
    state.setJointGroupPositions("manipulator", waypoint);
    state.update();
    trajectory->addSuffixWayPoint(state, 0.0);
  }
  return trajectory;
}

/// No payload_kg, or an empty payload_offset_m, leaves that one unset.
rclcpp::Node::SharedPtr configuredNode(std::optional<double> payload_kg,
                                       bool placeholder_limits = false,
                                       const std::string &description =
                                           urdfText(),
                                       const std::string &inertia = "urdf",
                                       const std::string &end_effector =
                                           "lbr_iiwa_link_7",
                                       const std::vector<double> &offset = {
                                           0.0, 0.0, 0.05}) {
  const std::vector<double> torque =
      placeholder_limits
          ? std::vector<double>{300.0, 300.0, 300.0, 300.0, 300.0, 300.0, 300.0}
          : std::vector<double>{176.0, 176.0, 110.0, 110.0, 110.0, 40.0, 40.0};
  rclcpp::NodeOptions options;
  std::vector<rclcpp::Parameter> parameters = {
      rclcpp::Parameter("robot_description", description),
      rclcpp::Parameter("inertia_yaml", inertia),
      rclcpp::Parameter("end_effector_link", end_effector),
      rclcpp::Parameter("limits_joint_names",
                        std::vector<std::string>{
                            "lbr_iiwa_joint_1", "lbr_iiwa_joint_2",
                            "lbr_iiwa_joint_3", "lbr_iiwa_joint_4",
                            "lbr_iiwa_joint_5", "lbr_iiwa_joint_6",
                            "lbr_iiwa_joint_7"}),
      rclcpp::Parameter("limits_source", "config/kuka_iiwa_limits.yaml"),
      rclcpp::Parameter("torque_limits_nm", torque),
      rclcpp::Parameter("velocity_limits_rad_s",
                        std::vector<double>{1.71, 1.71, 1.75, 2.27, 2.44, 3.14,
                                            3.14}),
      rclcpp::Parameter("acceleration_limit_rad_s2", 60.0),
  };
  if (payload_kg) parameters.emplace_back("payload_kg", *payload_kg);
  if (!offset.empty()) parameters.emplace_back("payload_offset_m", offset);
  options.parameter_overrides(parameters);
  static int counter = 0;
  return std::make_shared<rclcpp::Node>(
      "adapter_test_" + std::to_string(counter++), options);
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

class Loader {
 public:
  Loader()
      : loader_("moveit_core",
                "planning_interface::PlanningResponseAdapter") {}

  planning_interface::PlanningResponseAdapterPtr load() {
    return loader_.createSharedInstance(kPluginName);
  }

 private:
  pluginlib::ClassLoader<planning_interface::PlanningResponseAdapter> loader_;
};

}  // namespace

TEST(Adapter, IsFindableByTheNameMoveItWouldLookItUpBy) {
  Loader loader;
  planning_interface::PlanningResponseAdapterPtr adapter;
  ASSERT_NO_THROW(adapter = loader.load());
  ASSERT_TRUE(adapter);
  EXPECT_EQ(adapter->getDescription(), "TorqueAwareTimeParameterization");
}

TEST(Adapter, TimesAPlannedPathAndMarksTheResponseSucceeded) {
  Loader loader;
  auto adapter = loader.load();
  adapter->initialize(configuredNode(0.0), "");

  const auto model = robotModel();
  planning_interface::MotionPlanRequest request;
  request.group_name = "manipulator";
  planning_interface::MotionPlanResponse response;
  response.trajectory = plannedPath(model);
  response.error_code = moveit::core::MoveItErrorCode::SUCCESS;

  adapter->adapt(planning_scene::PlanningSceneConstPtr(), request, response);

  EXPECT_EQ(response.error_code.val, moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
      << "the adapter rejected a path it should have been able to time";
  const auto &timed = *response.trajectory;
  // A planner's three waypoints become a sampled trajectory.
  EXPECT_GT(timed.getWayPointCount(), 3u);
  EXPECT_GT(timed.getDuration(), 0.0);
  for (std::size_t point = 0; point + 1 < timed.getWayPointCount(); ++point)
    EXPECT_GT(timed.getWayPointDurationFromStart(point + 1),
              timed.getWayPointDurationFromStart(point));
  // And it carries derivatives, which a planner's output does not: a
  // controller needs them and the stock adapters are there to supply
  // them.
  const moveit::core::RobotState &middle =
      timed.getWayPoint(timed.getWayPointCount() / 2);
  std::vector<double> velocities;
  middle.copyJointGroupVelocities("manipulator", velocities);
  ASSERT_EQ(velocities.size(), 7u);
  double largest = 0.0;
  for (const double value : velocities) largest = std::max(largest, std::abs(value));
  EXPECT_GT(largest, 0.0);
}

TEST(Adapter, TakesLongerOverTheSamePathWhenTheArmIsLoaded) {
  const auto model = robotModel();
  const auto duration_with = [&](double payload_kg) {
    Loader loader;
    auto adapter = loader.load();
    adapter->initialize(configuredNode(payload_kg), "");
    planning_interface::MotionPlanRequest request;
    request.group_name = "manipulator";
    planning_interface::MotionPlanResponse response;
    response.trajectory = plannedPath(model);
    response.error_code = moveit::core::MoveItErrorCode::SUCCESS;
    adapter->adapt(planning_scene::PlanningSceneConstPtr(), request, response);
    EXPECT_EQ(response.error_code.val,
              moveit_msgs::msg::MoveItErrorCodes::SUCCESS);
    return response.trajectory->getDuration();
  };
  // This is the whole point of the adapter. MoveIt's stock time
  // parameterization returns the same timing either way, because
  // velocity and acceleration limits do not know what the arm is
  // holding.
  EXPECT_GT(duration_with(7.0), duration_with(0.0));
}

/// A tool in the URDF, and a payload that is not 0, 2 or 7 kg, each slow
/// the arm down, whichever source its own inertias come from.
TEST(Adapter, CountsAToolFixedToTheArmAndAnyPayload) {
  const auto model = robotModel();
  for (const std::string &inertia :
       {std::string("urdf"),
        std::string(TAT_MODEL_DIR) +
            "/config/kuka_iiwa_pybullet_inertia.yaml"}) {
    const auto duration = [&](const std::string &urdf, double payload_kg) {
      Loader loader;
      auto adapter = loader.load();
      adapter->initialize(configuredNode(payload_kg, false, urdf, inertia), "");
      planning_interface::MotionPlanRequest request;
      request.group_name = "manipulator";
      planning_interface::MotionPlanResponse response;
      response.trajectory = plannedPath(model);
      response.error_code = moveit::core::MoveItErrorCode::SUCCESS;
      adapter->adapt(planning_scene::PlanningSceneConstPtr(), request,
                     response);
      EXPECT_EQ(response.error_code.val,
                moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
          << payload_kg << " kg, inertias from " << inertia;
      return response.trajectory->getDuration();
    };
    const double bare = duration(urdfText(), 0.0);
    EXPECT_GT(duration(withTool(urdfText()), 0.0), bare) << inertia;
    EXPECT_GT(duration(urdfText(), 6.5), bare) << inertia;
  }
}

/// Between the waypoints it hands back too, at full speed and at the half
/// the request asked for. The controller's interpolation is the library's
/// copy, which the demo package holds to the controller's own code.
TEST(Adapter, StaysInsideTheVelocityLimitsBetweenTheWaypoints) {
  const auto model = robotModel();
  const Eigen::VectorXd limits =
      (Eigen::VectorXd(7) << 1.71, 1.71, 1.75, 2.27, 2.44, 3.14, 3.14).finished();
  for (const auto &path : overSpeedPaths())
    for (const double factor : {1.0, 0.5}) {
      Loader loader;
      auto adapter = loader.load();
      adapter->initialize(configuredNode(path.payload_kg), "");
      planning_interface::MotionPlanRequest request;
      request.group_name = "manipulator";
      request.max_velocity_scaling_factor = factor;
      request.max_acceleration_scaling_factor = 1.0;
      planning_interface::MotionPlanResponse response;
      response.trajectory = plannedPath(model, path.waypoints);
      response.error_code = moveit::core::MoveItErrorCode::SUCCESS;
      adapter->adapt(planning_scene::PlanningSceneConstPtr(), request, response);
      EXPECT_EQ(response.error_code.val,
                moveit_msgs::msg::MoveItErrorCodes::SUCCESS);

      const auto &timed = *response.trajectory;
      const int rows = static_cast<int>(timed.getWayPointCount());
      tat::SampledTrajectory w;
      w.times.resize(rows);
      w.positions.resize(rows, 7);
      w.velocities.resize(rows, 7);
      w.accelerations.resize(rows, 7);
      for (int row = 0; row < rows; ++row) {
        w.times(row) = timed.getWayPointDurationFromStart(row);
        std::vector<double> q, v, a;
        timed.getWayPoint(row).copyJointGroupPositions("manipulator", q);
        timed.getWayPoint(row).copyJointGroupVelocities("manipulator", v);
        timed.getWayPoint(row).copyJointGroupAccelerations("manipulator", a);
        for (int axis = 0; axis < 7; ++axis) {
          w.positions(row, axis) = q[axis];
          w.velocities(row, axis) = v[axis];
          w.accelerations(row, axis) = a[axis];
        }
      }
      w.duration = w.times(rows - 1);
      const auto motion =
          tat::controllerMotion(w, tat::probesFor(w, tat::Probing{2e-5, false}));
      const auto over =
          tat::firstOverSpeed(motion.times, motion.velocities, factor * limits);
      EXPECT_FALSE(over) << path.name << " at " << factor << ": axis "
                         << over->axis + 1 << " at " << over->utilization;
    }
}

/// MoveIt has no field for it, so the plugin says it in the log: when,
/// which joint by name, and by how much.
TEST(Adapter, SaysWhereALimitIsFirstExceeded) {
  static std::string said;
  said.clear();
  const auto before = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(
      [](const rcutils_log_location_t *, int, const char *,
         rcutils_time_point_value_t, const char *format, va_list *arguments) {
        char text[4096];
        va_list copy;
        va_copy(copy, *arguments);
        std::vsnprintf(text, sizeof text, format, copy);
        va_end(copy);
        said += std::string(text) + "\n";
      });
  Loader loader;
  auto adapter = loader.load();
  const auto node = configuredNode(7.0);
  // With the rechecks off and a coarse path, the retiming is left 6 % over.
  node->declare_parameter("max_waypoint_spacing_rad", 0.1);
  node->declare_parameter("torque_recheck", false);
  node->declare_parameter("controller_recheck", false);
  adapter->initialize(node, "");
  planning_interface::MotionPlanRequest request;
  request.group_name = "manipulator";
  planning_interface::MotionPlanResponse response;
  response.trajectory = plannedPath(robotModel());
  response.error_code = moveit::core::MoveItErrorCode::SUCCESS;
  adapter->adapt(planning_scene::PlanningSceneConstPtr(), request, response);
  rcutils_logging_set_output_handler(before);

  ASSERT_EQ(response.error_code.val,
            moveit_msgs::msg::MoveItErrorCodes::FAILURE)
      << "nothing was over, so this shows nothing";
  std::smatch found;
  ASSERT_TRUE(std::regex_search(
      said, found,
      std::regex("first over at ([0-9.]+) s: (lbr_iiwa_joint_[1-7]) needs "
                 "(-?[0-9.]+) Nm of ([0-9.]+) Nm, ([0-9.]+) Nm over")))
      << said;
  const double time = std::stod(found[1]);
  EXPECT_GE(time, 0.0);
  EXPECT_LE(time, response.trajectory->getDuration());
  EXPECT_NEAR(std::abs(std::stod(found[3])) - std::stod(found[4]),
              std::stod(found[5]), 2e-3);
}

TEST(Adapter, RefusesToTimeAnythingWhenItsLimitsAreThePlaceholder) {
  Loader loader;
  auto adapter = loader.load();
  adapter->initialize(configuredNode(0.0, /*placeholder_limits=*/true), "");

  const auto model = robotModel();
  planning_interface::MotionPlanRequest request;
  request.group_name = "manipulator";
  planning_interface::MotionPlanResponse response;
  response.trajectory = plannedPath(model);
  response.error_code = moveit::core::MoveItErrorCode::SUCCESS;
  adapter->adapt(planning_scene::PlanningSceneConstPtr(), request, response);

  // Misconfigured is not the same as permissive. An adapter that cannot
  // tell whether a trajectory is within the limits must not let it
  // through as if it had checked.
  EXPECT_EQ(response.error_code.val,
            moveit_msgs::msg::MoveItErrorCodes::FAILURE);
}

/// The same rules as the service: no guessing which inertias the arm has,
/// or what a payload hangs on, how much it is, or where its weight is.
TEST(Adapter, RefusesToTimeWhatItWouldHaveToGuess) {
  const std::vector<rclcpp::Node::SharedPtr> nodes = {
      configuredNode(0.0, false, urdfText(), /*inertia=*/""),
      configuredNode(2.0, false, urdfText(), "urdf", /*end_effector=*/""),
      configuredNode(0.0, false, urdfText(), "urdf", "tool0"),
      configuredNode(std::nullopt),
      configuredNode(2.0, false, urdfText(), "urdf", "lbr_iiwa_link_7", {})};
  Loader loader;
  for (const auto &node : nodes) {
    auto adapter = loader.load();
    adapter->initialize(node, "");
    planning_interface::MotionPlanRequest request;
    request.group_name = "manipulator";
    planning_interface::MotionPlanResponse response;
    response.trajectory = plannedPath(robotModel());
    response.error_code = moveit::core::MoveItErrorCode::SUCCESS;
    adapter->adapt(planning_scene::PlanningSceneConstPtr(), request, response);
    EXPECT_EQ(response.error_code.val,
              moveit_msgs::msg::MoveItErrorCodes::FAILURE)
        << node->get_name();
    EXPECT_EQ(response.trajectory->getWayPointCount(), 3u);
  }
}

/// An arm that started empty, with nothing said about where a load would
/// be, does not take one later.
TEST(Adapter, RefusesAPayloadAtRuntimeWithoutACentreOfMass) {
  Loader loader;
  auto adapter = loader.load();
  const auto node =
      configuredNode(0.0, false, urdfText(), "urdf", "lbr_iiwa_link_7", {});
  adapter->initialize(node, "");
  const auto result = node->set_parameter(rclcpp::Parameter("payload_kg", 2.0));
  EXPECT_FALSE(result.successful);
  EXPECT_NE(result.reason.find("payload_offset_m"), std::string::npos)
      << result.reason;
  EXPECT_DOUBLE_EQ(node->get_parameter("payload_kg").as_double(), 0.0);

  planning_interface::MotionPlanRequest request;
  request.group_name = "manipulator";
  planning_interface::MotionPlanResponse response;
  response.trajectory = plannedPath(robotModel());
  response.error_code = moveit::core::MoveItErrorCode::SUCCESS;
  adapter->adapt(planning_scene::PlanningSceneConstPtr(), request, response);
  EXPECT_EQ(response.error_code.val, moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
      << "the empty arm it was started for";
}

/// A waypoint that is not a number was dropped as a repeat of the one
/// before it, and the rest of the plan came back timed and successful.
TEST(Adapter, RefusesAPlanWithAWaypointThatIsNotANumber) {
  Loader loader;
  auto adapter = loader.load();
  adapter->initialize(configuredNode(0.0), "");
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()}) {
    planning_interface::MotionPlanRequest request;
    request.group_name = "manipulator";
    planning_interface::MotionPlanResponse response;
    response.trajectory = plannedPath(robotModel());
    response.trajectory->getWayPointPtr(1)->setJointGroupPositions(
        "manipulator",
        std::vector<double>{0.4, bad, 0.0, -1.0, 0.0, 0.8, 0.0});
    response.error_code = moveit::core::MoveItErrorCode::SUCCESS;
    adapter->adapt(planning_scene::PlanningSceneConstPtr(), request, response);
    EXPECT_EQ(response.error_code.val,
              moveit_msgs::msg::MoveItErrorCodes::FAILURE)
        << bad;
    EXPECT_EQ(response.trajectory->getWayPointCount(), 3u);
  }
}

/// A second arm: a UR5 with 3 kg, six joints and its flange on a fixed
/// link. The plan it hands back is judged here against Universal Robots'
/// numbers, written down again, not against what the plugin was given.
/// The file that holds them is read by the plugin, and the KUKA's beside
/// it is refused. The first motion is held back by a 150 Nm joint. The
/// second is held back by a wrist: the same load half a metre out, and
/// only the wrist turning.
TEST(Adapter, TimesAUr5WithThreeKilogramsByItsOwnLimits) {
  const std::string share = TAT_MODEL_DIR;
  const std::string description = read(share + "/models/ur5/ur5.urdf");
  const auto urdf = urdf::parseURDF(description);
  ASSERT_TRUE(urdf);
  auto srdf = std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(
      *urdf, "<robot name=\"ur5\"><group name=\"manipulator\"><chain "
             "base_link=\"base_link\" tip_link=\"tool0\"/></group></robot>"));
  const auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  const std::vector<std::vector<double>> reach = {
      {0.0, -1.6, 1.8, -1.8, -1.57, 0.0},
      {0.7, -1.0, 1.1, -1.5, -1.2, 0.5},
      {1.4, -0.4, 0.4, -1.2, -0.8, 1.0}};
  Loader loader;
  static int counter = 0;
  const auto timed = [&](const std::string &limits, double payload_kg,
                         const std::vector<std::vector<double>> &path,
                         double offset) {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
        {rclcpp::Parameter("robot_description", description),
         rclcpp::Parameter("limits_yaml", share + "/config/" + limits),
         rclcpp::Parameter("inertia_yaml", "urdf"),
         rclcpp::Parameter("end_effector_link", "tool0"),
         rclcpp::Parameter("payload_kg", payload_kg),
         rclcpp::Parameter("payload_offset_m",
                           std::vector<double>{0.0, 0.0, offset}),
         rclcpp::Parameter("acceleration_limit_rad_s2", 60.0)});
    auto adapter = loader.load();
    adapter->initialize(std::make_shared<rclcpp::Node>(
                            "ur5_test_" + std::to_string(counter++), options),
                        "");
    planning_interface::MotionPlanRequest request;
    request.group_name = "manipulator";
    planning_interface::MotionPlanResponse response;
    response.trajectory = plannedPath(model, path);
    response.error_code = moveit::core::MoveItErrorCode::SUCCESS;
    adapter->adapt(planning_scene::PlanningSceneConstPtr(), request,
                   response);
    return response;
  };

  EXPECT_EQ(timed("kuka_iiwa_limits.yaml", 3.0, reach, 0.05).error_code.val,
            moveit_msgs::msg::MoveItErrorCodes::FAILURE);
  const auto loaded = timed("ur5_limits.yaml", 3.0, reach, 0.05);
  const auto empty = timed("ur5_limits.yaml", 0.0, reach, 0.05);
  ASSERT_EQ(loaded.error_code.val, moveit_msgs::msg::MoveItErrorCodes::SUCCESS);
  ASSERT_EQ(empty.error_code.val, moveit_msgs::msg::MoveItErrorCodes::SUCCESS);
  EXPECT_GT(loaded.trajectory->getDuration(), empty.trajectory->getDuration());

  const std::vector<std::string> joints = {
      "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
      "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};
  const Eigen::VectorXd torque =
      (Eigen::VectorXd(6) << 150, 150, 150, 28, 28, 28).finished();
  const Eigen::VectorXd speed = Eigen::VectorXd::Constant(6, M_PI);
  // The largest share of each joint's torque limit on what the controller
  // executes, having checked that none of them, nor of the speed, is over.
  const auto shares = [&](const robot_trajectory::RobotTrajectory &plan,
                          double offset) -> Eigen::VectorXd {
    const auto arm = tat::RobotModel::fromXml(
        description,
        tat::Limits::checked(joints, speed, torque, "Universal Robots"),
        {3.0, "tool0", {0.0, 0.0, offset}});
    const int points = static_cast<int>(plan.getWayPointCount());
    tat::SampledTrajectory waypoints;
    waypoints.times.resize(points);
    for (auto *field : {&waypoints.positions, &waypoints.velocities,
                        &waypoints.accelerations})
      field->resize(points, 6);
    for (int row = 0; row < points; ++row) {
      const auto &state = plan.getWayPoint(row);
      waypoints.times[row] = plan.getWayPointDurationFromStart(row);
      for (int axis = 0; axis < 6; ++axis) {
        const std::string &joint = joints[axis];
        waypoints.positions(row, axis) = state.getVariablePosition(joint);
        waypoints.velocities(row, axis) = state.getVariableVelocity(joint);
        waypoints.accelerations(row, axis) =
            state.getVariableAcceleration(joint);
      }
    }
    const auto motion = tat::controllerMotion(
        waypoints, tat::probesFor(waypoints, tat::Probing{1e-4, false}));
    EXPECT_LE(tat::maxVelocityFraction(motion.velocities, speed), 1.0);
    Eigen::VectorXd share = Eigen::VectorXd::Zero(6);
    for (int row = 0; row < motion.positions.rows(); ++row)
      share = share.cwiseMax(
          arm.inverseDynamics(motion.positions.row(row).transpose(),
                              motion.velocities.row(row).transpose(),
                              motion.accelerations.row(row).transpose())
              .cwiseAbs()
              .cwiseQuotient(torque));
    EXPECT_LE(share.maxCoeff(), 1.0) << share.transpose();
    return share;
  };
  const Eigen::VectorXd reaching = shares(*loaded.trajectory, 0.05);
  EXPECT_GT(reaching.head(3).maxCoeff(), 0.9) << reaching.transpose();

  const auto flick = timed("ur5_limits.yaml", 3.0,
                           {{0.0, -1.6, 1.8, -1.8, -1.57, 0.0},
                            {0.0, -1.6, 1.8, -1.3, -1.57, 0.0},
                            {0.0, -1.6, 1.8, -0.8, -1.57, 0.0}},
                           0.5);
  ASSERT_EQ(flick.error_code.val, moveit_msgs::msg::MoveItErrorCodes::SUCCESS);
  const Eigen::VectorXd flicking = shares(*flick.trajectory, 0.5);
  EXPECT_GT(flicking.tail(3).maxCoeff(), 0.9) << flicking.transpose();
}

/// The plugin's half of the rule that limits belong to named joints:
/// The plugin's half of the rule that limits belong to named joints:
/// a plan for an arm it was given no limits for is refused, not timed
/// against somebody else's.
TEST(Adapter, RefusesToTimeAnArmItsLimitsAreNotFor) {
  Loader loader;
  auto adapter = loader.load();
  adapter->initialize(configuredNode(0.0, false, renamed(urdfText())), "");

  planning_interface::MotionPlanRequest request;
  request.group_name = "manipulator";
  planning_interface::MotionPlanResponse response;
  response.trajectory = plannedPath(robotModel(/*other_arm=*/true));
  response.error_code = moveit::core::MoveItErrorCode::SUCCESS;
  adapter->adapt(planning_scene::PlanningSceneConstPtr(), request, response);

  EXPECT_EQ(response.error_code.val,
            moveit_msgs::msg::MoveItErrorCodes::FAILURE)
      << "KUKA's limits timed another arm's plan";
  EXPECT_EQ(response.trajectory->getWayPointCount(), 3u)
      << "a refused plan must be left as it was";
}

TEST(Adapter, LeavesAFailedPlanAlone) {
  Loader loader;
  auto adapter = loader.load();
  adapter->initialize(configuredNode(0.0), "");
  planning_interface::MotionPlanRequest request;
  request.group_name = "manipulator";
  planning_interface::MotionPlanResponse response;
  response.error_code = moveit::core::MoveItErrorCode(
      moveit_msgs::msg::MoveItErrorCodes::PLANNING_FAILED);
  // No trajectory at all, which is what a failed plan looks like.
  EXPECT_NO_THROW(adapter->adapt(planning_scene::PlanningSceneConstPtr(),
                                 request, response));
  EXPECT_EQ(response.error_code.val,
            moveit_msgs::msg::MoveItErrorCodes::PLANNING_FAILED)
      << "a planning failure must not be reported as a timing failure";
}

/// The request carries the caller's speed limit and the adapter has to
/// honour it. A MoveGroupInterface user who says half speed and gets
/// full speed has no way to tell from the response.
TEST(Adapter, HonoursTheRequestsVelocityScalingFactor) {
  Loader loader;
  const auto model = robotModel();

  const auto timeAt = [&](double velocity_factor) {
    auto adapter = loader.load();
    adapter->initialize(configuredNode(0.0), "");
    planning_interface::MotionPlanRequest request;
    request.group_name = "manipulator";
    request.max_velocity_scaling_factor = velocity_factor;
    request.max_acceleration_scaling_factor = 1.0;
    planning_interface::MotionPlanResponse response;
    response.trajectory = plannedPath(model);
    response.error_code = moveit::core::MoveItErrorCode::SUCCESS;
    adapter->adapt(planning_scene::PlanningSceneConstPtr(), request, response);
    EXPECT_EQ(response.error_code.val,
              moveit_msgs::msg::MoveItErrorCodes::SUCCESS);
    double fastest = 0.0;
    for (std::size_t point = 0; point < response.trajectory->getWayPointCount();
         ++point) {
      std::vector<double> velocities;
      response.trajectory->getWayPoint(point).copyJointGroupVelocities(
          "manipulator", velocities);
      for (double value : velocities)
        fastest = std::max(fastest, std::abs(value));
    }
    return std::pair<double, double>{response.trajectory->getDuration(),
                                     fastest};
  };

  const auto full = timeAt(1.0);
  const auto half = timeAt(0.5);
  EXPECT_GT(half.first, full.first) << "half speed was not slower";
  // Not merely slower: no faster than half of what full speed used.
  EXPECT_LE(half.second, 0.5 * full.second + 1e-6);
}

/// A factor outside (0, 1] is a mistake in the request, and MoveIt's
/// own adapters warn and carry on at 1.0 rather than refuse the plan.
TEST(Adapter, TreatsAnOutOfRangeScalingFactorAsFullSpeed) {
  Loader loader;
  auto adapter = loader.load();
  adapter->initialize(configuredNode(0.0), "");

  const auto model = robotModel();
  planning_interface::MotionPlanRequest request;
  request.group_name = "manipulator";
  request.max_velocity_scaling_factor = 0.0;
  request.max_acceleration_scaling_factor = 7.0;
  planning_interface::MotionPlanResponse response;
  response.trajectory = plannedPath(model);
  response.error_code = moveit::core::MoveItErrorCode::SUCCESS;

  adapter->adapt(planning_scene::PlanningSceneConstPtr(), request, response);
  EXPECT_EQ(response.error_code.val,
            moveit_msgs::msg::MoveItErrorCodes::SUCCESS);
  EXPECT_GT(response.trajectory->getDuration(), 0.0);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
