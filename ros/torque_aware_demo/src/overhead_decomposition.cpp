// Where the plugin's floor of about 3.4 % over TOTG comes from, when
// torque does not bind (docs/followup_results.md, section 3): is it the
// time-rescaling loop ported from the prototype, whose median slowdown
// over the 180 recorded trials is 2.8 %?
//
// For each held-out test query, at each acceleration limit of the grid
// and at 0 and 7 kg, the plugin's duration over TOTG's is split into the
// factors the certifier applies in turn, all on the same path:
//
//   TOPP-RA's own answer / TOTG
//   x the rescaling loop (velocity and acceleration, at the samples)
//   x the waypoint torque recheck
//   x the controller recheck
//
// The planning helpers are copies of derating_experiment.cpp's.
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>
#include <vector>

#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <ompl/util/RandomNumbers.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <torque_aware_trajectory_ros/certification.hpp>

#include "torque_aware_demo/demo_scene.hpp"

namespace {

using torque_aware_demo::Query;
using torque_aware_demo::Scenario;
using torque_aware_demo::Scene;
using Adapter = planning_interface::PlanningResponseAdapter;
using Certification = torque_aware_trajectory_ros::Certification;

constexpr const char *kGroup = "manipulator";
constexpr double kModelAcceleration = 60.0;  // joint_limits.yaml
const std::vector<double> kAccelerations{10.0, 20.0, 40.0, 60.0};
const std::vector<double> kPayloads{0.0, 7.0};

planning_interface::MotionPlanRequest requestFor(
    const moveit::core::RobotModelConstPtr &model, const Query &query,
    double planning_time, int attempts) {
  planning_interface::MotionPlanRequest request;
  request.group_name = kGroup;
  request.allowed_planning_time = planning_time;
  request.num_planning_attempts = attempts;
  request.max_velocity_scaling_factor = 1.0;
  request.max_acceleration_scaling_factor = 1.0;

  moveit::core::RobotState start(model);
  start.setToDefaultValues();
  const moveit::core::JointModelGroup *group = model->getJointModelGroup(kGroup);
  std::vector<double> values(query.start.data(),
                             query.start.data() + query.start.size());
  start.setJointGroupPositions(group, values);
  start.update();
  moveit::core::robotStateToRobotStateMsg(start, request.start_state);

  moveit::core::RobotState goal(start);
  std::vector<double> goal_values(query.goal.data(),
                                  query.goal.data() + query.goal.size());
  goal.setJointGroupPositions(group, goal_values);
  goal.update();
  moveit_msgs::msg::Constraints goal_constraint;
  const std::vector<std::string> &names = group->getActiveJointModelNames();
  for (std::size_t axis = 0; axis < names.size(); ++axis) {
    moveit_msgs::msg::JointConstraint joint;
    joint.joint_name = names[axis];
    joint.position = goal.getVariablePosition(names[axis]);
    joint.tolerance_above = 1e-4;
    joint.tolerance_below = 1e-4;
    joint.weight = 1.0;
    goal_constraint.joint_constraints.push_back(joint);
  }
  request.goal_constraints.push_back(goal_constraint);
  return request;
}

/// One planned path, with what it needs to be timed again.
struct Planned {
  Query query;
  bool ok = false;
  int points = 0;
  planning_scene::PlanningScenePtr scene;
  planning_interface::MotionPlanRequest request;
  planning_interface::MotionPlanResponse response;
};

std::vector<Planned> planAll(const Scene &scene,
                             const std::vector<Query> &queries,
                             const moveit::core::RobotModelPtr &model,
                             planning_pipeline::PlanningPipeline &pipeline,
                             double planning_time, int attempts,
                             const rclcpp::Logger &log) {
  std::vector<Planned> out;
  for (const Scenario &scenario : scene.scenarios) {
    auto planning_scene = std::make_shared<planning_scene::PlanningScene>(model);
    torque_aware_demo::applyScenario(*planning_scene, scene, scenario);
    for (const Query &query : queries) {
      if (query.scenario != scenario.name) continue;
      Planned planned;
      planned.query = query;
      planned.scene = planning_scene;
      planned.request = requestFor(model, query, planning_time, attempts);
      const bool found =
          pipeline.generatePlan(planning_scene, planned.request, planned.response);
      planned.ok = found && planned.response.error_code &&
                   planned.response.trajectory &&
                   !planned.response.trajectory->empty();
      if (planned.ok)
        planned.points =
            static_cast<int>(planned.response.trajectory->getWayPointCount());
      else
        RCLCPP_WARN(log, "%s trial %d: no plan", scenario.name.c_str(),
                    query.trial);
      out.push_back(std::move(planned));
    }
  }
  return out;
}


/// Run an adapter with acceleration scaling a/60.
planning_interface::MotionPlanResponse run(const Adapter &adapter, const Planned &p,
                                           double acceleration) {
  auto request = p.request;
  request.max_acceleration_scaling_factor = acceleration / kModelAcceleration;
  planning_interface::MotionPlanResponse response;
  response.trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(
      *p.response.trajectory, true);
  response.error_code = p.response.error_code;
  response.planner_id = p.response.planner_id;
  adapter.adapt(p.scene, request, response);
  return response;
}

/// The planned path in the model's joint order, as the adapter builds it.
Eigen::MatrixXd pathOf(const robot_trajectory::RobotTrajectory &trajectory,
                       const Certification &certifier) {
  const moveit::core::JointModelGroup *group = trajectory.getGroup();
  const std::vector<std::string> &names = group->getActiveJointModelNames();
  Eigen::MatrixXd path(static_cast<int>(trajectory.getWayPointCount()),
                       static_cast<int>(names.size()));
  std::vector<double> values;
  for (std::size_t row = 0; row < trajectory.getWayPointCount(); ++row) {
    trajectory.getWayPoint(row).copyJointGroupPositions(group, values);
    for (std::size_t axis = 0; axis < values.size(); ++axis)
      path(static_cast<int>(row), static_cast<int>(axis)) = values[axis];
  }
  return certifier.reorder(names, path);
}

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.allow_undeclared_parameters(true);
  auto node = std::make_shared<rclcpp::Node>("overhead_decomposition", options);
  const rclcpp::Logger log = node->get_logger();
  try {
    const auto parameter = [&node](const std::string &name, auto fallback) {
      using T = decltype(fallback);
      if (!node->has_parameter(name)) node->declare_parameter<T>(name, fallback);
      return node->get_parameter(name).get_value<T>();
    };
    const std::string scenarios_yaml = parameter("scenarios_yaml", std::string());
    const std::string queries_yaml = parameter("queries_yaml", std::string());
    const std::filesystem::path output_dir(parameter("output_dir", std::string()));
    const std::string run_tag = parameter("run_tag", std::string("run"));
    const double planning_time = parameter("allowed_planning_time", 5.0);
    const int attempts = static_cast<int>(parameter("planning_attempts", 1L));
    const long seed = parameter("ompl_seed", 20261212L);

    ompl::RNG::setSeed(static_cast<std::uint32_t>(seed));
    std::filesystem::create_directories(output_dir);
    const Scene scene = torque_aware_demo::loadScene(scenarios_yaml);
    const std::vector<Query> queries = torque_aware_demo::loadQueries(queries_yaml);

    robot_model_loader::RobotModelLoader loader(node, "robot_description");
    const moveit::core::RobotModelPtr model = loader.getModel();
    if (!model) throw std::runtime_error("no robot model");
    Certification certifier(Certification::Parameters::declare(node, "torque_aware"));
    auto pipeline = std::make_shared<planning_pipeline::PlanningPipeline>(
        model, node, "ompl_raw");
    pluginlib::ClassLoader<Adapter> adapters(
        "moveit_core", "planning_interface::PlanningResponseAdapter");
    const auto stock = adapters.createUniqueInstance(
        "default_planning_response_adapters/AddTimeOptimalParameterization");
    const auto ours = adapters.createUniqueInstance(
        "torque_aware_trajectory_ros/TorqueAwareTimeParameterization");
    stock->initialize(node, "stock");
    ours->initialize(node, "torque_aware");
    RCLCPP_INFO(log, "torque recheck %s, controller recheck %s",
                certifier.parameters().torque_recheck ? "on" : "off",
                certifier.parameters().controller_recheck ? "on" : "off");

    const std::vector<Planned> paths =
        planAll(scene, queries, model, *pipeline, planning_time, attempts, log);
    int planned = 0;
    for (const Planned &p : paths) planned += p.ok ? 1 : 0;
    RCLCPP_INFO(log, "%d of %zu test queries planned", planned, paths.size());

    std::ofstream table(output_dir / (run_tag + ".csv"));
    table << std::setprecision(12);
    table << "scenario,trial,planned,acceleration,payload_kg,totg_s,toppra_s,"
             "rescaled_s,torque_rechecked_s,final_s,adapter_s,adapter_ok,"
             "torque_recheck_passes,controller_scale,certified\n";
    for (const Planned &p : paths) {
      if (!p.ok) {
        table << p.query.scenario << "," << p.query.trial << ",no" << std::string(12, ',')
              << "\n";
        continue;
      }
      const Eigen::MatrixXd path = pathOf(*p.response.trajectory, certifier);
      for (double a : kAccelerations) {
        const auto totg = run(*stock, p, a);
        for (double payload : kPayloads) {
          const auto c = certifier.fromPath(
              path, payload, Certification::Scaling{1.0, a / kModelAcceleration});
          node->set_parameter(rclcpp::Parameter("torque_aware.payload_kg", payload));
          const auto adapted = run(*ours, p, a);
          table << p.query.scenario << "," << p.query.trial << ",yes," << a << ","
                << payload << "," << totg.trajectory->getDuration() << ","
                << c.duration_before_rescaling << ","
                << c.duration_before_torque_recheck << ","
                << c.duration_before_controller_recheck << ","
                << c.trajectory.duration << "," << adapted.trajectory->getDuration()
                << "," << (adapted.error_code ? "yes" : "no") << ","
                << c.torque_recheck_passes << ","
                << (c.controller ? c.controller->scale : 1.0) << ","
                << (c.certified() ? "yes" : "no") << "\n";
        }
      }
      table.flush();
    }
    RCLCPP_INFO(log, "wrote %s", (output_dir / (run_tag + ".csv")).c_str());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(log, "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
