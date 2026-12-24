// Step 2 of the fix for the torque between the waypoints: which way of
// probing the controller's interpolation the plugin's recheck should
// use. See docs/followup_results.md, section 5.
//
// Each strategy is the library's tat::ControllerRecheck, run on the
// plugin's 20 ms output as shipped (waypoint recheck on, controller
// recheck off) and timed alone:
//
//   A  every 0.1 ms;
//   B  every 1 ms, plus each axis's acceleration extrema in each
//      segment (the roots of the quintic's jerk), plus segment ends;
//   C  every 1 ms until inside, then every 0.1 ms until inside;
//   D  B until inside, then every 0.1 ms until inside.
//
// The result of each is then judged with joint_trajectory_controller's
// own compiled interpolation, every 1 ms, 0.1 ms and 0.02 ms. The
// library's quintic is also compared with the controller's on every
// query, on the same probes.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>
#include <vector>

#include <joint_trajectory_controller/trajectory.hpp>
#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <ompl/util/RandomNumbers.h>
#include <rclcpp/rclcpp.hpp>
#include <tat/controller_interpolation.hpp>
#include <torque_aware_trajectory_ros/certification.hpp>

#include "torque_aware_demo/demo_scene.hpp"

namespace {

using torque_aware_demo::Query;
using torque_aware_demo::Scenario;
using torque_aware_demo::Scene;
using Certification = torque_aware_trajectory_ros::Certification;

constexpr const char *kGroup = "manipulator";
constexpr double kModelAcceleration = 60.0;
const std::vector<double> kPayloads{0.0, 7.0};
constexpr int64_t kCheckStep = 1000000;   // 1 ms, in ns
constexpr int64_t kFineStep = 100000;     // 0.1 ms
constexpr int64_t kFinestStep = 20000;    // 0.02 ms

struct Samples {
  Eigen::VectorXd times;
  Eigen::MatrixXd positions, velocities, accelerations;
};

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


int64_t ns(double seconds) { return static_cast<int64_t>(std::llround(seconds * 1e9)); }

/// The segments the controller would interpolate over: consecutive
/// waypoints whose stamps differ.
std::vector<std::pair<int, int>> segmentsOf(const Samples &w) {
  std::vector<std::pair<int, int>> out;
  for (int i = 0; i + 1 < w.times.size(); ++i)
    if (ns(w.times(i + 1)) > ns(w.times(i))) out.emplace_back(i, i + 1);
  return out;
}

/// Where to look: every multiple of `step` inside each segment, and
/// both of its ends. An interior waypoint is therefore looked at twice,
/// once as the end of the segment before it and once as the start of
/// the one after.
struct Probe {
  int64_t t;
  int segment;
};
std::vector<Probe> probesFor(const Samples &w, int64_t step) {
  const auto segments = segmentsOf(w);
  std::vector<Probe> out;
  for (int j = 0; j < static_cast<int>(segments.size()); ++j) {
    const int64_t a = ns(w.times(segments[j].first));
    const int64_t b = ns(w.times(segments[j].second));
    out.push_back({a, j});
    for (int64_t t = (a / step + 1) * step; t < b; t += step) out.push_back({t, j});
    out.push_back({b, j});
  }
  return out;
}

/// joint_trajectory_controller's own interpolation at the probes. With
/// accelerations on both ends it fits a quintic; without, a cubic.
Samples controllerAt(const Samples &w, bool with_accelerations,
                     const std::vector<Probe> &probes) {
  const int dof = static_cast<int>(w.positions.cols());
  const auto segments = segmentsOf(w);
  const auto point = [&](int row) {
    trajectory_msgs::msg::JointTrajectoryPoint p;
    for (int axis = 0; axis < dof; ++axis) {
      p.positions.push_back(w.positions(row, axis));
      p.velocities.push_back(w.velocities(row, axis));
      if (with_accelerations) p.accelerations.push_back(w.accelerations(row, axis));
    }
    return p;
  };
  const auto stamp = [](int64_t t) { return rclcpp::Time(t, RCL_ROS_TIME); };
  joint_trajectory_controller::Trajectory controller;
  Samples out;
  out.times.resize(probes.size());
  out.positions.resize(probes.size(), dof);
  out.velocities.resize(probes.size(), dof);
  out.accelerations.resize(probes.size(), dof);
  for (std::size_t k = 0; k < probes.size(); ++k) {
    const auto [i, j] = segments[probes[k].segment];
    const int64_t a = ns(w.times(i)), b = ns(w.times(j));
    // Outside its segment the controller's function falls back to a
    // straight line; a probe must never land there by rounding.
    const int64_t t = std::clamp(probes[k].t, a, b);
    trajectory_msgs::msg::JointTrajectoryPoint s;
    controller.interpolate_between_points(stamp(a), point(i), stamp(b), point(j),
                                          stamp(t), s);
    out.times(k) = 1e-9 * static_cast<double>(t);
    for (int axis = 0; axis < dof; ++axis) {
      out.positions(k, axis) = s.positions[axis];
      out.velocities(k, axis) = s.velocities[axis];
      out.accelerations(k, axis) =
          s.accelerations.empty() ? 0.0 : s.accelerations[axis];
    }
    if (s.accelerations.empty())
      throw std::runtime_error("the controller returned no acceleration");
  }
  return out;
}

Samples fromLibrary(const tat::SampledTrajectory &t) {
  return {t.times, t.positions, t.velocities, t.accelerations};
}

double worstUtilization(const Certification &c, const Samples &s, double payload) {
  return c.asGiven(s.times, s.positions, s.velocities, s.accelerations, payload)
      .max_utilization;
}

struct Strategy {
  const char *name;
  std::vector<tat::Probing> stages;
};

double seconds(std::chrono::steady_clock::time_point since) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
}

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.allow_undeclared_parameters(true);
  auto node = std::make_shared<rclcpp::Node>("probing_comparison", options);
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
    if (model->getVariableBounds("lbr_iiwa_joint_1").max_acceleration_ != kModelAcceleration)
      throw std::runtime_error("the robot model's acceleration limit is not 60 rad/s^2");

    // The plugin as shipped before this change: waypoint recheck on,
    // controller recheck off.
    Certification::Parameters settings = Certification::Parameters::declare(node, "torque_aware");
    settings.controller_recheck = false;
    if (settings.sample_period_s != 0.02 || !settings.torque_recheck)
      throw std::runtime_error("expected the shipped 20 ms output with the waypoint recheck on");
    const Certification plugin(settings);

    const std::vector<Strategy> strategies{
        {"A", {tat::Probing{1e-4, false}}},
        {"B", {tat::Probing{1e-3, true}}},
        {"C", {tat::Probing{1e-3, false}, tat::Probing{1e-4, false}}},
        {"D", {tat::Probing{1e-3, true}, tat::Probing{1e-4, false}}},
    };

    auto pipeline = std::make_shared<planning_pipeline::PlanningPipeline>(model, node, "ompl_raw");
    std::ofstream table(output_dir / (run_tag + ".csv"));
    table << std::setprecision(10);
    table << "scenario,trial,payload_kg,strategy,duration_before_s,duration_s,scale,"
             "passes,probes,recheck_s,plugin_s,certified,jtc_1ms,jtc_0p1ms,jtc_0p02ms,"
             "library_vs_jtc_acceleration,library_vs_jtc_utilization\n";
    int planned = 0, total = 0;
    for (const Scenario &scenario : scene.scenarios) {
      auto planning_scene = std::make_shared<planning_scene::PlanningScene>(model);
      torque_aware_demo::applyScenario(*planning_scene, scene, scenario);
      for (const Query &query : queries) {
        if (query.scenario != scenario.name) continue;
        ++total;
        planning_interface::MotionPlanRequest request =
            requestFor(model, query, planning_time, attempts);
        planning_interface::MotionPlanResponse response;
        const bool found = pipeline->generatePlan(planning_scene, request, response);
        if (!(found && response.error_code && response.trajectory &&
              !response.trajectory->empty()))
          continue;
        ++planned;
        const auto *group = model->getJointModelGroup(kGroup);
        const auto &names = group->getActiveJointModelNames();
        const auto &raw = *response.trajectory;
        Eigen::MatrixXd path(raw.getWayPointCount(), names.size());
        std::vector<double> values;
        for (std::size_t r = 0; r < raw.getWayPointCount(); ++r) {
          raw.getWayPoint(r).copyJointGroupPositions(group, values);
          for (std::size_t a = 0; a < values.size(); ++a) path(r, a) = values[a];
        }
        const Eigen::MatrixXd ordered = plugin.reorder(names, path);

        for (double payload : kPayloads) {
          const auto solve_started = std::chrono::steady_clock::now();
          const tat::Certificate cert = plugin.fromPath(ordered, payload);
          const double plugin_seconds = seconds(solve_started);
          if (!cert.parameterized || cert.controller)
            throw std::runtime_error("unexpected certificate");
          const tat::SampledTrajectory &base = cert.trajectory;
          const tat::RobotModel &arm = plugin.modelFor(payload);

          // The library's quintic against the controller's, on the same
          // 1 ms probes of the shipped output.
          const Samples w = fromLibrary(base);
          const auto probes = probesFor(w, kCheckStep);
          const Samples by_controller = controllerAt(w, true, probes);
          tat::Probes same;
          same.times = by_controller.times;
          same.segments.resize(static_cast<int>(probes.size()));
          for (std::size_t k = 0; k < probes.size(); ++k)
            same.segments(static_cast<int>(k)) = probes[k].segment;
          // probesFor here skips zero-length segments, the library
          // refuses them; on linspace stamps there are none, so indices
          // agree.
          const Samples by_library = fromLibrary(tat::controllerMotion(base, same));
          const double acceleration_gap =
              (by_library.accelerations - by_controller.accelerations).cwiseAbs().maxCoeff();
          const double utilization_gap =
              std::abs(worstUtilization(plugin, by_library, payload) -
                       worstUtilization(plugin, by_controller, payload));

          for (const Strategy &strategy : strategies) {
            tat::ControllerRecheck recheck;
            recheck.stages = strategy.stages;
            const auto started = std::chrono::steady_clock::now();
            const auto result = recheck.run(base, {&arm}, arm.limits().velocity);
            const double recheck_seconds = seconds(started);
            const Samples out = fromLibrary(result.trajectory);
            const auto judge = [&](int64_t step) {
              return worstUtilization(plugin, controllerAt(out, true, probesFor(out, step)),
                                      payload);
            };
            table << query.scenario << "," << query.trial << "," << payload << ","
                  << strategy.name << "," << base.duration << ","
                  << result.trajectory.duration << "," << result.scale << ","
                  << result.passes << "," << result.probes << "," << recheck_seconds << ","
                  << plugin_seconds << "," << (result.certified() ? "yes" : "no") << ","
                  << judge(kCheckStep) << "," << judge(kFineStep) << ","
                  << judge(kFinestStep) << "," << acceleration_gap << ","
                  << utilization_gap << "\n";
          }
        }
        table.flush();
      }
    }
    RCLCPP_INFO(log, "%d of %d test queries planned", planned, total);
  } catch (const std::exception &error) {
    RCLCPP_FATAL(log, "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
