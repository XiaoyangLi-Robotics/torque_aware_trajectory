// Step 1 of the fix for the torque between the waypoints: which way of
// handing the plugin's trajectory to joint_trajectory_controller keeps
// the torque the controller actually commands inside the limits, at
// the least cost in time. See docs/followup_results.md.
//
// Every variant is judged the same way: the controller's own
// Trajectory::interpolate_between_points, sampled every 1 ms and at
// both ends of every segment, so that a cubic's jump in acceleration
// at a waypoint is seen from both sides.
//
// Variants: sample period 20, 5 or 2 ms; waypoints with or without
// accelerations (the controller then fits a quintic or a cubic); and
// with or without a recheck that runs on that same interpolation, every
// 1 ms or every 0.1 ms, and, when an axis is over, stretches the whole
// trajectory by the factor tau(s) = g + (tau - g) / s^2 gives. Every
// variant is also checked every 0.1 ms, and those rechecked at 0.1 ms
// every 0.02 ms, to see whether the step was fine enough. Stretching means: times
// times s, velocities over s, accelerations over s^2, on the same
// waypoints -- for which the controller's interpolant is exactly the
// old one stretched, which the tool also checks numerically.
//
// The plugin is called through Certification::fromPath, which is what
// its adapter calls; the 20 ms rows also record the adapter's own
// duration as a check that the two agree.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <optional>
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
const std::vector<double> kPayloads{0.0, 7.0};
const std::vector<double> kPeriods{0.020, 0.005, 0.002};
constexpr int64_t kCheckStep = 1000000;   // 1 ms, in ns
constexpr int64_t kFineStep = 100000;     // 0.1 ms, in ns
constexpr int64_t kFinestStep = 20000;    // 0.02 ms, in ns
constexpr double kMargin = 1.001;         // as the library's recheck
constexpr int kMaxPasses = 8;             // as the library's recheck
constexpr double kScalingCheck = 1.25;

struct Samples {
  Eigen::VectorXd times;
  Eigen::MatrixXd positions, velocities, accelerations;
};

Samples sampleOf(const robot_trajectory::RobotTrajectory &trajectory,
                 const Certification &certifier) {
  const moveit::core::JointModelGroup *group = trajectory.getGroup();
  const std::vector<std::string> &names = group->getActiveJointModelNames();
  const int rows = static_cast<int>(trajectory.getWayPointCount());
  const int columns = static_cast<int>(names.size());
  Samples samples;
  samples.times.resize(rows);
  Eigen::MatrixXd positions(rows, columns), velocities(rows, columns),
      accelerations(rows, columns);
  std::vector<double> buffer;
  for (int row = 0; row < rows; ++row) {
    samples.times(row) = trajectory.getWayPointDurationFromStart(row);
    const moveit::core::RobotState &state = trajectory.getWayPoint(row);
    state.copyJointGroupPositions(group, buffer);
    for (int axis = 0; axis < columns; ++axis) positions(row, axis) = buffer[axis];
    state.copyJointGroupVelocities(group, buffer);
    for (int axis = 0; axis < columns; ++axis) velocities(row, axis) = buffer[axis];
    state.copyJointGroupAccelerations(group, buffer);
    for (int axis = 0; axis < columns; ++axis)
      accelerations(row, axis) = buffer[axis];
  }
  samples.positions = certifier.reorder(names, positions);
  samples.velocities = certifier.reorder(names, velocities);
  samples.accelerations = certifier.reorder(names, accelerations);
  return samples;
}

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

Samples stretch(const Samples &w, double s) {
  return {w.times * s, w.positions, w.velocities / s, w.accelerations / (s * s)};
}

Eigen::MatrixXd torques(const Certification &c, const Samples &s, double payload) {
  return c.asGiven(s.times, s.positions, s.velocities, s.accelerations, payload).torques;
}
Eigen::MatrixXd gravity(const Certification &c, const Samples &s, double payload) {
  const Eigen::MatrixXd still = Eigen::MatrixXd::Zero(s.positions.rows(), s.positions.cols());
  return c.asGiven(s.times, s.positions, still, still, payload).torques;
}

struct Worst {
  double utilization = 0.0;
  int axis = 0;       ///< 1-based
  double time = 0.0;
};
Worst worstOf(const Eigen::MatrixXd &tau, const Eigen::VectorXd &times,
              const Eigen::VectorXd &limits) {
  Worst w;
  for (int r = 0; r < tau.rows(); ++r)
    for (int a = 0; a < tau.cols(); ++a) {
      const double u = std::abs(tau(r, a)) / limits(a);
      if (u > w.utilization) w = {u, a + 1, times(r)};
    }
  return w;
}

/// The scale that brings every probe inside its limit, from
/// tau(s) = g + (tau - g) / s^2; the library's scaleThatWouldFit, on
/// the controller's samples. Nothing when gravity alone is over.
std::optional<double> scaleThatWouldFit(const Eigen::MatrixXd &tau,
                                        const Eigen::MatrixXd &g,
                                        const Eigen::VectorXd &limits) {
  double needed = 1.0;
  for (int r = 0; r < tau.rows(); ++r)
    for (int a = 0; a < tau.cols(); ++a) {
      if (std::abs(tau(r, a)) <= limits(a)) continue;
      if (std::abs(g(r, a)) >= limits(a)) return std::nullopt;
      const double moving = tau(r, a) - g(r, a);
      const double room = moving > 0.0 ? limits(a) - g(r, a) : limits(a) + g(r, a);
      needed = std::max(needed, std::sqrt(std::abs(moving) / room));
    }
  return needed;
}

struct Rechecked {
  Samples waypoints;
  double scale = 1.0;
  int passes = 0;
  bool hopeless = false;
};
Rechecked recheck(const Certification &c, const Samples &w, bool with_accelerations,
                  double payload, int64_t step) {
  const Eigen::VectorXd limits = c.modelFor(payload).limits().torque;
  Rechecked r{w};
  for (int pass = 1; pass <= kMaxPasses; ++pass) {
    const Samples s = controllerAt(r.waypoints, with_accelerations,
                                   probesFor(r.waypoints, step));
    const auto needed = scaleThatWouldFit(torques(c, s, payload), gravity(c, s, payload), limits);
    if (!needed) {
      r.hopeless = true;
      break;
    }
    if (*needed <= 1.0) break;
    r.scale *= *needed * kMargin;
    r.waypoints = stretch(w, r.scale);
    r.passes = pass;
  }
  return r;
}

struct Planned {
  Query query;
  bool ok = false;
  planning_scene::PlanningScenePtr scene;
  planning_interface::MotionPlanRequest request;
  planning_interface::MotionPlanResponse response;
};

planning_interface::MotionPlanResponse run(const Adapter &adapter, const Planned &p) {
  planning_interface::MotionPlanResponse response;
  response.trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(
      *p.response.trajectory, true);
  response.error_code = p.response.error_code;
  adapter.adapt(p.scene, p.request, response);
  return response;
}

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.allow_undeclared_parameters(true);
  auto node = std::make_shared<rclcpp::Node>("interpolation_diagnosis", options);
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

    const Certification::Parameters base =
        Certification::Parameters::declare(node, "torque_aware");
    std::vector<std::unique_ptr<Certification>> plugins;
    for (double period : kPeriods) {
      Certification::Parameters p = base;
      p.sample_period_s = period;
      plugins.push_back(std::make_unique<Certification>(p));
    }
    const Certification &judge = *plugins.front();

    auto pipeline = std::make_shared<planning_pipeline::PlanningPipeline>(model, node, "ompl_raw");
    pluginlib::ClassLoader<Adapter> adapters("moveit_core",
                                             "planning_interface::PlanningResponseAdapter");
    const auto stock = adapters.createUniqueInstance(
        "default_planning_response_adapters/AddTimeOptimalParameterization");
    const auto ours = adapters.createUniqueInstance(
        "torque_aware_trajectory_ros/TorqueAwareTimeParameterization");
    stock->initialize(node, "stock");
    ours->initialize(node, "torque_aware");

    std::vector<Planned> paths;
    for (const Scenario &scenario : scene.scenarios) {
      auto planning_scene = std::make_shared<planning_scene::PlanningScene>(model);
      torque_aware_demo::applyScenario(*planning_scene, scene, scenario);
      for (const Query &query : queries) {
        if (query.scenario != scenario.name) continue;
        Planned p;
        p.query = query;
        p.scene = planning_scene;
        p.request = requestFor(model, query, planning_time, attempts);
        const bool found = pipeline->generatePlan(planning_scene, p.request, p.response);
        p.ok = found && p.response.error_code && p.response.trajectory &&
               !p.response.trajectory->empty();
        paths.push_back(std::move(p));
      }
    }
    int planned = 0;
    for (const Planned &p : paths) planned += p.ok ? 1 : 0;
    RCLCPP_INFO(log, "%d of %zu test queries planned", planned, paths.size());

    std::ofstream table(output_dir / (run_tag + ".csv"));
    std::ofstream scaling(output_dir / (run_tag + "_scaling_check.csv"));
    table << std::setprecision(10);
    scaling << std::setprecision(10);
    table << "scenario,trial,payload_kg,period_ms,accelerations,recheck,certified,"
             "duration_s,totg_duration_s,adapter_duration_s,waypoints,"
             "util_at_waypoints,util_1ms,axis_1ms,time_1ms_s,util_0p1ms,"
             "axis_0p1ms,time_0p1ms_s,util_0p02ms,recheck_scale,recheck_passes,"
             "hopeless,recheck_s,plugin_s\n";
    scaling << "scenario,trial,accelerations,scale,probes,max_abs_error_nm,"
               "max_error_over_limit\n";

    for (const Planned &p : paths) {
      if (!p.ok) continue;
      const double totg = run(*stock, p).trajectory->getDuration();
      // The planner's path, in the group's order, then the model's.
      const robot_trajectory::RobotTrajectory &raw = *p.response.trajectory;
      const auto *group = model->getJointModelGroup(kGroup);
      const auto &names = group->getActiveJointModelNames();
      Eigen::MatrixXd path(raw.getWayPointCount(), names.size());
      std::vector<double> values;
      for (std::size_t r = 0; r < raw.getWayPointCount(); ++r) {
        raw.getWayPoint(r).copyJointGroupPositions(group, values);
        for (std::size_t a = 0; a < values.size(); ++a) path(r, a) = values[a];
      }
      const Eigen::MatrixXd ordered = judge.reorder(names, path);

      for (double payload : kPayloads) {
        node->set_parameter(rclcpp::Parameter("torque_aware.payload_kg", payload));
        const double adapter_duration = run(*ours, p).trajectory->getDuration();
        const Eigen::VectorXd limits = judge.modelFor(payload).limits().torque;
        for (std::size_t k = 0; k < kPeriods.size(); ++k) {
          const auto solve_started = std::chrono::steady_clock::now();
          const tat::Certificate cert = plugins[k]->fromPath(ordered, payload);
          const double plugin_seconds = std::chrono::duration<double>(
              std::chrono::steady_clock::now() - solve_started).count();
          if (!cert.parameterized) throw std::runtime_error("not parameterized");
          const auto &tr = cert.trajectory;
          const Samples delivered{tr.times, tr.positions, tr.velocities, tr.accelerations};

          // tau(s) = g + (tau - g)/s^2 under stretching, on the
          // controller's interpolant: checked once per query, at 7 kg,
          // on the 20 ms output.
          if (payload == 7.0 && k == 0) {
            for (bool acc : {true, false}) {
              const auto probes = probesFor(delivered, kCheckStep);
              const Samples s1 = controllerAt(delivered, acc, probes);
              const Samples stretched = stretch(delivered, kScalingCheck);
              std::vector<Probe> moved;
              for (const Probe &q : probes)
                moved.push_back({std::llround(kScalingCheck * static_cast<double>(q.t)), q.segment});
              const Samples s2 = controllerAt(stretched, acc, moved);
              const Eigen::MatrixXd g = gravity(judge, s1, payload);
              const Eigen::MatrixXd predicted =
                  g + (torques(judge, s1, payload) - g) / (kScalingCheck * kScalingCheck);
              const Eigen::MatrixXd error =
                  (torques(judge, s2, payload) - predicted).cwiseAbs();
              double rel = 0.0;
              for (int a = 0; a < error.cols(); ++a)
                rel = std::max(rel, error.col(a).maxCoeff() / limits(a));
              scaling << p.query.scenario << "," << p.query.trial << ","
                      << (acc ? "yes" : "no") << "," << kScalingCheck << ","
                      << probes.size() << "," << error.maxCoeff() << "," << rel << "\n";
            }
          }

          for (bool acc : {true, false}) {
            for (int64_t again : {int64_t{0}, kCheckStep, kFineStep}) {
              Rechecked r{delivered};
              const auto started = std::chrono::steady_clock::now();
              if (again > 0) r = recheck(judge, delivered, acc, payload, again);
              const double recheck_seconds = std::chrono::duration<double>(
                  std::chrono::steady_clock::now() - started).count();
              const Samples &w = r.waypoints;
              const Worst at_waypoints = worstOf(torques(judge, w, payload), w.times, limits);
              const Samples dense = controllerAt(w, acc, probesFor(w, kCheckStep));
              const Worst one = worstOf(torques(judge, dense, payload), dense.times, limits);
              const Samples f = controllerAt(w, acc, probesFor(w, kFineStep));
              const Worst fine = worstOf(torques(judge, f, payload), f.times, limits);
              double finest = -1.0;
              if (again == kFineStep) {
                const Samples ff = controllerAt(w, acc, probesFor(w, kFinestStep));
                finest = worstOf(torques(judge, ff, payload), ff.times, limits).utilization;
              }
              table << p.query.scenario << "," << p.query.trial << "," << payload << ","
                    << 1000.0 * kPeriods[k] << "," << (acc ? "yes" : "no") << ","
                    << (again == 0 ? "no" : again == kCheckStep ? "1ms" : "0.1ms") << ","
                    << (cert.torque.front().certified ? "yes" : "no") << ","
                    << w.times(w.times.size() - 1) << "," << totg << ","
                    << (k == 0 ? adapter_duration : -1.0) << "," << w.times.size() << ","
                    << at_waypoints.utilization << "," << one.utilization << ","
                    << one.axis << "," << one.time << "," << fine.utilization << ","
                    << fine.axis << "," << fine.time << "," << finest << "," << r.scale
                    << "," << r.passes << "," << (r.hopeless ? "yes" : "no") << ","
                    << recheck_seconds << "," << plugin_seconds << "\n";
            }
          }
        }
      }
      table.flush();
      scaling.flush();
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
