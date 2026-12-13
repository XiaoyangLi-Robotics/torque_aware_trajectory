// Three measurements on the held-out test queries, one pass per run;
// see docs/grid_preregistration.md:
//
//  * the acceleration-by-payload grid, TOTG against the plugin;
//  * a dense torque check of both methods' output at 60 rad/s^2, every
//    1 ms, under the library's spline and under the quintic that
//    joint_trajectory_controller actually runs (its own code, called);
//  * how long each adapt() call takes.
//
// The helpers that plan a query and sample a trajectory are copies of
// the ones in derating_experiment.cpp, kept as copies so that the tools
// behind the committed results are left as they were.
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
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tat/spline.hpp>
#include <tat/torque_checker.hpp>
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
const std::vector<double> kPayloads{0.0, 2.0, 7.0};
constexpr double kDenseStep = 0.001;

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

/// Where a check found its worst sample.
struct Worst {
  double utilization = 0.0;
  int axis = 0;       ///< 1-based
  double time = 0.0;  ///< s from the start
};

Worst worstOf(const Eigen::VectorXd &times, const Samples &s,
              const Certification &certifier, double payload) {
  const tat::TorqueCertificate c = certifier.asGiven(
      times, s.positions, s.velocities, s.accelerations, payload);
  const Eigen::VectorXd limits = certifier.modelFor(payload).limits().torque;
  Worst worst;
  for (int row = 0; row < c.torques.rows(); ++row)
    for (int axis = 0; axis < c.torques.cols(); ++axis) {
      const double u = std::abs(c.torques(row, axis)) / limits(axis);
      if (u > worst.utilization) worst = {u, axis + 1, times(row)};
    }
  return worst;
}

/// Every 1 ms, plus every waypoint's own time. The plugin spreads its
/// samples evenly over the duration, so its period is a little under
/// 20 ms and its waypoints fall between 1 ms ticks; without them, a
/// 1 ms check could miss the very sample the 20 ms check looked at.
Eigen::VectorXd denseTimes(const Eigen::VectorXd &waypoints) {
  const double duration = waypoints(waypoints.size() - 1);
  const int steps = static_cast<int>(std::floor(duration / kDenseStep + 1e-9));
  std::vector<double> t;
  for (int k = 0; k <= steps; ++k) t.push_back(k * kDenseStep);
  for (int i = 0; i < waypoints.size(); ++i) t.push_back(waypoints(i));
  std::sort(t.begin(), t.end());
  std::vector<double> unique{t.front()};
  for (double x : t)
    if (x > unique.back() + 1e-9) unique.push_back(x);
  return Eigen::Map<Eigen::VectorXd>(unique.data(), static_cast<int>(unique.size()));
}

/// The change in acceleration across the waypoint interval holding
/// `time`, on one axis: large where the trajectory switches between
/// accelerating and not inside a single interval.
double accelerationJump(const Samples &w, double time, int axis) {
  int i = 0;
  while (i < w.times.size() - 2 && time > w.times(i + 1)) ++i;
  return std::abs(w.accelerations(i + 1, axis - 1) - w.accelerations(i, axis - 1));
}

/// (a) The library's own construction -- the one SplineTrajectory uses
/// -- applied to the delivered waypoints: a cubic spline in time through
/// the positions, with the delivered end velocities as end slopes.
Samples librarySpline(const Samples &w, const Eigen::VectorXd &dense) {
  // Breakpoints must increase strictly; drop any repeated time stamp.
  std::vector<int> keep{0};
  for (int row = 1; row < w.times.size(); ++row)
    if (w.times(row) > w.times(keep.back()) + 1e-12) keep.push_back(row);
  Eigen::VectorXd knots(keep.size());
  Eigen::MatrixXd points(keep.size(), w.positions.cols());
  for (std::size_t i = 0; i < keep.size(); ++i) {
    knots(i) = w.times(keep[i]);
    points.row(i) = w.positions.row(keep[i]);
  }
  const tat::CubicPath spline = tat::CubicPath::clampedThrough(
      knots, points, w.velocities.row(keep.front()).transpose(),
      w.velocities.row(keep.back()).transpose());
  Samples out;
  out.times = dense;
  out.positions = spline.evaluate(dense, 0);
  out.velocities = spline.evaluate(dense, 1);
  out.accelerations = spline.evaluate(dense, 2);
  return out;
}

/// (b) What joint_trajectory_controller does between two waypoints:
/// its own Trajectory::interpolate_between_points, which picks a
/// quintic when both ends carry position, velocity and acceleration.
Samples controllerInterpolation(const Samples &w, const Eigen::VectorXd &dense) {
  const int dof = static_cast<int>(w.positions.cols());
  const auto point = [&](int row) {
    trajectory_msgs::msg::JointTrajectoryPoint p;
    for (int axis = 0; axis < dof; ++axis) {
      p.positions.push_back(w.positions(row, axis));
      p.velocities.push_back(w.velocities(row, axis));
      p.accelerations.push_back(w.accelerations(row, axis));
    }
    return p;
  };
  // Everything in integer nanoseconds, as the controller holds time.
  // Choosing the segment in doubles and stamping in nanoseconds can put
  // a sample 1 ns past the segment's end, and past its end the
  // controller's code drops to linear interpolation with zero
  // acceleration -- an artifact of the harness, not of the controller,
  // which would have moved on to the next segment.
  const auto ns = [](double seconds) {
    return static_cast<int64_t>(std::llround(seconds * 1e9));
  };
  const auto stamp = [](int64_t nanoseconds) {
    return rclcpp::Time(nanoseconds, RCL_ROS_TIME);
  };
  std::vector<int64_t> knots(w.times.size());
  for (int row = 0; row < w.times.size(); ++row) knots[row] = ns(w.times(row));
  joint_trajectory_controller::Trajectory controller;
  Samples out;
  out.times = dense;
  out.positions.resize(dense.size(), dof);
  out.velocities.resize(dense.size(), dof);
  out.accelerations.resize(dense.size(), dof);
  int segment = 0;
  const int last = static_cast<int>(knots.size()) - 1;
  for (int k = 0; k < dense.size(); ++k) {
    const int64_t t = ns(dense(k));
    while (segment < last - 1 && t > knots[segment + 1]) ++segment;
    // A segment of zero length has nothing between its ends.
    int a = segment, b = segment + 1;
    while (b < last && knots[b] <= knots[a]) ++b;
    trajectory_msgs::msg::JointTrajectoryPoint sampled;
    controller.interpolate_between_points(stamp(knots[a]), point(a),
                                          stamp(knots[b]), point(b),
                                          stamp(std::min(t, knots[b])), sampled);
    for (int axis = 0; axis < dof; ++axis) {
      out.positions(k, axis) = sampled.positions[axis];
      out.velocities(k, axis) = sampled.velocities[axis];
      out.accelerations(k, axis) = sampled.accelerations[axis];
    }
  }
  return out;
}

struct Planned {
  Query query;
  bool ok = false;
  int points = 0;
  planning_scene::PlanningScenePtr scene;
  planning_interface::MotionPlanRequest request;
  planning_interface::MotionPlanResponse response;
};

/// Run an adapter with acceleration scaling a/60 and time the call.
std::pair<planning_interface::MotionPlanResponse, double> run(
    const Adapter &adapter, const Planned &p, double acceleration) {
  auto request = p.request;
  request.max_acceleration_scaling_factor = acceleration / kModelAcceleration;
  planning_interface::MotionPlanResponse response;
  response.trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(
      *p.response.trajectory, true);
  response.error_code = p.response.error_code;
  response.planner_id = p.response.planner_id;
  const auto start = std::chrono::steady_clock::now();
  adapter.adapt(p.scene, request, response);
  const auto stop = std::chrono::steady_clock::now();
  return {response, std::chrono::duration<double>(stop - start).count()};
}

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.allow_undeclared_parameters(true);
  auto node = std::make_shared<rclcpp::Node>("followup_experiments", options);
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
    // Diagnostic only: write the delivered waypoints at 60 rad/s^2 here.
    const std::string dump_dir = parameter("dump_dir", std::string());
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
    if (model->getVariableBounds("lbr_iiwa_joint_1").max_acceleration_ !=
        kModelAcceleration)
      throw std::runtime_error("the robot model's acceleration limit is not "
                               "the 60 rad/s^2 the scaling assumes");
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
    const auto setPayload = [&node](double kilograms) {
      const auto result = node->set_parameter(
          rclcpp::Parameter("torque_aware.payload_kg", kilograms));
      if (!result.successful)
        throw std::runtime_error("payload_kg refused: " + result.reason);
    };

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
        if (p.ok)
          p.points = static_cast<int>(p.response.trajectory->getWayPointCount());
        else
          RCLCPP_WARN(log, "%s trial %d: no plan", scenario.name.c_str(), query.trial);
        paths.push_back(std::move(p));
      }
    }
    int planned = 0;
    for (const Planned &p : paths) planned += p.ok ? 1 : 0;
    RCLCPP_INFO(log, "%d of %zu test queries planned", planned, paths.size());

    std::ofstream table(output_dir / (run_tag + ".csv"));
    table << std::setprecision(10);
    table << "scenario,trial,planned,method,acceleration,payload_kg,ok,"
             "duration_s,adapt_s,samples,utilization_20ms,"
             "spline_1ms_utilization,spline_1ms_axis,spline_1ms_time_s,"
             "jtc_1ms_utilization,jtc_1ms_axis,jtc_1ms_time_s,jtc_1ms_accel_jump\n";

    for (const Planned &p : paths) {
      if (!p.ok) {
        table << p.query.scenario << "," << p.query.trial << ",no"
              << std::string(15, ',') << "\n";
        continue;
      }
      const auto row = [&](const char *method, double a, double payload,
                           const planning_interface::MotionPlanResponse &r,
                           double seconds, bool dense) {
        const Samples w = sampleOf(*r.trajectory, certifier);
        const Worst coarse = worstOf(w.times, w, certifier, payload);
        if (dense && !dump_dir.empty()) {
          std::filesystem::create_directories(dump_dir);
          std::ofstream d(std::filesystem::path(dump_dir) /
                          (p.query.scenario + "_" + std::to_string(p.query.trial) +
                           "_" + method + "_" + std::to_string(int(payload)) + "kg.csv"));
          d << std::setprecision(17) << "t";
          for (const char *k : {"q", "v", "a"})
            for (int j = 1; j <= 7; ++j) d << "," << k << j;
          d << "\n";
          for (int i = 0; i < w.times.size(); ++i) {
            d << w.times(i);
            for (const Eigen::MatrixXd *m : {&w.positions, &w.velocities, &w.accelerations})
              for (int j = 0; j < 7; ++j) d << "," << (*m)(i, j);
            d << "\n";
          }
        }
        table << p.query.scenario << "," << p.query.trial << ",yes," << method
              << "," << a << "," << payload << ","
              << (r.error_code ? "yes" : "no") << ","
              << r.trajectory->getDuration() << "," << seconds << ","
              << w.times.size() << "," << coarse.utilization;
        if (dense) {
          const Eigen::VectorXd t = denseTimes(w.times);
          const Worst a_ = worstOf(t, librarySpline(w, t), certifier, payload);
          const Worst b_ = worstOf(t, controllerInterpolation(w, t), certifier, payload);
          table << "," << a_.utilization << "," << a_.axis << "," << a_.time
                << "," << b_.utilization << "," << b_.axis << "," << b_.time
                << "," << accelerationJump(w, b_.time, b_.axis);
        } else {
          table << ",,,,,,,";
        }
        table << "\n";
      };
      for (double a : kAccelerations) {
        const auto [r, seconds] = run(*stock, p, a);
        for (double payload : kPayloads)
          row("totg", a, payload, r, seconds,
              a == 60.0 && payload != 2.0);
      }
      for (double payload : kPayloads) {
        setPayload(payload);
        for (double a : kAccelerations) {
          const auto [r, seconds] = run(*ours, p, a);
          row("ours", a, payload, r, seconds, a == 60.0 && payload != 2.0);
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
