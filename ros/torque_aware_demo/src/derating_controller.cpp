// The comparison pre-registered in
// docs/derating_controller_preregistration.md: derating_experiment's
// comparison, with "over the limit" judged on the motion
// joint_trajectory_controller executes -- its own compiled quintic
// between the delivered waypoints, every 1 ms and at every waypoint,
// called (b) -- and the derating factors tuned again under that check.
// Also recorded, deciding nothing: the same every 0.1 ms (b-fine), and
// the delivered samples alone, the first comparison's check.
//
// The *_speed_* columns, at the end of each row, were added later: the
// largest |velocity| / limit on the same three sets of instants, held to
// the arm's published limits for every method alike. They were not
// pre-registered; see docs/torque_and_speed_results.md.
//
// This file began as a copy of derating_experiment.cpp, which is left
// as it was; the controller interpolation is a copy of the one in
// followup_experiments.cpp.
//
// Two modes, run separately and in this order:
//
//   mode:=tune  plans the tuning set (the 60 recorded challenging
//               queries) once, and fits a global acceleration factor k
//               and per-axis factors k_1..k_7 to those paths at 7 kg.
//               Writes coefficients.yaml and a trace of every
//               evaluation.
//   mode:=test  reads coefficients.yaml, plans the held-out test set
//               once, and times each path four ways, judging each at
//               0 kg and at 7 kg. Nothing is fitted here.
//
// The helpers below that plan a query, run an adapter and sample a
// trajectory are copies of the ones in compare_time_parameterization.cpp,
// kept as copies so that the tool which produced the committed results
// is not touched by this experiment.
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <joint_trajectory_controller/trajectory.hpp>
#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <ompl/util/RandomNumbers.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tat/torque_checker.hpp>
#include <torque_aware_trajectory_ros/certification.hpp>
#include <yaml-cpp/yaml.h>

#include "torque_aware_demo/demo_scene.hpp"

namespace {

using torque_aware_demo::Query;
using torque_aware_demo::Scenario;
using torque_aware_demo::Scene;
using Adapter = planning_interface::PlanningResponseAdapter;
using Certification = torque_aware_trajectory_ros::Certification;

constexpr const char *kGroup = "manipulator";
constexpr double kTuningPayload = 7.0;
constexpr double kTolerance = 1e-4;  // bisection width, pre-registered

// TOTG's three settings, the same as the stock adapter is given in
// config/ompl_raw.yaml under stock.totg.
constexpr double kPathTolerance = 0.1;
constexpr double kResampleDt = 0.02;
constexpr double kMinAngleChange = 0.001;
// The controller check, (b), and its finer diagnostic, (b-fine).
constexpr double kCheckStep = 1e-3;
constexpr double kFineStep = 1e-4;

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

/// One planned path, with what it needs to be timed again.
struct Planned {
  Query query;
  bool ok = false;
  int points = 0;
  planning_scene::PlanningScenePtr scene;
  planning_interface::MotionPlanRequest request;
  planning_interface::MotionPlanResponse response;
};

struct Verdict {
  double samples = 0.0, controller = 0.0, fine = 0.0;
  /// The same for speed, which no payload changes.
  double speed_samples = 0.0, speed_controller = 0.0, speed_fine = 0.0;
};
/// A timed trajectory, judged at both payloads: worst multiple of a
/// limit at the samples, under (b), and under (b-fine).
struct Judged {
  bool ok = false;           ///< the timing step reported success
  double duration = 0.0;
  Verdict at_0, at_7;
  /// Under (b) at 7 kg, the tuning target.
  double utilization_7 = 0.0;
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

/// Every `step` from the start, plus every waypoint's own time.
Eigen::VectorXd denseTimes(const Eigen::VectorXd &waypoints, double step) {
  const double duration = waypoints(waypoints.size() - 1);
  const long steps = static_cast<long>(std::floor(duration / step + 1e-9));
  std::vector<double> t;
  t.reserve(static_cast<std::size_t>(steps + 1 + waypoints.size()));
  for (long k = 0; k <= steps; ++k) t.push_back(static_cast<double>(k) * step);
  for (int i = 0; i < waypoints.size(); ++i) t.push_back(waypoints(i));
  std::sort(t.begin(), t.end());
  std::vector<double> unique{t.front()};
  for (double x : t)
    if (x > unique.back() + 1e-9) unique.push_back(x);
  return Eigen::Map<Eigen::VectorXd>(unique.data(), static_cast<int>(unique.size()));
}

/// What joint_trajectory_controller does between two waypoints: its own
/// Trajectory::interpolate_between_points, which picks a quintic when
/// both ends carry position, velocity and acceleration. In integer
/// nanoseconds, as the controller holds time; see followup_experiments.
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
  int cached = -1;
  trajectory_msgs::msg::JointTrajectoryPoint from, to;
  for (int k = 0; k < dense.size(); ++k) {
    const int64_t t = ns(dense(k));
    while (segment < last - 1 && t > knots[segment + 1]) ++segment;
    // A segment of zero length has nothing between its ends.
    int a = segment, b = segment + 1;
    while (b < last && knots[b] <= knots[a]) ++b;
    if (a != cached) {
      from = point(a);
      to = point(b);
      cached = a;
    }
    trajectory_msgs::msg::JointTrajectoryPoint sampled;
    controller.interpolate_between_points(stamp(knots[a]), from, stamp(knots[b]), to,
                                          stamp(std::min(t, knots[b])), sampled);
    for (int axis = 0; axis < dof; ++axis) {
      out.positions(k, axis) = sampled.positions[axis];
      out.velocities(k, axis) = sampled.velocities[axis];
      out.accelerations(k, axis) = sampled.accelerations[axis];
    }
  }
  return out;
}

double worstOf(const Samples &s, const Certification &certifier, double payload) {
  return certifier
      .asGiven(s.times, s.positions, s.velocities, s.accelerations, payload)
      .max_utilization;
}

/// Under (b) only, at one payload: what tuning needs.
double controllerUtilization(const robot_trajectory::RobotTrajectory &trajectory,
                             const Certification &certifier, double payload) {
  const Samples got = sampleOf(trajectory, certifier);
  return worstOf(controllerInterpolation(got, denseTimes(got.times, kCheckStep)),
                 certifier, payload);
}

/// Every check, at each payload asked for.
std::vector<Verdict> verdicts(const robot_trajectory::RobotTrajectory &trajectory,
                              const Certification &certifier,
                              const std::vector<double> &payloads) {
  const Samples got = sampleOf(trajectory, certifier);
  const Samples b = controllerInterpolation(got, denseTimes(got.times, kCheckStep));
  const Samples fine = controllerInterpolation(got, denseTimes(got.times, kFineStep));
  std::vector<Verdict> out;
  for (double payload : payloads)
    out.push_back({worstOf(got, certifier, payload), worstOf(b, certifier, payload),
                   worstOf(fine, certifier, payload),
                   certifier.maxVelocityFraction(got.velocities),
                   certifier.maxVelocityFraction(b.velocities),
                   certifier.maxVelocityFraction(fine.velocities)});
  return out;
}

Judged judge(const robot_trajectory::RobotTrajectory &trajectory, bool ok,
             const Certification &certifier) {
  Judged judged;
  judged.ok = ok;
  judged.duration = trajectory.getDuration();
  const auto v = verdicts(trajectory, certifier, {0.0, 7.0});
  judged.at_0 = v[0];
  judged.at_7 = v[1];
  return judged;
}

/// The stock adapter, with the request's acceleration scaling set to k.
/// This is how a MoveIt user derates TOTG.
Judged stockAt(const Adapter &adapter, const Planned &planned, double k,
               const Certification &certifier, bool judge_both = true) {
  auto request = planned.request;
  request.max_acceleration_scaling_factor = k;
  planning_interface::MotionPlanResponse response;
  response.trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(
      *planned.response.trajectory, true);
  response.error_code = planned.response.error_code;
  response.planner_id = planned.response.planner_id;
  adapter.adapt(planned.scene, request, response);
  if (judge_both) {
    Judged judged =
        judge(*response.trajectory, static_cast<bool>(response.error_code), certifier);
    judged.utilization_7 = judged.at_7.controller;
    return judged;
  }
  Judged judged;
  judged.ok = static_cast<bool>(response.error_code);
  judged.duration = response.trajectory->getDuration();
  judged.utilization_7 =
      controllerUtilization(*response.trajectory, certifier, kTuningPayload);
  return judged;
}

/// TOTG called directly with a per-joint acceleration limit of
/// factors[j] times the model's own, and the model's velocity limits.
/// The stock adapter has no way to take per-axis factors.
Judged perAxisAt(const Planned &planned, const std::vector<double> &factors,
                 const Certification &certifier, bool judge_both = true) {
  robot_trajectory::RobotTrajectory trajectory(*planned.response.trajectory,
                                               true);
  const moveit::core::JointModelGroup *group = trajectory.getGroup();
  const std::vector<std::string> &names = group->getActiveJointModelNames();
  const moveit::core::RobotModel &model = *trajectory.getRobotModel();
  std::unordered_map<std::string, double> velocity, acceleration;
  for (std::size_t axis = 0; axis < names.size(); ++axis) {
    const moveit::core::VariableBounds &bounds =
        model.getVariableBounds(names[axis]);
    if (!bounds.velocity_bounded_ || !bounds.acceleration_bounded_)
      throw std::runtime_error(names[axis] + " has no velocity or "
                               "acceleration bound in the robot model");
    velocity[names[axis]] = bounds.max_velocity_;
    acceleration[names[axis]] = factors[axis] * bounds.max_acceleration_;
  }
  trajectory_processing::TimeOptimalTrajectoryGeneration totg(
      kPathTolerance, kResampleDt, kMinAngleChange);
  const bool ok = totg.computeTimeStamps(trajectory, velocity, acceleration);
  if (judge_both) {
    Judged judged = judge(trajectory, ok, certifier);
    judged.utilization_7 = judged.at_7.controller;
    return judged;
  }
  Judged judged;
  judged.ok = ok;
  judged.duration = trajectory.getDuration();
  judged.utilization_7 =
      controllerUtilization(trajectory, certifier, kTuningPayload);
  return judged;
}

std::string join(const std::vector<double> &values, int precision = 17) {
  std::ostringstream out;
  out << std::setprecision(precision);
  for (std::size_t i = 0; i < values.size(); ++i)
    out << (i ? ", " : "") << values[i];
  return out.str();
}

// ------------------------------------------------------------------ tune
struct Evaluation {
  int over = 0;        ///< tuning queries over the limit at 7 kg, under (b)
  int refused = 0;     ///< TOTG reported failure
  double worst = 0.0;
};

void tune(const std::vector<Planned> &paths, const Adapter &stock,
          const Certification &certifier, const std::filesystem::path &out_dir,
          const moveit::core::RobotModelPtr &model, long seed,
          const rclcpp::Logger &log) {
  std::ofstream trace(out_dir / "tuning_trace.csv");
  trace << "step,kind,axis,k1,k2,k3,k4,k5,k6,k7,over,refused,worst\n";
  trace << std::setprecision(17);
  int step = 0;

  const auto record = [&](const char *kind, int axis,
                          const std::vector<double> &factors,
                          const Evaluation &e) {
    trace << step++ << "," << kind << "," << axis;
    for (double f : factors) trace << "," << f;
    trace << "," << e.over << "," << e.refused << "," << e.worst << "\n";
    trace.flush();
  };

  // f for the global factor goes through the stock adapter, which is
  // what a user would run; f for per-axis factors through the class.
  const auto globalF = [&](double k) {
    Evaluation e;
    for (const Planned &p : paths) {
      if (!p.ok) continue;
      const Judged j = stockAt(stock, p, k, certifier, false);
      if (!j.ok) ++e.refused;
      if (j.utilization_7 > 1.0) ++e.over;
      e.worst = std::max(e.worst, j.utilization_7);
    }
    return e;
  };
  const auto axisF = [&](const std::vector<double> &factors) {
    Evaluation e;
    for (const Planned &p : paths) {
      if (!p.ok) continue;
      const Judged j = perAxisAt(p, factors, certifier, false);
      if (!j.ok) ++e.refused;
      if (j.utilization_7 > 1.0) ++e.over;
      e.worst = std::max(e.worst, j.utilization_7);
    }
    return e;
  };
  // A refusal is not a timing anyone could use, so it counts against a
  // factor the same as a violation does. Reported if it ever happens.
  const auto clean = [](const Evaluation &e) {
    return e.over == 0 && e.refused == 0;
  };

  // ---- global k, by bisection
  double k = 1.0;
  {
    Evaluation at_one = globalF(1.0);
    record("global", 0, std::vector<double>(7, 1.0), at_one);
    if (!clean(at_one)) {
      double lo = 0.01, hi = 1.0;
      Evaluation at_lo = globalF(lo);
      record("global", 0, std::vector<double>(7, lo), at_lo);
      while (!clean(at_lo)) {
        lo /= 2.0;
        if (lo < 1e-4)
          throw std::runtime_error("no global factor down to 1e-4 is clean");
        RCLCPP_WARN(log, "lower bound not clean; halved to %g", lo);
        at_lo = globalF(lo);
        record("global", 0, std::vector<double>(7, lo), at_lo);
      }
      while (hi - lo > kTolerance) {
        const double mid = 0.5 * (lo + hi);
        const Evaluation e = globalF(mid);
        record("global", 0, std::vector<double>(7, mid), e);
        RCLCPP_INFO(log, "global k=%.6f: %d over, %d refused, worst %.4f", mid,
                    e.over, e.refused, e.worst);
        (clean(e) ? lo : hi) = mid;
      }
      k = lo;
    }
  }
  RCLCPP_INFO(log, "global k = %.6f", k);

  // ---- diagnostic scan; does not change k
  std::vector<std::pair<double, Evaluation>> scan;
  for (int i = 1; i <= 20; ++i) {
    const double s = 0.05 * i;
    const Evaluation e = globalF(s);
    record("scan", 0, std::vector<double>(7, s), e);
    scan.emplace_back(s, e);
  }

  // ---- per-axis TOTG at a uniform k must reproduce the stock adapter
  double check_max_difference = 0.0;
  for (const Planned &p : paths) {
    if (!p.ok) continue;
    const Judged a = stockAt(stock, p, k, certifier, false);
    const Judged b = perAxisAt(p, std::vector<double>(7, k), certifier, false);
    check_max_difference =
        std::max(check_max_difference, std::abs(a.duration - b.duration));
  }
  RCLCPP_INFO(log, "per-axis TOTG at uniform k vs stock adapter: largest "
                   "duration difference %.3g s", check_max_difference);

  // ---- per-axis, by coordinate ascent from k
  std::vector<double> factors(7, k);
  int passes = 0;
  for (; passes < 3;) {
    ++passes;
    double moved = 0.0;
    for (int axis = 0; axis < 7; ++axis) {
      double lo = factors[axis], hi = 1.0;
      std::vector<double> trial = factors;
      trial[axis] = hi;
      Evaluation e = axisF(trial);
      record("axis", axis + 1, trial, e);
      if (clean(e)) {
        lo = hi;
      } else {
        while (hi - lo > kTolerance) {
          const double mid = 0.5 * (lo + hi);
          trial[axis] = mid;
          e = axisF(trial);
          record("axis", axis + 1, trial, e);
          (clean(e) ? lo : hi) = mid;
        }
      }
      moved = std::max(moved, lo - factors[axis]);
      factors[axis] = lo;
      RCLCPP_INFO(log, "pass %d axis %d: k_%d = %.6f", passes, axis + 1,
                  axis + 1, lo);
    }
    if (moved <= kTolerance) break;
  }
  const Evaluation final_axis = axisF(factors);
  record("axis_final", 0, factors, final_axis);

  int planned = 0;
  for (const Planned &p : paths) planned += p.ok ? 1 : 0;

  std::ofstream yaml(out_dir / "coefficients.yaml");
  yaml << std::setprecision(17);
  yaml << "# GENERATED by derating_controller mode:=tune. Read by\n"
       << "# mode:=test. Fitted on the tuning set at " << kTuningPayload
       << " kg, judged on\n# joint_trajectory_controller's interpolation "
       << "every 1 ms (b); see\n# docs/derating_controller_preregistration.md.\n"
       << "check: controller_quintic_every_1ms_and_at_waypoints\n"
       << "tuning_payload_kg: " << kTuningPayload << "\n"
       << "ompl_seed: " << seed << "\n"
       << "tuning_queries_planned: " << planned << "\n"
       << "tuning_queries_total: " << paths.size() << "\n"
       << "acceleration_limit_rad_s2: "
       << model->getVariableBounds("lbr_iiwa_joint_1").max_acceleration_ << "\n"
       << "global_k: " << k << "\n"
       << "per_axis_k: [" << join(factors) << "]\n"
       << "per_axis_passes: " << passes << "\n"
       << "per_axis_final_over: " << final_axis.over << "\n"
       << "per_axis_final_worst: " << final_axis.worst << "\n"
       << "uniform_check_max_duration_difference_s: " << check_max_difference
       << "\n"
       << "scan:\n";
  for (const auto &[s, e] : scan)
    yaml << "  - {k: " << s << ", over: " << e.over << ", refused: "
         << e.refused << ", worst: " << e.worst << "}\n";
}

// ------------------------------------------------------------------ test
void test(const std::vector<Planned> &paths, const Adapter &stock,
          const Adapter &ours, const Certification &certifier,
          const std::string &coefficients_yaml,
          const std::filesystem::path &out_dir, const std::string &run_tag,
          const std::function<void(double)> &setPayload,
          const rclcpp::Logger &log) {
  const YAML::Node c = YAML::LoadFile(coefficients_yaml);
  const double k = c["global_k"].as<double>();
  std::vector<double> factors;
  for (const auto &f : c["per_axis_k"]) factors.push_back(f.as<double>());
  if (factors.size() != 7)
    throw std::runtime_error("per_axis_k must have seven entries");
  RCLCPP_INFO(log, "global k = %.6f, per-axis [%s]", k,
              join(factors, 6).c_str());

  std::ofstream table(out_dir / (run_tag + ".csv"));
  table << std::setprecision(10);
  table << "scenario,trial,planned,path_points";
  for (const char *m : {"totg", "global", "per_axis"}) {
    table << "," << m << "_ok," << m << "_duration_s";
    for (const char *kg : {"0kg", "7kg"})
      table << "," << m << "_samples_" << kg << "," << m << "_b_" << kg << "," << m
            << "_fine_" << kg;
  }
  for (const char *kg : {"0kg", "7kg"})
    table << ",ours_" << kg << "_ok,ours_" << kg << "_duration_s,ours_" << kg
          << "_samples,ours_" << kg << "_b,ours_" << kg << "_fine";
  for (const char *m : {"totg", "global", "per_axis", "ours_0kg", "ours_7kg"})
    for (const char *check : {"samples", "b", "fine"})
      table << "," << m << "_speed_" << check;
  table << "\n";

  for (const Planned &p : paths) {
    table << p.query.scenario << "," << p.query.trial << ","
          << (p.ok ? "yes" : "no") << "," << p.points;
    if (!p.ok) {
      table << std::string(3 * 8 + 2 * 5 + 5 * 3, ',') << "\n";
      continue;
    }
    std::vector<Verdict> speeds;
    for (const Judged &j : {stockAt(stock, p, 1.0, certifier),
                            stockAt(stock, p, k, certifier),
                            perAxisAt(p, factors, certifier)}) {
      speeds.push_back(j.at_0);
      table << "," << (j.ok ? "yes" : "no") << "," << j.duration << ","
            << j.at_0.samples << "," << j.at_0.controller << "," << j.at_0.fine << ","
            << j.at_7.samples << "," << j.at_7.controller << "," << j.at_7.fine;
    }
    for (double payload : {0.0, 7.0}) {
      setPayload(payload);
      planning_interface::MotionPlanResponse response;
      response.trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(
          *p.response.trajectory, true);
      response.error_code = p.response.error_code;
      response.planner_id = p.response.planner_id;
      ours.adapt(p.scene, p.request, response);
      const Verdict v = verdicts(*response.trajectory, certifier, {payload}).front();
      table << "," << (response.error_code ? "yes" : "no") << ","
            << response.trajectory->getDuration() << "," << v.samples << ","
            << v.controller << "," << v.fine;
      speeds.push_back(v);
    }
    for (const Verdict &v : speeds)
      table << "," << v.speed_samples << "," << v.speed_controller << ","
            << v.speed_fine;
    table << "\n";
    table.flush();
  }
  RCLCPP_INFO(log, "wrote %s", (out_dir / (run_tag + ".csv")).c_str());
}

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.allow_undeclared_parameters(true);
  auto node = std::make_shared<rclcpp::Node>("derating_controller", options);
  const rclcpp::Logger log = node->get_logger();
  try {
    const auto parameter = [&node](const std::string &name, auto fallback) {
      using T = decltype(fallback);
      if (!node->has_parameter(name)) node->declare_parameter<T>(name, fallback);
      return node->get_parameter(name).get_value<T>();
    };
    const std::string mode = parameter("mode", std::string());
    const std::string scenarios_yaml = parameter("scenarios_yaml", std::string());
    const std::string queries_yaml = parameter("queries_yaml", std::string());
    const std::string coefficients_yaml =
        parameter("coefficients_yaml", std::string());
    const std::filesystem::path output_dir(parameter("output_dir", std::string()));
    const std::string run_tag = parameter("run_tag", std::string("run"));
    const double planning_time = parameter("allowed_planning_time", 5.0);
    const int attempts = static_cast<int>(parameter("planning_attempts", 1L));
    const long seed = parameter("ompl_seed", 20261212L);
    if (mode != "tune" && mode != "test")
      throw std::runtime_error("mode must be tune or test, not '" + mode + "'");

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

    const auto setPayload = [&node](double kilograms) {
      const auto result = node->set_parameter(
          rclcpp::Parameter("torque_aware.payload_kg", kilograms));
      if (!result.successful)
        throw std::runtime_error("the adapter refused payload_kg: " +
                                 result.reason);
    };

    const std::vector<Planned> paths =
        planAll(scene, queries, model, *pipeline, planning_time, attempts, log);
    int planned = 0;
    for (const Planned &p : paths) planned += p.ok ? 1 : 0;
    RCLCPP_INFO(log, "%s: %d of %zu queries planned", mode.c_str(), planned,
                paths.size());

    if (mode == "tune")
      tune(paths, *stock, certifier, output_dir, model, seed, log);
    else
      test(paths, *stock, *ours, certifier, coefficients_yaml, output_dir,
           run_tag, setPayload, log);
  } catch (const std::exception &error) {
    RCLCPP_FATAL(log, "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
