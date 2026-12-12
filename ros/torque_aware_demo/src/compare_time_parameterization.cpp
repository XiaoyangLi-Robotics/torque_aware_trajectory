// Times the same planned path twice -- once with MoveIt's stock
// time-optimal parameterization, once with the torque-aware one --
// across every recorded query, picks the demo query by the rule in the
// README, and writes out what the plots are drawn from.
//
// Two things here are deliberate and worth stating.
//
// First, the path is planned ONCE and handed to both. RRTConnect is
// randomised: planning twice would give two different paths, and the
// difference between their durations would be mostly the planner.
// Running both adapters over one path measures the timing and nothing
// else.
//
// Second, both are the real pluginlib plugins, loaded by name and
// initialized the way a planning pipeline initializes them. Calling
// TOPP-RA and TOTG directly from here would be easier and would prove
// less: what is being compared is what MoveIt would actually run.
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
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
#include <tat/torque_checker.hpp>
#include <torque_aware_trajectory_ros/certification.hpp>

#include "torque_aware_demo/demo_scene.hpp"

namespace {

using torque_aware_demo::Query;
using torque_aware_demo::Scenario;
using torque_aware_demo::Scene;
using Adapter = planning_interface::PlanningResponseAdapter;

constexpr const char *kGroup = "manipulator";

/// What one query produced, for one method.
struct Timing {
  bool ok = false;
  std::string note;
  double duration = 0.0;
  double max_utilization = 0.0;  ///< at the payload it was judged at
};

struct Outcome {
  Query query;
  bool planned = false;
  int path_points = 0;
  Timing totg, ours;  ///< both at the selection payload
  /// Ours with the torque recheck turned off, on the same path: what
  /// the recheck costs, measured rather than estimated. Not part of the
  /// selection rule, which is stated for the plugin as shipped.
  Timing plain;
  double difference = 0.0;
  /// The path the two timings above were measured on. Kept rather than
  /// replanned: the planner is randomised, so a second call would
  /// return a different path, and the curves would be drawn from
  /// something other than the query the rule chose.
  planning_interface::MotionPlanResponse path;
};

/// Positions, velocities and accelerations of a timed trajectory, in
/// the library's joint order.
struct Samples {
  Eigen::VectorXd times;
  Eigen::MatrixXd positions, velocities, accelerations;
};

Samples sampleOf(const robot_trajectory::RobotTrajectory &trajectory,
                 const torque_aware_trajectory_ros::Certification &certifier) {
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
  // The group's order is not the model's; names reconcile them.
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
  // Both parameterizations are asked for the full limits. Scaling
  // either one down would be scaling the comparison.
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

/// Run one adapter over a copy of the planned response.
Timing time(const Adapter &adapter,
            const planning_scene::PlanningSceneConstPtr &scene,
            const planning_interface::MotionPlanRequest &request,
            const planning_interface::MotionPlanResponse &planned,
            const torque_aware_trajectory_ros::Certification &certifier,
            double payload, Samples *samples) {
  planning_interface::MotionPlanResponse response;
  response.trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(
      *planned.trajectory, true);
  response.error_code = planned.error_code;
  response.planner_id = planned.planner_id;
  adapter.adapt(scene, request, response);

  Timing timing;
  if (!response.error_code) {
    timing.note = "adapter refused it: " +
                  std::string(response.error_code.message.empty()
                                  ? "no reason given"
                                  : response.error_code.message);
    // A refusal still leaves a trajectory behind, and the point of the
    // plot is to show what it would have asked of the motors.
  }
  const Samples got = sampleOf(*response.trajectory, certifier);
  const tat::TorqueCertificate torque =
      certifier.asGiven(got.times, got.positions, got.velocities,
                        got.accelerations, payload);
  timing.ok = static_cast<bool>(response.error_code);
  timing.duration = response.trajectory->getDuration();
  timing.max_utilization = torque.max_utilization;
  if (samples != nullptr) *samples = got;
  return timing;
}

void writeUtilization(const std::filesystem::path &path, const Samples &samples,
                      const tat::TorqueCertificate &torque,
                      const Eigen::VectorXd &limits) {
  std::ofstream out(path);
  if (!out) throw std::runtime_error("cannot write " + path.string());
  out << "time_s";
  for (int axis = 0; axis < limits.size(); ++axis)
    out << ",axis_" << axis + 1;
  out << "\n";
  out.precision(9);
  for (int row = 0; row < samples.times.size(); ++row) {
    out << samples.times(row);
    for (int axis = 0; axis < limits.size(); ++axis)
      out << "," << std::abs(torque.torques(row, axis)) / limits(axis);
    out << "\n";
  }
}

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.allow_undeclared_parameters(true);
  auto node = std::make_shared<rclcpp::Node>("compare_time_parameterization",
                                             options);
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
    const double selection_payload = parameter("selection_payload_kg", 7.0);
    const std::vector<double> plot_payloads =
        parameter("plot_payloads_kg", std::vector<double>{0.0, 7.0});
    const double planning_time = parameter("allowed_planning_time", 5.0);
    // One attempt, not several. MoveIt runs multiple planning attempts
    // in parallel threads and keeps the shortest path; which one wins
    // depends on thread scheduling, and each thread draws from the
    // global OMPL generator in whatever order it gets there. Seeding
    // that generator then buys nothing -- two runs of this tool chose
    // different demo queries. With one attempt the seed means what it
    // says and the rule picks the same query every time.
    const int attempts = static_cast<int>(parameter("planning_attempts", 1L));
    const long seed = parameter("ompl_seed", 20261212L);

    // Before anything that could construct one, because OMPL seeds its
    // global generator from the clock otherwise. It is not enough on
    // its own -- see the README on why this run is recorded rather
    // than recomputed -- but it removes the one source of variation
    // that is ours to remove.
    ompl::RNG::setSeed(static_cast<std::uint32_t>(seed));

    std::filesystem::create_directories(output_dir);
    const Scene scene = torque_aware_demo::loadScene(scenarios_yaml);
    const std::vector<Query> queries =
        torque_aware_demo::loadQueries(queries_yaml);

    robot_model_loader::RobotModelLoader loader(node, "robot_description");
    const moveit::core::RobotModelPtr model = loader.getModel();
    if (!model) throw std::runtime_error("no robot model");

    torque_aware_trajectory_ros::Certification certifier(
        torque_aware_trajectory_ros::Certification::Parameters::declare(
            node, "torque_aware"));

    auto pipeline = std::make_shared<planning_pipeline::PlanningPipeline>(
        model, node, "ompl_raw");

    pluginlib::ClassLoader<Adapter> adapters(
        "moveit_core", "planning_interface::PlanningResponseAdapter");
    const auto totg = adapters.createUniqueInstance(
        "default_planning_response_adapters/AddTimeOptimalParameterization");
    const auto ours = adapters.createUniqueInstance(
        "torque_aware_trajectory_ros/TorqueAwareTimeParameterization");
    const auto plain = adapters.createUniqueInstance(
        "torque_aware_trajectory_ros/TorqueAwareTimeParameterization");
    // "stock", not "totg": the plugin's own parameters are declared
    // under a totg. prefix within whatever namespace it is given, so
    // initializing it as "totg" would ask for totg.totg.resample_dt.
    // Getting this wrong is silent -- it just keeps its defaults, and
    // its curve comes out sampled five times more coarsely than ours.
    totg->initialize(node, "stock");
    ours->initialize(node, "torque_aware");
    plain->initialize(node, "torque_aware_plain");

    // The payload is a runtime parameter, so switching loads is a
    // parameter set and not a restart. The plots below rely on it.
    const auto setPayload = [&node, &log](double kilograms) {
      for (const char *name :
           {"torque_aware.payload_kg", "torque_aware_plain.payload_kg"}) {
        const auto result =
            node->set_parameter(rclcpp::Parameter(name, kilograms));
        if (!result.successful)
          throw std::runtime_error(std::string("the adapter refused ") +
                                   name + " = " + std::to_string(kilograms) +
                                   ": " + result.reason);
      }
      RCLCPP_INFO(log, "payload is now %.3f kg, with no restart", kilograms);
    };

    std::ofstream table(output_dir / "comparison.csv");
    // accepted: did the adapter leave the response successful? The
    // stock one never looks at torque, so it always does. Ours marks
    // the response failed when it cannot vouch for the timing it
    // produced, which is the column worth reading.
    table << "scenario,trial,planned,path_points,totg_duration_s,"
             "ours_duration_s,difference_s,totg_max_utilization,"
             "ours_max_utilization,totg_accepted,ours_accepted,"
             "selected,plain_duration_s,plain_max_utilization,"
             "plain_accepted\n";
    table.precision(9);

    std::ofstream chosen(output_dir / "demo_queries.yaml");
    chosen << "# GENERATED by compare_time_parameterization.\n"
           << "#\n"
           << "# One query per scenario, picked by the rule in the README:\n"
           << "# of the recorded challenging queries, the one whose\n"
           << "# difference between the two timings at "
           << selection_payload << " kg is closest to\n"
           << "# the median of those differences. OMPL seed " << seed
           << ".\n"
           << "queries:\n";
    chosen.precision(17);

    for (const Scenario &scenario : scene.scenarios) {
      auto planning_scene =
          std::make_shared<planning_scene::PlanningScene>(model);
      torque_aware_demo::applyScenario(*planning_scene, scene, scenario);

      setPayload(selection_payload);
      std::vector<Outcome> outcomes;
      for (const Query &query : queries) {
        if (query.scenario != scenario.name) continue;
        Outcome outcome;
        outcome.query = query;
        const auto request =
            requestFor(model, query, planning_time, attempts);
        planning_interface::MotionPlanResponse planned;
        const bool found =
            pipeline->generatePlan(planning_scene, request, planned);
        if (!found || !planned.error_code || !planned.trajectory ||
            planned.trajectory->empty()) {
          RCLCPP_WARN(log, "%s trial %d: no plan (%s)", scenario.name.c_str(),
                      query.trial, planned.error_code.message.c_str());
          outcomes.push_back(outcome);
          continue;
        }
        outcome.planned = true;
        outcome.path = planned;
        outcome.path_points =
            static_cast<int>(planned.trajectory->getWayPointCount());
        outcome.totg = time(*totg, planning_scene, request, planned, certifier,
                            selection_payload, nullptr);
        outcome.ours = time(*ours, planning_scene, request, planned, certifier,
                            selection_payload, nullptr);
        outcome.plain = time(*plain, planning_scene, request, planned,
                             certifier, selection_payload, nullptr);
        outcome.difference = outcome.ours.duration - outcome.totg.duration;
        outcomes.push_back(outcome);
      }

      // The rule: the median difference, and the query that sits
      // closest to it. An even count has no middle element, so this
      // takes the lower of the two middles -- stated here rather than
      // left to a library's idea of a median, because which one it is
      // decides which query the demo shows.
      std::vector<double> differences;
      for (const Outcome &outcome : outcomes)
        if (outcome.planned) differences.push_back(outcome.difference);
      if (differences.empty())
        throw std::runtime_error("nothing planned in scenario " +
                                 scenario.name);
      std::sort(differences.begin(), differences.end());
      const double median = differences[(differences.size() - 1) / 2];
      const Outcome *selected = nullptr;
      for (const Outcome &outcome : outcomes) {
        if (!outcome.planned) continue;
        if (selected == nullptr ||
            std::abs(outcome.difference - median) <
                std::abs(selected->difference - median))
          selected = &outcome;
      }

      for (const Outcome &outcome : outcomes) {
        table << scenario.name << "," << outcome.query.trial << ","
              << (outcome.planned ? "yes" : "no") << "," << outcome.path_points
              << "," << outcome.totg.duration << "," << outcome.ours.duration
              << "," << outcome.difference << ","
              << outcome.totg.max_utilization << ","
              << outcome.ours.max_utilization << ","
              << (outcome.totg.ok ? "yes" : "no") << ","
              << (outcome.ours.ok ? "yes" : "no") << ","
              << (&outcome == selected ? "yes" : "no") << ","
              << outcome.plain.duration << ","
              << outcome.plain.max_utilization << ","
              << (outcome.plain.ok ? "yes" : "no") << "\n";
      }
      RCLCPP_INFO(log,
                  "%s: %zu of %zu planned, median difference %.4f s, "
                  "showing trial %d at %.4f s",
                  scenario.name.c_str(), differences.size(), outcomes.size(),
                  median, selected->query.trial, selected->difference);

      chosen << "  - scenario: " << scenario.name << "\n"
             << "    trial: " << selected->query.trial << "\n"
             << "    difference_s: " << selected->difference << "\n"
             << "    median_difference_s: " << median << "\n    start: [";
      for (int axis = 0; axis < selected->query.start.size(); ++axis)
        chosen << (axis ? ", " : "") << selected->query.start(axis);
      chosen << "]\n    goal: [";
      for (int axis = 0; axis < selected->query.goal.size(); ++axis)
        chosen << (axis ? ", " : "") << selected->query.goal(axis);
      chosen << "]\n";

      // Now the four curves, on the selected query: each method timed
      // once per payload, and the torque it demands evaluated for the
      // arm carrying that payload. The stock method's timing does not
      // change with the load -- that is the whole finding -- but what
      // it asks of the motors does.
      const auto request =
          requestFor(model, selected->query, planning_time, attempts);
      const planning_interface::MotionPlanResponse &planned = selected->path;

      std::ofstream summary(output_dir /
                            ("curves_" + scenario.name + ".csv"));
      summary << "method,payload_kg,duration_s,max_utilization,samples,"
                 "certified\n";
      summary.precision(9);
      for (double payload : plot_payloads) {
        setPayload(payload);
        for (const auto &[name, adapter] :
             std::vector<std::pair<std::string, const Adapter *>>{
                 {"totg", totg.get()}, {"torque_aware", ours.get()}}) {
          Samples samples;
          const Timing timing = time(*adapter, planning_scene, request,
                                     planned, certifier, payload, &samples);
          const tat::TorqueCertificate torque = certifier.asGiven(
              samples.times, samples.positions, samples.velocities,
              samples.accelerations, payload);
          const Eigen::VectorXd limits =
              certifier.modelFor(payload).limits().torque;
          char payload_tag[32];
          std::snprintf(payload_tag, sizeof payload_tag, "%.0fkg", payload);
          writeUtilization(output_dir / ("utilization_" + scenario.name + "_" +
                                         name + "_" + payload_tag + ".csv"),
                           samples, torque, limits);
          summary << name << "," << payload << "," << timing.duration << ","
                  << torque.max_utilization << "," << samples.times.size()
                  << "," << (torque.certified ? "yes" : "no") << "\n";
          RCLCPP_INFO(log, "%s %s at %.0f kg: %.3f s, peak %.1f%% of limit%s",
                      scenario.name.c_str(), name.c_str(), payload,
                      timing.duration, 100.0 * torque.max_utilization,
                      torque.certified ? "" : "  <-- OVER");
        }
      }
    }
    RCLCPP_INFO(log, "wrote %s", output_dir.string().c_str());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(node->get_logger(), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
