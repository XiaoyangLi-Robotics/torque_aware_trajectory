// Drives the running system: puts each scene in front of move_group,
// asks it to plan the query the selection rule picked, and executes the
// result on the mock hardware. Twice per scene -- unloaded, then
// carrying 7 kg -- with the payload changed by setting a parameter on
// the running move_group rather than by restarting it.
//
// This is the one program in the repository that talks to a real
// MoveIt stack over the wire. Everything it reports comes back from
// move_group; it computes nothing itself.
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <moveit/collision_detection/collision_matrix.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>

#include "torque_aware_demo/demo_scene.hpp"

using namespace std::chrono_literals;

namespace {

constexpr const char *kGroup = "manipulator";
constexpr const char *kMoveGroup = "/move_group";

/// Put one scenario's geometry into the planning scene move_group is
/// using, and let the floor through where it touches the base.
void showScene(const rclcpp::Node::SharedPtr &node,
               const torque_aware_demo::Scene &scene,
               const torque_aware_demo::Scenario &scenario,
               const std::string &frame_id) {
  auto get = node->create_client<moveit_msgs::srv::GetPlanningScene>(
      "/get_planning_scene");
  auto apply = node->create_client<moveit_msgs::srv::ApplyPlanningScene>(
      "/apply_planning_scene");
  if (!get->wait_for_service(10s) || !apply->wait_for_service(10s))
    throw std::runtime_error("move_group is not offering its planning scene "
                             "services");

  auto question = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  question->components.components =
      moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
  // wait_for, not spin_until_future_complete: something else is
  // already spinning this node, and two spinners on one node is a
  // deadlock waiting for a quiet afternoon.
  auto pending = get->async_send_request(question);
  if (pending.wait_for(10s) != std::future_status::ready)
    throw std::runtime_error("could not read the current planning scene");

  // Round-tripping through the class rather than editing the message:
  // the matrix is a square of names and flags, and adding a row by
  // hand is how an off-by-one gets into a safety check.
  collision_detection::AllowedCollisionMatrix allowed(
      pending.get()->scene.allowed_collision_matrix);
  for (const std::string &link : scene.ground_ignored_links)
    allowed.setEntry("ground", link, true);

  auto change = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
  change->scene.is_diff = true;
  change->scene.world.collision_objects =
      torque_aware_demo::collisionObjects(scene, scenario, frame_id);
  allowed.getMessage(change->scene.allowed_collision_matrix);
  auto applied = apply->async_send_request(change);
  if (applied.wait_for(10s) != std::future_status::ready ||
      !applied.get()->success)
    throw std::runtime_error("move_group would not take the scene");
}

void clearScene(const rclcpp::Node::SharedPtr &node,
                const torque_aware_demo::Scene &scene,
                const torque_aware_demo::Scenario &scenario) {
  auto apply = node->create_client<moveit_msgs::srv::ApplyPlanningScene>(
      "/apply_planning_scene");
  auto change = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
  change->scene.is_diff = true;
  for (const std::string &id : torque_aware_demo::objectIds(scene, scenario)) {
    moveit_msgs::msg::CollisionObject object;
    object.id = id;
    object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    change->scene.world.collision_objects.push_back(object);
  }
  auto applied = apply->async_send_request(change);
  applied.wait_for(10s);
}

double durationOf(const moveit::planning_interface::MoveGroupInterface::Plan &plan) {
  const auto &points = plan.trajectory.joint_trajectory.points;
  if (points.empty()) return 0.0;
  return rclcpp::Duration(points.back().time_from_start).seconds();
}

// RRTConnect is randomised and MoveIt validates the retimed trajectory
// at a finer resolution than the planner checked the path at, so a
// path that grazes an obstacle is occasionally found and then thrown
// out downstream. That is MoveIt working as intended; for a demo it
// means trying again rather than stopping. Each retry is logged, so a
// scene that needs them every time is visible rather than hidden.
bool retry(const rclcpp::Logger &log, const std::string &what, int attempts,
           const std::function<bool()> &once) {
  for (int attempt = 1; attempt <= attempts; ++attempt) {
    if (once()) return true;
    RCLCPP_WARN(log, "%s failed on attempt %d of %d, planning again",
                what.c_str(), attempt, attempts);
  }
  return false;
}

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("run_demo", options);
  const rclcpp::Logger log = node->get_logger();

  const auto parameter = [&node](const std::string &name, auto fallback) {
    using T = decltype(fallback);
    if (!node->has_parameter(name)) node->declare_parameter<T>(name, fallback);
    return node->get_parameter(name).get_value<T>();
  };
  const std::string scenarios_yaml = parameter("scenarios_yaml", std::string());
  const std::string queries_yaml = parameter("demo_queries_yaml", std::string());
  const std::vector<double> payloads =
      parameter("payloads_kg", std::vector<double>{0.0, 7.0});
  const double dwell = parameter("dwell_s", 1.5);

  // MoveGroupInterface needs its node spinning before it will report a
  // current state, so the executor starts first and everything below
  // talks to a live node.
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor] { executor.spin(); });

  try {
    const auto scene = torque_aware_demo::loadScene(scenarios_yaml);
    const auto queries = torque_aware_demo::loadQueries(queries_yaml);

    moveit::planning_interface::MoveGroupInterface arm(node, kGroup);
    arm.setPlanningTime(parameter("allowed_planning_time", 5.0));
    arm.setNumPlanningAttempts(
        static_cast<int>(parameter("planning_attempts", 4L)));
    arm.setMaxVelocityScalingFactor(1.0);
    arm.setMaxAccelerationScalingFactor(1.0);

    // Async, not SyncParametersClient: the synchronous one keeps an
    // executor of its own and adds this node to it on every call, which
    // throws outright once the node is already being spun here.
    auto payload_client =
        std::make_shared<rclcpp::AsyncParametersClient>(node, kMoveGroup);
    if (!payload_client->wait_for_service(20s))
      throw std::runtime_error("move_group is not answering parameter calls");

    for (const auto &query : queries) {
      const auto &scenario = scene.scenario(query.scenario);
      showScene(node, scene, scenario, arm.getPlanningFrame());
      RCLCPP_INFO(log, "scene: %s", scenario.name.c_str());

      for (double payload : payloads) {
        // The arm does not get reloaded, relaunched or reconfigured:
        // one parameter on the running move_group, and the next plan is
        // timed for the new load.
        auto pending = payload_client->set_parameters(
            {rclcpp::Parameter("ompl.payload_kg", payload)});
        if (pending.wait_for(10s) != std::future_status::ready)
          throw std::runtime_error("move_group did not answer the payload");
        const auto results = pending.get();
        if (results.empty() || !results.front().successful)
          throw std::runtime_error("move_group refused the payload");
        RCLCPP_INFO(log, "payload set to %.1f kg on the running move_group",
                    payload);

        const bool reached = retry(log, "the move back to the start", 5,
                                   [&arm, &query] {
                                     arm.setStartStateToCurrentState();
                                     arm.setJointValueTarget(std::vector<double>(
                                         query.start.data(),
                                         query.start.data() +
                                             query.start.size()));
                                     return static_cast<bool>(arm.move());
                                   });
        if (!reached)
          throw std::runtime_error("could not get back to the start pose");
        std::this_thread::sleep_for(
            std::chrono::milliseconds(static_cast<int>(1000 * dwell)));

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        const bool planned = retry(log, "the plan to the goal", 5,
                                   [&arm, &plan, &query] {
                                     arm.setStartStateToCurrentState();
                                     arm.setJointValueTarget(std::vector<double>(
                                         query.goal.data(),
                                         query.goal.data() +
                                             query.goal.size()));
                                     return static_cast<bool>(arm.plan(plan));
                                   });
        if (!planned)
          throw std::runtime_error("move_group could not plan " +
                                   scenario.name);
        RCLCPP_INFO(log, "%s at %.1f kg: %zu points, %.3f s",
                    scenario.name.c_str(), payload,
                    plan.trajectory.joint_trajectory.points.size(),
                    durationOf(plan));
        if (!arm.execute(plan))
          throw std::runtime_error("the controller refused the trajectory");
        std::this_thread::sleep_for(
            std::chrono::milliseconds(static_cast<int>(1000 * dwell)));
      }
      clearScene(node, scene, scenario);
    }

    RCLCPP_INFO(log, "done");
  } catch (const std::exception &error) {
    RCLCPP_FATAL(node->get_logger(), "%s", error.what());
    executor.cancel();
    spinner.join();
    rclcpp::shutdown();
    return 1;
  }
  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
