#include "torque_aware_demo/demo_scene.hpp"

#include <stdexcept>

#include <geometric_shapes/shapes.h>
#include <moveit/planning_scene/planning_scene.hpp>
#include <yaml-cpp/yaml.h>

namespace torque_aware_demo {
namespace {

Eigen::Vector3d toVector3(const YAML::Node &node, const std::string &what) {
  if (!node || !node.IsSequence() || node.size() != 3)
    throw std::runtime_error(what + " needs three numbers");
  return {node[0].as<double>(), node[1].as<double>(), node[2].as<double>()};
}

Box toBox(const YAML::Node &node, const std::string &what) {
  Box box;
  box.center = toVector3(node["center"], what + ".center");
  box.size = toVector3(node["size"], what + ".size");
  if ((box.size.array() <= 0.0).any())
    throw std::runtime_error(what + " has a side of zero or less");
  return box;
}

moveit_msgs::msg::CollisionObject asMessage(const std::string &id,
                                            const Box &box,
                                            const std::string &frame_id) {
  moveit_msgs::msg::CollisionObject object;
  object.id = id;
  object.header.frame_id = frame_id;
  object.operation = moveit_msgs::msg::CollisionObject::ADD;
  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
  primitive.dimensions = {box.size.x(), box.size.y(), box.size.z()};
  geometry_msgs::msg::Pose pose;
  pose.position.x = box.center.x();
  pose.position.y = box.center.y();
  pose.position.z = box.center.z();
  pose.orientation.w = 1.0;
  object.primitives.push_back(primitive);
  object.primitive_poses.push_back(pose);
  return object;
}

std::string obstacleId(std::size_t index) {
  return "obstacle_" + std::to_string(index);
}

constexpr const char *kGroundId = "ground";

}  // namespace

const Scenario &Scene::scenario(const std::string &name) const {
  for (const Scenario &candidate : scenarios)
    if (candidate.name == name) return candidate;
  throw std::runtime_error("no scenario named " + name);
}

Scene loadScene(const std::string &path) {
  const YAML::Node root = YAML::LoadFile(path);
  Scene scene;
  scene.ground = toBox(root["ground_plane"], "ground_plane");
  for (const YAML::Node &link : root["ground_plane"]["ignored_links"])
    scene.ground_ignored_links.push_back(link.as<std::string>());
  for (const YAML::Node &entry : root["scenarios"]) {
    Scenario scenario;
    scenario.name = entry["name"].as<std::string>();
    std::size_t index = 0;
    for (const YAML::Node &obstacle : entry["obstacles"])
      scenario.obstacles.push_back(
          toBox(obstacle, scenario.name + " obstacle " +
                              std::to_string(index++)));
    scene.scenarios.push_back(std::move(scenario));
  }
  if (scene.scenarios.empty())
    throw std::runtime_error(path + " lists no scenarios");
  return scene;
}

std::vector<Query> loadQueries(const std::string &path) {
  const YAML::Node root = YAML::LoadFile(path);
  std::vector<Query> queries;
  for (const YAML::Node &entry : root["queries"]) {
    Query query;
    query.scenario = entry["scenario"].as<std::string>();
    query.trial = entry["trial"].as<int>();
    const auto read = [&entry](const char *key) {
      const YAML::Node &node = entry[key];
      Eigen::VectorXd values(static_cast<int>(node.size()));
      for (std::size_t axis = 0; axis < node.size(); ++axis)
        values(static_cast<int>(axis)) = node[axis].as<double>();
      return values;
    };
    query.start = read("start");
    query.goal = read("goal");
    if (query.start.size() != query.goal.size())
      throw std::runtime_error("start and goal disagree on how many joints "
                               "this arm has");
    queries.push_back(std::move(query));
  }
  if (queries.empty()) throw std::runtime_error(path + " lists no queries");
  return queries;
}

std::vector<std::string> objectIds(const Scene & /*scene*/,
                                   const Scenario &scenario) {
  std::vector<std::string> ids{kGroundId};
  for (std::size_t index = 0; index < scenario.obstacles.size(); ++index)
    ids.push_back(obstacleId(index));
  return ids;
}

std::vector<moveit_msgs::msg::CollisionObject> collisionObjects(
    const Scene &scene, const Scenario &scenario,
    const std::string &frame_id) {
  std::vector<moveit_msgs::msg::CollisionObject> objects{
      asMessage(kGroundId, scene.ground, frame_id)};
  for (std::size_t index = 0; index < scenario.obstacles.size(); ++index)
    objects.push_back(
        asMessage(obstacleId(index), scenario.obstacles[index], frame_id));
  return objects;
}

void applyScenario(planning_scene::PlanningScene &planning_scene,
                   const Scene &scene, const Scenario &scenario) {
  const auto add = [&planning_scene](const std::string &id, const Box &box) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = box.center;
    planning_scene.getWorldNonConst()->addToObject(
        id,
        std::make_shared<const shapes::Box>(box.size.x(), box.size.y(),
                                            box.size.z()),
        pose);
  };
  add(kGroundId, scene.ground);
  for (std::size_t index = 0; index < scenario.obstacles.size(); ++index)
    add(obstacleId(index), scenario.obstacles[index]);

  // The arm stands on the floor, so without this the start
  // configuration is in collision and nothing plans. The prototype made
  // the same exemption, for the same link.
  for (const std::string &link : scene.ground_ignored_links)
    planning_scene.getAllowedCollisionMatrixNonConst().setEntry(kGroundId,
                                                                link, true);
}

}  // namespace torque_aware_demo
