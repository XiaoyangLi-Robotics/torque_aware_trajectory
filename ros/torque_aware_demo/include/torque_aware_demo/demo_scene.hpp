#ifndef TORQUE_AWARE_DEMO_DEMO_SCENE_HPP
#define TORQUE_AWARE_DEMO_DEMO_SCENE_HPP

#include <Eigen/Geometry>
#include <string>
#include <vector>

#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit/planning_scene/planning_scene.hpp>

namespace torque_aware_demo {

struct Box {
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  /// Full side lengths, as the recorded scene states them and as
  /// PyBullet's getCollisionShapeData reports them -- not half extents.
  Eigen::Vector3d size = Eigen::Vector3d::Zero();
};

struct Scenario {
  std::string name;
  std::vector<Box> obstacles;
};

struct Scene {
  Box ground;
  /// Links the floor is not checked against. The prototype exempted the
  /// base link, which rests on it.
  std::vector<std::string> ground_ignored_links;
  std::vector<Scenario> scenarios;

  const Scenario &scenario(const std::string &name) const;
};

struct Query {
  std::string scenario;
  int trial = 0;
  Eigen::VectorXd start, goal;
};

/// Read config/scenarios.yaml, which the build generates from the
/// golden scene.
Scene loadScene(const std::string &path);

/// Read config/queries.yaml, likewise generated from the recorded
/// trials.
std::vector<Query> loadQueries(const std::string &path);

/// The obstacles of one scenario plus the floor, as messages, for a
/// planning scene that lives in another process.
std::vector<moveit_msgs::msg::CollisionObject> collisionObjects(
    const Scene &scene, const Scenario &scenario,
    const std::string &frame_id);

/// The same geometry, put straight into a scene this process owns.
/// Also sets the floor's exemptions in the allowed-collision matrix.
void applyScenario(planning_scene::PlanningScene &planning_scene,
                   const Scene &scene, const Scenario &scenario);

/// Every obstacle id this module creates, so a caller can remove them.
std::vector<std::string> objectIds(const Scene &scene,
                                   const Scenario &scenario);

}  // namespace torque_aware_demo

#endif  // TORQUE_AWARE_DEMO_DEMO_SCENE_HPP
