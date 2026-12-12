// The demo's inputs are generated at build time out of the golden
// data. These tests check what the generator claims to have done,
// because every one of these failures is silent: a URDF whose meshes do
// not resolve shows an arm made of nothing, a placeholder velocity
// limit makes the stock parameterization look six times better than it
// is, and a box of the wrong size changes both methods equally and
// looks like no bug at all.
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>
#include <yaml-cpp/yaml.h>

#include "torque_aware_demo/demo_scene.hpp"

namespace {

const std::filesystem::path kGenerated(TAT_DEMO_GENERATED);

std::string read(const std::filesystem::path &path) {
  std::ifstream in(path);
  EXPECT_TRUE(in.good()) << "missing " << path;
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

/// package://torque_aware_demo/models/... -> the staged file.
std::filesystem::path resolve(const std::string &uri) {
  const std::string prefix = "package://torque_aware_demo/";
  EXPECT_EQ(uri.rfind(prefix, 0), 0u) << uri << " is not a package:// URI";
  return kGenerated / uri.substr(prefix.size());
}

}  // namespace

TEST(GeneratedUrdf, ParsesAndNamesSevenJoints) {
  for (const char *name : {"model.urdf", "model_convex_collision.urdf"}) {
    const auto model = urdf::parseURDF(read(kGenerated / "models/kuka_iiwa" / name));
    ASSERT_TRUE(model) << name;
    int movable = 0;
    for (const auto &[joint_name, joint] : model->joints_)
      if (joint->type != urdf::Joint::FIXED) ++movable;
    EXPECT_EQ(movable, 7) << name;
  }
}

TEST(GeneratedUrdf, EveryMeshResolvesToAFileThatExists) {
  for (const char *name : {"model.urdf", "model_convex_collision.urdf"}) {
    const std::string text = read(kGenerated / "models/kuka_iiwa" / name);
    EXPECT_EQ(text.find("filename=\"meshes/"), std::string::npos)
        << name << " still has a path PyBullet would resolve and MoveIt "
                   "would not";
    std::size_t at = 0, found = 0;
    while ((at = text.find("filename=\"", at)) != std::string::npos) {
      at += 10;
      const std::size_t end = text.find('"', at);
      ASSERT_NE(end, std::string::npos);
      const std::filesystem::path mesh = resolve(text.substr(at, end - at));
      EXPECT_TRUE(std::filesystem::exists(mesh)) << mesh << " in " << name;
      ++found;
      at = end;
    }
    EXPECT_GE(found, 16u) << name << ": a visual and a collision mesh per link";
  }
}

TEST(GeneratedUrdf, CarriesTheRealLimitsAndNotThePlaceholders) {
  const auto model =
      urdf::parseURDF(read(kGenerated / "models/kuka_iiwa/model.urdf"));
  ASSERT_TRUE(model);
  // KUKA's published figures for the LBR iiwa 7 R800, in axis order.
  const double effort[7] = {176, 176, 110, 110, 110, 40, 40};
  const double velocity[7] = {1.710423, 1.710423, 1.745329,
                              2.268928, 2.443461, 3.141593, 3.141593};
  for (int axis = 0; axis < 7; ++axis) {
    const auto joint =
        model->getJoint("lbr_iiwa_joint_" + std::to_string(axis + 1));
    ASSERT_TRUE(joint) << axis;
    ASSERT_TRUE(joint->limits);
    EXPECT_NE(joint->limits->effort, 300.0)
        << "axis " << axis + 1 << " still carries the 300 Nm placeholder";
    EXPECT_NE(joint->limits->velocity, 10.0)
        << "axis " << axis + 1 << " still carries the 10 rad/s placeholder";
    EXPECT_NEAR(joint->limits->effort, effort[axis], 1e-9);
    EXPECT_NEAR(joint->limits->velocity, velocity[axis], 1e-6);
  }
}

TEST(GeneratedUrdf, HasMockHardwareStartingWhereThePrototypeDid) {
  const std::string text = read(kGenerated / "models/kuka_iiwa/model.urdf");
  EXPECT_NE(text.find("mock_components/GenericSystem"), std::string::npos);
  // Compared as numbers, not as text: the generator writes whatever
  // round-trips the JSON exactly, which for 0.4 is 0.40000000000000002.
  std::vector<double> initial;
  const std::string tag = "<param name=\"initial_value\">";
  for (std::size_t at = text.find(tag); at != std::string::npos;
       at = text.find(tag, at + 1))
    initial.push_back(std::stod(text.substr(at + tag.size())));
  // The prototype's start configuration, which the manifest records.
  const std::vector<double> expected{0.0, 0.4, 0.0, -1.0, 0.0, 1.0, 0.0};
  ASSERT_EQ(initial.size(), expected.size());
  for (std::size_t axis = 0; axis < expected.size(); ++axis)
    EXPECT_NEAR(initial[axis], expected[axis], 1e-12) << "axis " << axis + 1;
}

TEST(GeneratedJointLimits, GiveEveryAxisAVelocityAndAnAcceleration) {
  const YAML::Node root =
      YAML::LoadFile((kGenerated / "config/joint_limits.yaml").string());
  const YAML::Node limits =
      root["/**"]["ros__parameters"]["robot_description_planning"]
          ["joint_limits"];
  ASSERT_TRUE(limits) << "the file is not shaped like ROS parameters";
  for (int axis = 1; axis <= 7; ++axis) {
    const YAML::Node joint = limits["lbr_iiwa_joint_" + std::to_string(axis)];
    ASSERT_TRUE(joint) << axis;
    EXPECT_TRUE(joint["has_velocity_limits"].as<bool>());
    EXPECT_TRUE(joint["has_acceleration_limits"].as<bool>());
    EXPECT_GT(joint["max_velocity"].as<double>(), 0.0);
    EXPECT_LT(joint["max_velocity"].as<double>(), 10.0)
        << "that is the URDF placeholder, not a published limit";
    EXPECT_DOUBLE_EQ(joint["max_acceleration"].as<double>(), 60.0);
  }
}

TEST(GeneratedScenarios, AreTheThreeRecordedScenes) {
  const auto scene = torque_aware_demo::loadScene(
      (kGenerated / "config/scenarios.yaml").string());
  std::set<std::string> names;
  for (const auto &scenario : scene.scenarios) names.insert(scenario.name);
  EXPECT_EQ(names, (std::set<std::string>{"single_box", "large_box",
                                          "narrow_passage"}));
  EXPECT_EQ(scene.scenario("single_box").obstacles.size(), 1u);
  EXPECT_EQ(scene.scenario("large_box").obstacles.size(), 1u);
  EXPECT_EQ(scene.scenario("narrow_passage").obstacles.size(), 2u);
  for (const auto &scenario : scene.scenarios)
    for (const auto &box : scenario.obstacles)
      EXPECT_TRUE((box.size.array() > 0.0).all()) << scenario.name;
}

TEST(GeneratedScenarios, GroundKeepsTheRecordedFloorHeight) {
  const YAML::Node root =
      YAML::LoadFile((kGenerated / "config/scenarios.yaml").string());
  const YAML::Node ground = root["ground_plane"];
  const double top = ground["center"][2].as<double>() +
                     0.5 * ground["size"][2].as<double>();
  const double recorded = ground["recorded_center"][2].as<double>() +
                          0.5 * ground["recorded_size"][2].as<double>();
  // The substitute box is small enough to render; what has to survive
  // is the surface the arm stands on.
  EXPECT_NEAR(top, recorded, 1e-12);
  EXPECT_LT(ground["size"][0].as<double>(),
            ground["recorded_size"][0].as<double>());
  // Still far wider than the arm can reach, so no motion can tell the
  // two apart.
  EXPECT_GT(ground["size"][0].as<double>(), 2.0);
}

TEST(GeneratedQueries, AreTheChallengingTrialsAndAllStartTogether) {
  const auto queries = torque_aware_demo::loadQueries(
      (kGenerated / "config/queries.yaml").string());
  EXPECT_EQ(queries.size(), 60u) << "20 challenging trials in each of 3 scenes";
  std::set<std::string> scenarios;
  for (const auto &query : queries) {
    scenarios.insert(query.scenario);
    EXPECT_EQ(query.start.size(), 7);
    EXPECT_EQ(query.goal.size(), 7);
    // Every recorded trial leaves from the same configuration.
    EXPECT_TRUE(query.start.isApprox(queries.front().start, 1e-12))
        << query.scenario << " trial " << query.trial;
    EXPECT_FALSE(query.goal.isApprox(query.start, 1e-6));
  }
  EXPECT_EQ(scenarios.size(), 3u);
}
