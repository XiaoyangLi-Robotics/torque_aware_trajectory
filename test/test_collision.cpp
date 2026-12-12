#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include "golden.hpp"
#include "tat/collision_checker.hpp"
#include "tat/robot_model.hpp"

namespace {

constexpr int kDof = 7;

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}

/// Distance from the arm to the obstacles, against what PyBullet
/// reported for the same 200 configurations in each of the three
/// scenes.
///
/// No tolerance is asserted. There is a known reason for the two to
/// disagree and the point of this test is to measure it: PyBullet
/// collides a dynamic body using the convex hull of each link's mesh,
/// while coal here uses the mesh itself. The hull contains the mesh, so
/// PyBullet's distances can only be the smaller ones, and only where
/// the nearest part of a link is a concavity. coal in this install was
/// built without qhull -- its convexHull entry point is declared in the
/// headers but absent from the library -- so hulls are not available to
/// match it exactly.
TEST(Collision, AgainstThePrototypesDistances) {
  const auto scene = tat_test::readJson("scene.json");
  const auto configurations = tat_test::readCsv("collision_configurations.csv");
  const auto golden = tat_test::readCsv("collision_distances.csv");

  const tat::RobotModel arm(
      repoFile("models/kuka_iiwa/model.urdf"),
      tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"), kDof),
      0.0, repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));

  // The configurations, by sample index.
  std::map<int, Eigen::VectorXd> samples;
  for (std::size_t row = 0; row < configurations.rows.size(); ++row) {
    Eigen::VectorXd q(kDof);
    for (int axis = 0; axis < kDof; ++axis)
      q(axis) = configurations.number(row, "q" + std::to_string(axis));
    samples[static_cast<int>(configurations.number(row, "sample"))] = q;
  }

  std::vector<double> differences, signed_differences;
  std::map<std::string, std::vector<double>> per_scene;
  int rows_compared = 0, missing = 0, sign_disagreements = 0;

  for (const auto &entry : scene.at("scenarios").as_array()) {
    const std::string name(entry.at("name").as_string());
    std::vector<tat::BoxObstacle> obstacles;
    for (const auto &box : entry.at("obstacles").as_array()) {
      tat::BoxObstacle obstacle;
      for (int axis = 0; axis < 3; ++axis) {
        obstacle.center(axis) = box.at("position").as_array()[axis].to_number<double>();
        obstacle.size(axis) = box.at("size").as_array()[axis].to_number<double>();
      }
      obstacles.push_back(obstacle);
    }
    const tat::CollisionChecker checker(arm, obstacles);

    // Our distances for every sample, once.
    std::map<int, std::map<int, double>> ours;
    for (const auto &sample : samples)
      ours[sample.first] = checker.linkDistances(sample.second);

    for (std::size_t row = 0; row < golden.rows.size(); ++row) {
      if (golden.rows[row][golden.column("scenario")] != name) continue;
      const int sample = static_cast<int>(golden.number(row, "sample"));
      const int link = static_cast<int>(golden.number(row, "link_index"));
      const double theirs = golden.number(row, "distance");
      const auto found = ours.at(sample).find(link);
      if (found == ours.at(sample).end()) {
        ++missing;
        continue;
      }
      ++rows_compared;
      differences.push_back(std::abs(found->second - theirs));
      signed_differences.push_back(found->second - theirs);
      per_scene[name].push_back(std::abs(found->second - theirs));
      if ((found->second > 0.0) != (theirs > 0.0)) ++sign_disagreements;
    }
  }

  std::printf("[collision] %d rows compared, %d golden rows had no distance "
              "from us, %d disagree on whether the link is penetrating\n",
              rows_compared, missing, sign_disagreements);
  tat_test::report("distance, absolute (m)", tat_test::describe(differences));
  tat_test::report("distance, ours minus theirs (m)",
                   tat_test::describe(signed_differences));
  for (auto &scene_rows : per_scene)
    tat_test::report("  " + scene_rows.first + ", absolute (m)",
                     tat_test::describe(scene_rows.second));

  EXPECT_GT(rows_compared, 4000);
}

/// The recheck itself: a straight move between two configurations that
/// are both clear can still pass through an obstacle, and the recheck
/// has to catch that. The pair comes from the prototype's own scene and
/// its own sampled configurations rather than from a guess, so the
/// geometry is real.
TEST(Collision, CatchesAnObstacleBetweenTwoSamples) {
  const auto scene = tat_test::readJson("scene.json");
  const auto configurations = tat_test::readCsv("collision_configurations.csv");
  const tat::RobotModel arm(
      repoFile("models/kuka_iiwa/model.urdf"),
      tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"), kDof),
      0.0, repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));

  const auto &first_scene = scene.at("scenarios").as_array()[0];
  std::vector<tat::BoxObstacle> obstacles;
  for (const auto &box : first_scene.at("obstacles").as_array()) {
    tat::BoxObstacle obstacle;
    for (int axis = 0; axis < 3; ++axis) {
      obstacle.center(axis) =
          box.at("position").as_array()[axis].to_number<double>();
      obstacle.size(axis) = box.at("size").as_array()[axis].to_number<double>();
    }
    obstacles.push_back(obstacle);
  }
  const tat::CollisionChecker checker(arm, obstacles);

  std::vector<Eigen::VectorXd> clear;
  for (std::size_t row = 0; row < configurations.rows.size(); ++row) {
    Eigen::VectorXd q(kDof);
    for (int axis = 0; axis < kDof; ++axis)
      q(axis) = configurations.number(row, "q" + std::to_string(axis));
    if (checker.isFree(q)) clear.push_back(q);
  }
  ASSERT_GE(clear.size(), 2u);

  // The first pair of clear configurations whose midpoint is not.
  Eigen::MatrixXd positions(2, kDof);
  bool found = false;
  for (std::size_t left = 0; left < clear.size() && !found; ++left)
    for (std::size_t right = left + 1; right < clear.size() && !found;
         ++right) {
      const Eigen::VectorXd middle = 0.5 * (clear[left] + clear[right]);
      if (checker.clearance(middle) >= 0.0) continue;
      positions.row(0) = clear[left].transpose();
      positions.row(1) = clear[right].transpose();
      found = true;
    }
  ASSERT_TRUE(found) << "no straight move between two clear configurations "
                        "passed through the obstacle, so there is nothing to "
                        "test here";

  Eigen::VectorXd times(2);
  times << 0.0, 1.0;
  const auto endpoints_only = checker.checkTrajectory(times, positions, 1.0);
  const auto subdivided = checker.checkTrajectory(times, positions, 0.02);
  EXPECT_EQ(endpoints_only.samples_checked, 2);
  EXPECT_TRUE(endpoints_only.feasible)
      << "looking only at the endpoints sees nothing wrong, which is the "
         "reason the recheck subdivides at all";
  EXPECT_FALSE(subdivided.feasible);
  EXPECT_LT(subdivided.minimum_clearance, 0.0);
  EXPECT_GT(subdivided.time_of_worst, 0.0);
  EXPECT_LT(subdivided.time_of_worst, 1.0);
  EXPECT_EQ(subdivided.samples_checked, 51);
}

}  // namespace
