#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <iomanip>
#include <map>
#include <string>
#include <vector>

#include <cstdlib>
#include <fstream>

#include "golden.hpp"
#include "tat/collision_checker.hpp"
#include "tat/robot_model.hpp"

namespace {

constexpr int kDof = 7;

/// PyBullet inflates every convex-mesh collision shape by a millimetre
/// and reports distances to the inflated shape. Measured, not inferred:
/// on a cube at four separations, through both createCollisionShape and
/// loadURDF, its reported distance was short by 1.000e-3 m every time,
/// while box against box was exact. Our hulls match the ones PyBullet
/// simulates to 34 um (support function over 4000 directions), and
/// coal's mesh-to-box distance is exact to 1e-11 on the same cube, so
/// the margin is the whole of the free-space difference. The extra 5%
/// covers the hull difference.
constexpr double kBulletConvexMargin = 1.05e-3;

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}

/// Distance from the arm to the obstacles, against what PyBullet
/// reported for the same 200 configurations in each of the three
/// scenes.
///
/// Three things are asserted, and nothing is asserted about the fourth:
///
///   * where both sides see clearance, ours is larger than PyBullet's
///     by more than nothing and no more than its collision margin;
///   * where the two disagree about whether a link is touching, our
///     clearance is inside that margin, which is the only way the
///     disagreement can arise;
///   * where both see penetration, the depths are reported and not
///     bounded. Penetration depth is defined by each engine's own
///     recovery search rather than by the geometry, and the two differ
///     by centimetres. What a certification needs from a penetrating
///     sample is its sign, and that is asserted above.
///
/// The hulls themselves are ours, computed offline by
/// tools/make_collision_hulls.py, because coal in this install was
/// built without qhull: convexHull is declared in its headers and
/// absent from the library.
TEST(Collision, AgainstThePrototypesDistances) {
  const auto scene = tat_test::readJson("scene.json");
  const auto configurations = tat_test::readCsv("collision_configurations.csv");
  const auto golden = tat_test::readCsv("collision_distances.csv");

  const tat::RobotModel arm(
      repoFile("models/kuka_iiwa/model.urdf"),
      tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"), kDof),
      tat_test::kukaPayload(0.0),
      repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));

  // The configurations, by sample index.
  std::map<int, Eigen::VectorXd> samples;
  for (std::size_t row = 0; row < configurations.rows.size(); ++row) {
    Eigen::VectorXd q(kDof);
    for (int axis = 0; axis < kDof; ++axis)
      q(axis) = configurations.number(row, "q" + std::to_string(axis));
    samples[static_cast<int>(configurations.number(row, "sample"))] = q;
  }

  // Set TAT_COLLISION_DUMP to a path to get every compared row out as
  // CSV; the distribution below is a summary and the rows are what you
  // need when it moves.
  const char *dump_path = std::getenv("TAT_COLLISION_DUMP");
  std::ofstream dump;
  if (dump_path != nullptr) {
    dump.open(dump_path);
    dump << "scenario,sample,link,ours,theirs\n";
  }
  std::vector<double> differences, signed_differences;
  std::map<std::string, std::vector<double>> per_scene;
  std::map<int, std::vector<double>> per_link;
  int rows_compared = 0, missing = 0, sign_disagreements = 0;
  int free_rows = 0, free_outside_margin = 0;
  std::vector<double> penetration_differences;
  std::vector<std::string> sign_rows;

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
    const tat::CollisionChecker checker(
        arm, obstacles,
        repoFile("models/kuka_iiwa/model_convex_collision.urdf"));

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
      per_link[link].push_back(found->second - theirs);
      if (dump.is_open())
        dump << name << "," << sample << "," << link << ","
             << std::setprecision(17) << found->second << "," << theirs
             << "\n";
      const double difference = found->second - theirs;
      if ((found->second > 0.0) != (theirs > 0.0)) {
        ++sign_disagreements;
        sign_rows.push_back(
            name + " sample " + std::to_string(sample) + " link " +
            std::to_string(link) + ": ours " + std::to_string(found->second) +
            " theirs " + std::to_string(theirs));
        if (std::abs(found->second) > kBulletConvexMargin)
          ADD_FAILURE() << name << " sample " << sample << " link " << link
                        << ": the two disagree on contact and our clearance, "
                        << found->second
                        << " m, is too large for the margin to explain it";
      } else if (theirs > 0.0) {
        ++free_rows;
        if (difference <= 0.0 || difference > kBulletConvexMargin) {
          ++free_outside_margin;
          ADD_FAILURE() << name << " sample " << sample << " link " << link
                        << ": ours " << found->second << " theirs " << theirs
                        << ", difference " << difference
                        << " m is outside the margin";
        }
      } else {
        penetration_differences.push_back(difference);
      }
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
  for (auto &link_rows : per_link)
    tat_test::report("  link " + std::to_string(link_rows.first) +
                         ", ours minus theirs (m)",
                     tat_test::describe(link_rows.second));

  tat_test::report("where both penetrate, ours minus theirs (m)",
                   tat_test::describe(penetration_differences));
  std::printf("[collision] %d rows where both see clearance, %d outside the "
              "margin; %zu rows where penetration depth is compared and not "
              "bounded\n", free_rows, free_outside_margin,
              penetration_differences.size());
  for (const auto &row : sign_rows) std::printf("    %s\n", row.c_str());

  EXPECT_GT(rows_compared, 4000);
  EXPECT_EQ(free_outside_margin, 0);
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
      tat_test::kukaPayload(0.0),
      repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));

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
  const tat::CollisionChecker checker(
        arm, obstacles,
        repoFile("models/kuka_iiwa/model_convex_collision.urdf"));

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
