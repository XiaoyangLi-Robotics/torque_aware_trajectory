// The rules the recorded trials never reached.
//
// On all 180 trials of the prototype's experiment the arm stayed inside
// its joint limits and never folded onto itself, so two of the four
// feasibility rules were ported from reading the prototype's source and
// were never once exercised against its behaviour. test/golden/
// feasibility_cases.json fixes that: configurations searched for until
// they trigger each rule, with PyBullet's verdict on each recorded
// through the prototype's own checker.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "golden.hpp"
#include "tat/collision_checker.hpp"
#include "tat/robot_model.hpp"

namespace {

constexpr int kDof = 7;

/// PyBullet inflates every convex mesh by a millimetre. Between a link
/// and a box only the link is inflated; between two links both are, so
/// it reports contact up to about two millimetres before the geometry
/// touches. See the repository README for the measurement.
constexpr double kMeshMargin = 1.05e-3;
constexpr double kPairMargin = 2.1e-3;

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}

tat::BoxObstacle boxFrom(const boost::json::value &description) {
  tat::BoxObstacle box;
  for (int axis = 0; axis < 3; ++axis) {
    box.center(axis) =
        description.at("position").as_array()[axis].to_number<double>();
    box.size(axis) =
        description.at("size").as_array()[axis].to_number<double>();
  }
  return box;
}

}  // namespace

/// Every rule, against PyBullet's verdict on a configuration that
/// triggers it.
///
/// Where the two can legitimately differ, they differ for exactly one
/// reason and the test says which: PyBullet's margin. A pair of links
/// whose true distance is under two millimetres is contact to PyBullet
/// and clearance to coal, and no amount of porting will reconcile that,
/// because the prototype was never measuring the geometry there. Those
/// cases are listed by name with both numbers rather than skipped.
TEST(Feasibility, EveryRuleAgainstThePrototype) {
  const auto scene = tat_test::readJson("scene.json");
  const auto golden = tat_test::readJson("feasibility_cases.json");
  const auto &feasibility = scene.at("feasibility");

  tat::BoxObstacle floor;
  for (int axis = 0; axis < 3; ++axis) {
    floor.center(axis) =
        scene.at("ground_plane").at("center_m").as_array()[axis]
            .to_number<double>();
    floor.size(axis) =
        scene.at("ground_plane").at("full_size_m").as_array()[axis]
            .to_number<double>();
  }
  for (const auto &link :
       feasibility.at("ground_plane_ignored_links").as_array())
    floor.ignored_links.insert(link.to_number<int>());

  tat::CollisionChecker::Settings settings;
  settings.query_distance =
      feasibility.at("clearance_query_distance_m").to_number<double>();
  settings.safety_distance =
      feasibility.at("safety_distance_m").to_number<double>();
  settings.check_self_collision =
      feasibility.at("check_self_collision").as_bool();
  for (const auto &pair : feasibility.at("self_collision_pairs").as_array())
    settings.self_collision_pairs.emplace_back(
        pair.as_array()[0].to_number<int>(),
        pair.as_array()[1].to_number<int>());
  settings.joint_lower = tat_test::toVector(scene.at("joint_lower_limits"));
  settings.joint_upper = tat_test::toVector(scene.at("joint_upper_limits"));

  const tat::Limits limits =
      tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"), kDof);
  const tat::RobotModel arm(repoFile("models/kuka_iiwa/model.urdf"), limits,
                            tat_test::kukaPayload(0.0),
                            repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));

  std::map<std::string, std::shared_ptr<tat::CollisionChecker>> scenes;
  for (const auto &entry : golden.at("scenes").as_object()) {
    std::vector<tat::BoxObstacle> obstacles;
    for (const auto &box : entry.value().at("boxes").as_array())
      obstacles.push_back(boxFrom(box));
    obstacles.push_back(floor);
    scenes[std::string(entry.key())] = std::make_shared<tat::CollisionChecker>(
        arm, obstacles,
        repoFile("models/kuka_iiwa/model_convex_collision.urdf"), settings);
  }

  int cases = 0, rules_triggered = 0, saturated_pairs = 0;
  std::map<std::string, int> triggered;
  std::vector<std::string> margin_cases;

  for (const auto &entry : golden.at("cases").as_array()) {
    const std::string name(entry.at("name").as_string());
    const auto &checker = *scenes.at(std::string(entry.at("scene").as_string()));
    const Eigen::VectorXd q = tat_test::toVector(entry.at("q"));
    const auto report = checker.analyze(q);
    ++cases;

    std::vector<std::string> their_reasons;
    for (const auto &reason : entry.at("reasons").as_array())
      their_reasons.push_back(std::string(reason.as_string()));
    const auto said = [&](const char *reason) {
      return std::find(their_reasons.begin(), their_reasons.end(), reason) !=
             their_reasons.end();
    };
    for (const auto &reason : their_reasons) ++triggered[reason];
    rules_triggered += their_reasons.empty() ? 0 : 1;

    // Joint limits are arithmetic on the configuration; nothing about
    // geometry can excuse a difference, and a violation must stop the
    // check before any distance is looked at, as it does in the
    // prototype -- which is why these cases report no clearance at all.
    EXPECT_EQ(report.joint_limit,
              entry.at("joint_limit_violations").to_number<int>() > 0)
        << name;
    if (report.joint_limit) {
      EXPECT_TRUE(said("joint_limit")) << name;
      EXPECT_FALSE(report.clearance_known) << name;
      EXPECT_TRUE(entry.at("minimum_obstacle_clearance").is_null()) << name;
      EXPECT_FALSE(report.feasible) << name;
      continue;
    }

    // Self-collision. Our distance for the pair PyBullet found closest
    // must sit within the two millimetres it adds across a pair, and
    // the verdict must agree unless its distance is inside that band.
    bool margin_explains = false;
    if (!entry.at("pybullet_min_self_distance").is_null()) {
      const double theirs =
          entry.at("pybullet_min_self_distance").to_number<double>();
      const auto their_pair = entry.at("pybullet_closest_self_pair").as_array();
      const auto ours = checker.selfPairDistances(q);
      const auto found = ours.find({their_pair[0].to_number<int>(),
                                    their_pair[1].to_number<int>()});
      ASSERT_NE(found, ours.end()) << name;
      if (theirs >= -kPairMargin) {
        // Inside the margin band, including just clear of it, the two
        // are measuring the same geometry two millimetres apart, so the
        // difference is bounded.
        const double difference = found->second - theirs;
        EXPECT_GT(difference, 0.0) << name << ": PyBullet's inflated shapes "
                                      "cannot be further apart than the real "
                                      "ones";
        EXPECT_LE(difference, kPairMargin) << name << ": ours "
                                           << found->second << " theirs "
                                           << theirs;
      } else {
        // Past the margin the overlap is real, and only its sign can be
        // compared: coal gives no penetration depth between two meshes.
        // It reports exactly zero once they intersect, whether they
        // overlap by a micron or by a centimetre -- the three deep
        // cases here, at true depths of 12.9 and 13.1 mm, all come back
        // as zero. The rule only asks whether a pair touches, which
        // zero answers, so nothing is lost.
        EXPECT_LE(found->second, 0.0)
            << name << ": PyBullet has the pair overlapping by "
            << -theirs << " m and we do not see contact at all";
        ++saturated_pairs;
      }
      margin_explains = std::abs(theirs) <= kPairMargin;
      if (report.self_collision != said("self_collision")) {
        EXPECT_TRUE(margin_explains)
            << name << ": the two disagree about self-contact and the margin "
            << "does not explain it (theirs " << theirs << " m)";
        margin_cases.push_back(
            name + ": ours " +
            (report.self_collision ? "touching" : "clear") + " at " +
            std::to_string(found->second) + " m, theirs " +
            (said("self_collision") ? "touching" : "clear") + " at " +
            std::to_string(theirs) + " m");
      }
    }

    // Obstacle distance, the safety distance, and the verdict.
    if (!entry.at("minimum_obstacle_clearance").is_null()) {
      const double theirs =
          entry.at("minimum_obstacle_clearance").to_number<double>();
      ASSERT_TRUE(report.clearance_known) << name;
      if (theirs >= -kPairMargin) {
        // Inside the margin band, including just clear of it, the two
        // are measuring the same geometry two millimetres apart, so the
        // difference is bounded.
        const double difference = report.clearance - theirs;
        EXPECT_GT(difference, 0.0) << name;
        EXPECT_LE(difference, kMeshMargin) << name << ": ours "
                                           << report.clearance << " theirs "
                                           << theirs;
      } else {
        EXPECT_LE(report.clearance, 0.0) << name;
      }
      EXPECT_EQ(report.obstacle_collision, said("obstacle_collision")) << name;
      // The safety-distance rule is reported only when there is no
      // contact, as in the prototype, so a case that collides says
      // nothing about it.
      if (!report.obstacle_collision)
        EXPECT_EQ(report.below_safety_distance, said("clearance")) << name;
    }

    const bool their_verdict = entry.at("feasible").as_bool();
    if (report.feasible != their_verdict)
      EXPECT_TRUE(margin_explains)
          << name << ": verdicts differ and the margin does not explain it";
  }

  std::printf("[feasibility] %d cases, %d of them infeasible; rules "
              "triggered:", cases, rules_triggered);
  for (const auto &entry : triggered)
    std::printf(" %s x%d", entry.first.c_str(), entry.second);
  std::printf("\n[feasibility] %d pairs where coal reports contact without a "
              "depth\n", saturated_pairs);
  std::printf("[feasibility] %zu verdicts differ, all inside PyBullet's "
              "2 mm pair margin:\n", margin_cases.size());
  for (const auto &note : margin_cases) std::printf("    %s\n", note.c_str());

  EXPECT_EQ(cases, 15);
  // All four rules have to have fired, or the cases have gone stale.
  EXPECT_GT(triggered["self_collision"], 0);
  EXPECT_GT(triggered["joint_limit"], 0);
  EXPECT_GT(triggered["clearance"], 0);
  EXPECT_GT(triggered["obstacle_collision"], 0);
}
