#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "golden.hpp"
#include "tat/collision_checker.hpp"
#include "tat/path.hpp"
#include "tat/robot_model.hpp"
#include "tat/spline.hpp"
#include "tat/time_parameterizer.hpp"
#include "tat/torque_checker.hpp"
#include "tat/trajectory_certifier.hpp"

namespace {

constexpr int kDof = 7;

// Agreed after measuring, not guessed: the full pipeline reproduced the
// prototype's durations to 1.8e-5 relative and its utilizations to
// 4.5e-5 absolute, so these leave between 5 and 20 times headroom.
constexpr double kDurationRelative = 1e-4;
constexpr double kUtilizationAbsolute = 1e-3;
// PyBullet inflates every convex-mesh collision shape by one
// millimetre, measured exactly on a cube at four separations through
// both of its shape-creation paths, so its reported clearance is short
// by up to that much and never more. Allowing a little over 1 mm covers
// the 34 um by which our hulls differ from Bullet's own.
constexpr double kBulletConvexMargin = 1.05e-3;

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}

tat::RobotModel arm(double payload) {
  return tat::RobotModel(
      repoFile("models/kuka_iiwa/model.urdf"),
      tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"), kDof),
      tat_test::kukaPayload(payload),
      repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));
}

struct VerdictDisagreement {
  std::string trial, load;
  bool ours = false, theirs = false;
  double our_utilization = 0.0, their_utilization = 0.0;
};

/// The whole pipeline, from the planner's path to a verdict: our own
/// spline fit, our own grid, the solver, our parametrizer, the time
/// rescaling, then certification at empty and at rated load.
///
/// Nothing here is taken from the golden data except the inputs the
/// prototype was given -- the path, the limits, the sampling period and
/// the spacing. Everything else is computed and compared.
TEST(FullPipeline, ReproducesThePrototypesDurationsAndVerdicts) {
  const tat::RobotModel empty_arm = arm(0.0);
  const tat::RobotModel loaded_arm = arm(7.0);

  // The scene as the experiment had it: the scenario's boxes plus the
  // ground, which is a 200 x 200 x 10 m box and not a half space, and
  // which is ignored against the base standing on it. The settings and
  // the self-collision pairs come from the golden data too.
  const auto scene = tat_test::readJson("scene.json");
  const auto &ground = scene.at("ground_plane");
  tat::BoxObstacle floor;
  for (int axis = 0; axis < 3; ++axis) {
    floor.center(axis) =
        ground.at("center_m").as_array()[axis].to_number<double>();
    floor.size(axis) =
        ground.at("full_size_m").as_array()[axis].to_number<double>();
  }
  for (const auto &link : scene.at("feasibility")
                              .at("ground_plane_ignored_links")
                              .as_array())
    floor.ignored_links.insert(link.to_number<int>());

  tat::CollisionChecker::Settings collision_settings;
  const auto &feasibility = scene.at("feasibility");
  collision_settings.query_distance =
      feasibility.at("clearance_query_distance_m").to_number<double>();
  collision_settings.safety_distance =
      feasibility.at("safety_distance_m").to_number<double>();
  collision_settings.check_self_collision =
      feasibility.at("check_self_collision").as_bool();
  for (const auto &pair : feasibility.at("self_collision_pairs").as_array())
    collision_settings.self_collision_pairs.emplace_back(
        pair.as_array()[0].to_number<int>(),
        pair.as_array()[1].to_number<int>());
  collision_settings.joint_lower =
      tat_test::toVector(scene.at("joint_lower_limits"));
  collision_settings.joint_upper =
      tat_test::toVector(scene.at("joint_upper_limits"));

  std::map<std::string, std::shared_ptr<tat::CollisionChecker>> scenes;
  for (const auto &entry : scene.at("scenarios").as_array()) {
    std::vector<tat::BoxObstacle> obstacles;
    for (const auto &box : entry.at("obstacles").as_array()) {
      tat::BoxObstacle obstacle;
      for (int axis = 0; axis < 3; ++axis) {
        obstacle.center(axis) =
            box.at("position").as_array()[axis].to_number<double>();
        obstacle.size(axis) =
            box.at("size").as_array()[axis].to_number<double>();
      }
      obstacles.push_back(obstacle);
    }
    obstacles.push_back(floor);
    scenes[std::string(entry.at("name").as_string())] =
        std::make_shared<tat::CollisionChecker>(
            empty_arm, obstacles,
            repoFile("models/kuka_iiwa/model_convex_collision.urdf"),
            collision_settings);
  }

  std::vector<double> duration_errors, coefficient_errors, utilization_errors;
  std::vector<double> clearance_differences;
  int clearance_rows = 0, clearance_outside_margin = 0;
  int feasible_disagreements = 0, feasible_disagreements_in_margin = 0;
  std::vector<std::string> feasibility_notes;
  int duration_outside = 0, utilization_outside = 0;
  std::vector<double> duration_absolute, utilization_absolute;
  std::vector<double> sample_count_differences;
  std::vector<VerdictDisagreement> disagreements;
  int trials = 0, failures = 0, grid_mismatches = 0;

  for (const auto &trial_file : tat_test::trialFiles()) {
    const auto trial = tat_test::readJson(trial_file);
    const auto &parameterization = trial.at("parameterization");
    const std::string condition(trial.at("condition").as_string());

    // The front end runs inside the certifier; it is repeated here only
    // to check the spline and the grid against what was recorded.
    const Eigen::MatrixXd waypoints =
        tat_test::toMatrix(parameterization.at("path"));
    const double spacing =
        parameterization.at("max_waypoint_spacing").to_number<double>();
    const Eigen::MatrixXd dense =
        tat::densify(tat::removeDuplicateWaypoints(waypoints), spacing);
    const Eigen::VectorXd positions = tat::normalizedChordLength(dense);
    const tat::CubicPath path =
        tat::CubicPath::notAKnotThrough(positions, dense);

    // Our grid comes from our own count of dense waypoints, so this
    // also says whether the resampling produced the same ones.
    const Eigen::VectorXd grid =
        tat::gridpointsFor(static_cast<int>(dense.rows()));
    if (grid.size() != parameterization.at("gridpoints").to_number<int>()) {
      ++grid_mismatches;
      ADD_FAILURE() << trial_file << ": " << grid.size()
                    << " gridpoints, the prototype had "
                    << parameterization.at("gridpoints").to_number<int>();
    }

    // How close is our own fit to the one the prototype recorded?
    const auto golden_spline = tat_test::readJson(
        std::string(parameterization.at("spline_file").as_string()));
    for (int power = 0; power < 4; ++power) {
      const Eigen::MatrixXd theirs =
          tat_test::toMatrix(golden_spline.at("coefficients").as_array()[power]);
      if (theirs.rows() != path.coefficients(power).rows()) continue;
      const double scale = std::max(theirs.cwiseAbs().maxCoeff(), 1e-30);
      coefficient_errors.push_back(
          (path.coefficients(power) - theirs).cwiseAbs().maxCoeff() / scale);
    }

    tat::TimeParameterizer::Options options;
    options.velocity_limits =
        tat_test::toVector(parameterization.at("velocity_limits"));
    options.acceleration_limits =
        tat_test::toVector(parameterization.at("acceleration_limits"));
    options.sample_period =
        parameterization.at("sample_period_sec").to_number<double>();
    if (condition == "constrained_empty") options.torque_model = &empty_arm;
    if (condition == "constrained_payload") options.torque_model = &loaded_arm;

    tat::TrajectoryCertifier::Request request;
    request.waypoints = waypoints;
    request.max_waypoint_spacing = spacing;
    request.parameterization = options;
    request.certify_against = {&empty_arm, &loaded_arm};
    request.collision =
        scenes.at(std::string(trial.at("scenario").as_string())).get();
    // The prototype rechecks the samples themselves; its sampling
    // period is the resolution of its recheck, so no subdivision here.
    request.collision_resolution = tat::CollisionChecker::kSamplesOnly;
    const tat::Certificate result = tat::TrajectoryCertifier::certify(request);
    ++trials;
    if (!result.parameterized) {
      ++failures;
      ADD_FAILURE() << trial_file << ": " << result.reason;
      continue;
    }

    const double their_duration =
        parameterization.at("duration_sec").to_number<double>();
    const double duration_error = tat_test::relativeError(
        result.trajectory.duration, their_duration, 1e-9);
    duration_errors.push_back(duration_error);
    if (duration_error > kDurationRelative) {
      ++duration_outside;
      ADD_FAILURE() << trial_file << ": duration ours "
                    << result.trajectory.duration << " theirs "
                    << their_duration << ", relative error " << duration_error;
    }
    duration_absolute.push_back(
        std::abs(result.trajectory.duration - their_duration));
    sample_count_differences.push_back(
        static_cast<double>(result.trajectory.times.size()) -
        static_cast<double>(trial.at("trajectory").at("times").as_array().size()));

    // The trajectory-level recheck, against what the runner recorded.
    const auto &certification = trial.at("certification");
    if (certification.as_object().contains("trajectory_minimum_clearance") &&
        result.collision.has_value()) {
      const double theirs =
          certification.at("trajectory_minimum_clearance").to_number<double>();
      ASSERT_TRUE(result.collision->clearance_known) << trial_file;
      const double difference = result.collision->minimum_clearance - theirs;
      ++clearance_rows;
      clearance_differences.push_back(difference);
      if (difference < 0.0 || difference > kBulletConvexMargin) {
        ++clearance_outside_margin;
        ADD_FAILURE() << trial_file << ": clearance ours "
                      << result.collision->minimum_clearance << " theirs "
                      << theirs << ", difference " << difference
                      << " m is outside the margin";
      }
      const bool their_verdict =
          certification.at("trajectory_path_feasible").as_bool();
      if (result.collision->feasible != their_verdict) {
        ++feasible_disagreements;
        // Only forgivable where their clearance sits within the margin
        // of the safety distance: there the verdict is decided by the
        // millimetre PyBullet adds to every mesh.
        const bool inside_margin =
            std::abs(theirs - collision_settings.safety_distance) <=
            kBulletConvexMargin;
        if (inside_margin) ++feasible_disagreements_in_margin;
        feasibility_notes.push_back(
            trial_file + ": ours " +
            (result.collision->feasible ? "feasible" : "infeasible") +
            " at clearance " +
            std::to_string(result.collision->minimum_clearance) + ", theirs " +
            (their_verdict ? "feasible" : "infeasible") + " at " +
            std::to_string(theirs) +
            (inside_margin ? "  (within the margin of the safety distance)"
                           : "  <-- not explained by the margin"));
      }
    }

    for (int which = 0; which < 2; ++which) {
      const std::string load = which == 0 ? "empty" : "rated_load";
      const tat::TorqueCertificate &certificate = result.torque[which];
      const auto &golden = trial.at("torques").at(load);
      const double their_utilization =
          golden.at("max_utilization").to_number<double>();
      const bool their_verdict = golden.at("certified").as_bool();
      utilization_errors.push_back(tat_test::relativeError(
          certificate.max_utilization, their_utilization, 1e-9));
      const double utilization_error =
          std::abs(certificate.max_utilization - their_utilization);
      utilization_absolute.push_back(utilization_error);
      if (utilization_error > kUtilizationAbsolute) {
        ++utilization_outside;
        ADD_FAILURE() << trial_file << " " << load << ": utilization ours "
                      << certificate.max_utilization << " theirs "
                      << their_utilization << ", difference "
                      << utilization_error;
      }
      if (certificate.certified != their_verdict)
        disagreements.push_back({trial_file, load, certificate.certified,
                                 their_verdict, certificate.max_utilization,
                                 their_utilization});
    }
  }

  std::printf("[pipeline] %d trials, %d failed to solve, %d with a different "
              "grid\n",
              trials, failures, grid_mismatches);
  tat_test::report("spline coefficients, relative to each power's peak",
                   tat_test::describe(coefficient_errors));
  tat_test::report("trajectory duration, relative",
                   tat_test::describe(duration_errors));
  tat_test::report("trajectory duration, absolute (s)",
                   tat_test::describe(duration_absolute));
  tat_test::report("samples, ours minus theirs",
                   tat_test::describe(sample_count_differences));
  tat_test::report("max torque utilization, relative",
                   tat_test::describe(utilization_errors));

  tat_test::report("max torque utilization, absolute",
                   tat_test::describe(utilization_absolute));

  // A verdict that differs is only acceptable where the prototype's own
  // number sits on the line: at a utilization of 0.99 to 1.01 the
  // verdict is decided by the last digits, and no two implementations
  // of this pipeline will agree on those.
  int borderline = 0, substantive = 0;
  std::printf("[pipeline] %zu verdicts differ:\n", disagreements.size());
  for (const auto &item : disagreements) {
    const bool on_the_line =
        item.their_utilization >= 0.99 && item.their_utilization <= 1.01;
    (on_the_line ? borderline : substantive)++;
    std::printf("    %-52s %-10s ours %s at %.6f, theirs %s at %.6f  %s\n",
                item.trial.c_str(), item.load.c_str(),
                item.ours ? "pass" : "fail", item.our_utilization,
                item.theirs ? "pass" : "fail", item.their_utilization,
                on_the_line ? "(on the line)" : "<-- not on the line");
  }
  std::printf("[pipeline] %d on the line, %d not\n", borderline, substantive);

  tat_test::report("trajectory clearance, ours minus theirs (m)",
                   tat_test::describe(clearance_differences));
  std::printf("[pipeline] clearance compared on %d trials, %d outside the "
              "1 mm margin; %zu feasibility verdicts differ, %d of them "
              "within the margin of the safety distance\n",
              clearance_rows, clearance_outside_margin,
              feasibility_notes.size(), feasible_disagreements_in_margin);
  for (const auto &note : feasibility_notes) std::printf("    %s\n", note.c_str());

  EXPECT_EQ(failures, 0);
  EXPECT_EQ(grid_mismatches, 0);
  EXPECT_EQ(duration_outside, 0);
  EXPECT_EQ(utilization_outside, 0);
  EXPECT_EQ(clearance_outside_margin, 0);
  EXPECT_EQ(feasible_disagreements, feasible_disagreements_in_margin);
  EXPECT_EQ(trials, 180);
  EXPECT_EQ(substantive, 0);
}

}  // namespace
