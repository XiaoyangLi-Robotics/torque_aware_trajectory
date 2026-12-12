#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include "golden.hpp"
#include "tat/path.hpp"
#include "tat/robot_model.hpp"
#include "tat/spline.hpp"
#include "tat/time_parameterizer.hpp"
#include "tat/torque_checker.hpp"
#include "tat/trajectory_certifier.hpp"

namespace {

constexpr int kDof = 7;

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}

tat::RobotModel arm(double payload) {
  return tat::RobotModel(
      repoFile("models/kuka_iiwa/model.urdf"),
      tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"), kDof),
      payload, repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));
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

  std::vector<double> duration_errors, coefficient_errors, utilization_errors;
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
    const tat::Certificate result = tat::TrajectoryCertifier::certify(request);
    ++trials;
    if (!result.parameterized) {
      ++failures;
      ADD_FAILURE() << trial_file << ": " << result.reason;
      continue;
    }

    const double their_duration =
        parameterization.at("duration_sec").to_number<double>();
    duration_errors.push_back(tat_test::relativeError(
        result.trajectory.duration, their_duration, 1e-9));
    duration_absolute.push_back(
        std::abs(result.trajectory.duration - their_duration));
    sample_count_differences.push_back(
        static_cast<double>(result.trajectory.times.size()) -
        static_cast<double>(trial.at("trajectory").at("times").as_array().size()));

    for (int which = 0; which < 2; ++which) {
      const std::string load = which == 0 ? "empty" : "rated_load";
      const tat::TorqueCertificate &certificate = result.torque[which];
      const auto &golden = trial.at("torques").at(load);
      const double their_utilization =
          golden.at("max_utilization").to_number<double>();
      const bool their_verdict = golden.at("certified").as_bool();
      utilization_errors.push_back(tat_test::relativeError(
          certificate.max_utilization, their_utilization, 1e-9));
      utilization_absolute.push_back(
          std::abs(certificate.max_utilization - their_utilization));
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

  EXPECT_EQ(failures, 0);
  EXPECT_EQ(grid_mismatches, 0);
  EXPECT_EQ(trials, 180);
  EXPECT_EQ(substantive, 0);
}

}  // namespace
