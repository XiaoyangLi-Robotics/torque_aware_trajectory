#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "golden.hpp"
#include "tat/path.hpp"
#include "tat/robot_model.hpp"
#include "tat/time_parameterizer.hpp"

namespace {

constexpr int kDof = 7;
constexpr double kTorqueFloor = 1.0;  // Nm

// Agreed after measuring, not guessed. The solver agreed on duration to
// 2.4e-7 relative and on torque to 1.2e-2 Nm on the empty arm and
// 3.3e-2 Nm at rated load, so these leave four times the headroom. A
// torque passes on either count: the relative figure is meaningless
// where the torque is near zero, and the absolute one where it is near
// 300 Nm.
constexpr double kDurationRelative = 1e-6;
constexpr double kTorqueAbsolute = 0.1;      // Nm
constexpr double kTorqueRelative = 1e-3;

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}

tat::Limits limits() {
  return tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"), kDof);
}

tat::RobotModel arm(double payload) {
  return tat::RobotModel(repoFile("models/kuka_iiwa/model.urdf"), limits(),
                         payload,
                         repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));
}

/// The strict layer: the prototype's own spline, the prototype's own
/// grid, Seidel on both sides, each constraint's discretization as the
/// prototype had it. Nothing is fitted and nothing is rescaled here --
/// the only thing left that could differ is the solver itself.
///
/// The distributions are printed as well as asserted: a tolerance that
/// nobody looks at tells you only that it has not been crossed, and the
/// numbers here moved by four orders of magnitude during the port.
TEST(StrictParameterization, MatchesTheSolverOnTheProtypesOwnPath) {
  const tat::RobotModel empty_arm = arm(0.0);
  const tat::RobotModel loaded_arm = arm(7.0);

  std::vector<double> duration_errors, duration_absolute;
  std::map<std::string, std::vector<double>> torque_errors, torque_absolute;
  std::vector<double> sample_time_errors;
  int trials = 0, mismatched_sample_counts = 0, failures = 0;
  int duration_outside = 0, torque_outside = 0;

  for (const auto &trial_file : tat_test::trialFiles()) {
    const auto trial = tat_test::readJson(trial_file);
    const auto &parameterization = trial.at("parameterization");
    const std::string condition(trial.at("condition").as_string());

    const auto spline = tat_test::readJson(
        std::string(parameterization.at("spline_file").as_string()));
    const Eigen::VectorXd breakpoints =
        tat_test::toVector(spline.at("breakpoints"));
    std::array<Eigen::MatrixXd, 4> coefficients;
    for (int power = 0; power < 4; ++power)
      coefficients[power] =
          tat_test::toMatrix(spline.at("coefficients").as_array()[power]);

    tat::TimeParameterizer::Options options;
    options.velocity_limits =
        tat_test::toVector(parameterization.at("velocity_limits"));
    options.acceleration_limits =
        tat_test::toVector(parameterization.at("acceleration_limits"));
    options.sample_period =
        parameterization.at("sample_period_sec").to_number<double>();
    if (condition == "constrained_empty") options.torque_model = &empty_arm;
    if (condition == "constrained_payload") options.torque_model = &loaded_arm;

    // The grid the prototype used. It stored the number of points, and
    // the rule that produced them is linspace(0, 1, count) -- checked
    // here against our own copy of that rule so the two cannot drift.
    const int grid_count =
        parameterization.at("gridpoints").to_number<int>();
    ASSERT_EQ(grid_count,
              tat::gridpointsFor(static_cast<int>(breakpoints.size())).size())
        << trial_file;
    options.gridpoints = tat::linspace(0.0, 1.0, grid_count);

    const tat::CubicPath path(breakpoints, coefficients);
    const auto result = tat::TimeParameterizer::run(path, options);
    ++trials;
    if (!result.success) {
      ++failures;
      ADD_FAILURE() << trial_file << ": " << result.reason;
      continue;
    }

    const double expected_duration =
        parameterization.at("toppra_duration_sec").to_number<double>();
    const double duration_error = tat_test::relativeError(
        result.solver_duration, expected_duration, 1e-9);
    duration_errors.push_back(duration_error);
    if (duration_error > kDurationRelative) {
      ++duration_outside;
      ADD_FAILURE() << trial_file << ": TOPP-RA duration ours "
                    << result.solver_duration << " theirs "
                    << expected_duration << ", relative error "
                    << duration_error;
    }
    duration_absolute.push_back(
        std::abs(result.solver_duration - expected_duration));

    // Torque at every returned sample, on the empty arm and at 7 kg,
    // against what the prototype's certifier recorded. Both sides
    // sample on linspace(0, duration, count), so the instants coincide
    // exactly as long as the durations do -- which the numbers above
    // say whether to believe.
    const auto &golden_trajectory = trial.at("trajectory");
    const Eigen::VectorXd golden_times =
        tat_test::toVector(golden_trajectory.at("times"));
    if (golden_times.size() != result.trajectory.times.size()) {
      ++mismatched_sample_counts;
      continue;
    }
    for (int row = 0; row < golden_times.size(); ++row)
      sample_time_errors.push_back(
          std::abs(golden_times(row) - result.trajectory.times(row)));

    for (const auto &which : {std::string("empty"), std::string("rated_load")}) {
      const tat::RobotModel &model = which == "empty" ? empty_arm : loaded_arm;
      const auto &golden_torques =
          trial.at("torques").at(which).at("per_sample_nm").as_array();
      for (int row = 0; row < golden_times.size(); ++row) {
        const Eigen::VectorXd tau = model.inverseDynamics(
            result.trajectory.positions.row(row).transpose(),
            result.trajectory.velocities.row(row).transpose(),
            result.trajectory.accelerations.row(row).transpose());
        const auto &expected = golden_torques[row].as_array();
        for (int axis = 0; axis < kDof; ++axis) {
          const double reference = expected[axis].to_number<double>();
          torque_errors[which].push_back(
              tat_test::relativeError(tau(axis), reference, kTorqueFloor));
          const double absolute = std::abs(tau(axis) - reference);
          torque_absolute[which].push_back(absolute);
          if (absolute > kTorqueAbsolute &&
              torque_errors[which].back() > kTorqueRelative) {
            ++torque_outside;
            if (torque_outside < 5)
              ADD_FAILURE() << trial_file << " " << which << " sample " << row
                            << " axis " << axis << ": ours " << tau(axis)
                            << " theirs " << reference << " Nm";
          }
        }
      }
    }
  }

  std::printf("[strict] %d trials, %d failed to solve, %d with a different "
              "sample count\n",
              trials, failures, mismatched_sample_counts);
  tat_test::report("TOPP-RA duration, relative",
                   tat_test::describe(duration_errors));
  tat_test::report("TOPP-RA duration, absolute (s)",
                   tat_test::describe(duration_absolute));
  tat_test::report("sample instants, absolute (s)",
                   tat_test::describe(sample_time_errors));
  tat_test::report("torque, empty arm, relative",
                   tat_test::describe(torque_errors["empty"]));
  tat_test::report("torque, empty arm, absolute (Nm)",
                   tat_test::describe(torque_absolute["empty"]));
  tat_test::report("torque at 7 kg, relative",
                   tat_test::describe(torque_errors["rated_load"]));
  tat_test::report("torque at 7 kg, absolute (Nm)",
                   tat_test::describe(torque_absolute["rated_load"]));

  std::printf("[strict] %d durations and %d torques outside the agreed "
              "tolerance\n", duration_outside, torque_outside);
  EXPECT_EQ(failures, 0);
  EXPECT_EQ(trials, 180);
  EXPECT_EQ(duration_outside, 0);
  EXPECT_EQ(torque_outside, 0);
  EXPECT_EQ(mismatched_sample_counts, 0);
}

}  // namespace
