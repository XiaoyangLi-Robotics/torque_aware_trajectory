// Time this library's parameterization on the prototype's own trials,
// so the two can be compared trial by trial.
//
// What is timed is deliberately the same span of work as
// tools/time_python_parameterization.py measures on the Python side:
// prepare the path, fit the spline, build the constraints, solve,
// rescale and sample. Certification is timed separately, because the
// prototype's parameterize_path does not do it.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "golden.hpp"
#include "tat/path.hpp"
#include "tat/robot_model.hpp"
#include "tat/spline.hpp"
#include "tat/time_parameterizer.hpp"
#include "tat/trajectory_certifier.hpp"

namespace {

constexpr int kDof = 7;

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}

double median(std::vector<double> values) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const std::size_t middle = values.size() / 2;
  return values.size() % 2 ? values[middle]
                           : 0.5 * (values[middle - 1] + values[middle]);
}

void summarize(const std::string &label, std::vector<double> seconds) {
  if (seconds.empty()) return;
  std::sort(seconds.begin(), seconds.end());
  std::printf("  %-22s median %.6f s   min %.6f   max %.6f   n=%zu\n",
              label.c_str(), median(seconds), seconds.front(), seconds.back(),
              seconds.size());
}

}  // namespace

int main(int argc, char **argv) {
  const int repeats = argc > 1 ? std::atoi(argv[1]) : 1;
  const std::string output = argc > 2 ? argv[2] : "";

  const auto limits =
      tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"), kDof);
  const tat::RobotModel empty_arm(
      repoFile("models/kuka_iiwa/model.urdf"), limits,
      tat_test::kukaPayload(0.0),
      repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));
  const tat::RobotModel loaded_arm(
      repoFile("models/kuka_iiwa/model.urdf"), limits,
      tat_test::kukaPayload(7.0),
      repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));

  std::vector<double> all, certify_all;
  std::vector<std::string> conditions{"baseline", "constrained_empty",
                                      "constrained_payload"};
  std::vector<std::vector<double>> per_condition(conditions.size());
  std::vector<std::string> rows;

  for (const auto &trial_file : tat_test::trialFiles()) {
    const auto trial = tat_test::readJson(trial_file);
    const auto &parameterization = trial.at("parameterization");
    const std::string condition(trial.at("condition").as_string());
    const Eigen::MatrixXd waypoints =
        tat_test::toMatrix(parameterization.at("path"));
    const double spacing =
        parameterization.at("max_waypoint_spacing").to_number<double>();

    tat::TimeParameterizer::Options options;
    options.velocity_limits =
        tat_test::toVector(parameterization.at("velocity_limits"));
    options.acceleration_limits =
        tat_test::toVector(parameterization.at("acceleration_limits"));
    options.sample_period =
        parameterization.at("sample_period_sec").to_number<double>();
    if (condition == "constrained_empty") options.torque_model = &empty_arm;
    if (condition == "constrained_payload") options.torque_model = &loaded_arm;

    double best = 0.0;
    for (int attempt = 0; attempt < std::max(1, repeats); ++attempt) {
      const auto started = std::chrono::steady_clock::now();
      const Eigen::MatrixXd dense =
          tat::densify(tat::removeDuplicateWaypoints(waypoints), spacing);
      const tat::CubicPath path =
          tat::CubicPath::notAKnotThrough(tat::normalizedChordLength(dense),
                                          dense);
      const auto result = tat::TimeParameterizer::run(path, options);
      const double elapsed =
          std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                        started)
              .count();
      if (!result.success) {
        std::printf("  %s did not solve: %s\n", trial_file.c_str(),
                    result.reason.c_str());
        break;
      }
      best = attempt == 0 ? elapsed : std::min(best, elapsed);
    }
    if (best == 0.0) continue;

    // And the whole job, including certification at both loads.
    tat::TrajectoryCertifier::Request request;
    request.waypoints = waypoints;
    request.max_waypoint_spacing = spacing;
    request.parameterization = options;
    request.certify_against = {&empty_arm, &loaded_arm};
    const auto started = std::chrono::steady_clock::now();
    const auto certificate = tat::TrajectoryCertifier::certify(request);
    certify_all.push_back(
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      started)
            .count());
    (void)certificate;

    all.push_back(best);
    for (std::size_t index = 0; index < conditions.size(); ++index)
      if (conditions[index] == condition) per_condition[index].push_back(best);
    rows.push_back(std::string(trial.at("scenario").as_string()) + "," +
                   condition + "," +
                   std::to_string(trial.at("trial_id").to_number<int>()) + "," +
                   std::to_string(best));
  }

  std::printf("[c++] %zu trials, best of %d run%s each\n", all.size(), repeats,
              repeats == 1 ? "" : "s");
  summarize("parameterization", all);
  for (std::size_t index = 0; index < conditions.size(); ++index)
    summarize("  " + conditions[index], per_condition[index]);
  summarize("certify, both loads", certify_all);

  if (!output.empty()) {
    std::ofstream file(output);
    file << "scenario,condition,trial_id,seconds\n";
    for (const auto &row : rows) file << row << "\n";
  }
  return 0;
}
