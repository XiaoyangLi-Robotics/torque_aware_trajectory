// Times the same random joint paths twice for each arm in arms.yaml: with
// the torque limits left out, and the way the MoveIt plugin does it. Then
// judges both on the motion joint_trajectory_controller would execute, on
// a finer grid than the library's own check uses.
//
//   survey REPO_DIR > trials.csv
//
// The rules are in docs/arm_survey.md and were written before the first run.
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include <pinocchio/parsers/urdf.hpp>

#include "tat/controller_interpolation.hpp"
#include "tat/torque_checker.hpp"
#include "tat/trajectory_certifier.hpp"

namespace {

constexpr int kPaths = 60;
constexpr unsigned kSeed = 20261224;
constexpr double kStep = 1.2;                // rad, per joint and segment
constexpr double kPi = 3.14159265358979323846;
constexpr double kJudgeEvery = 2e-5;         // s; the library uses 1e-4
constexpr double kSamplePeriod = 0.02;       // s
constexpr double kSpacing = 0.01;            // rad

/// The same numbers from the same seed on any standard library, which
/// std::uniform_real_distribution does not promise.
double between(std::mt19937_64 &random, double low, double high) {
  return low + (high - low) * static_cast<double>(random() >> 11) * 0x1.0p-53;
}

/// Three configurations: anywhere in the middle 80 % of the range, then
/// twice a new one within kStep of the last on every joint. A range wider
/// than half a turn either way is cut to that.
Eigen::MatrixXd path(std::mt19937_64 &random, const Eigen::VectorXd &lower,
                     const Eigen::VectorXd &upper) {
  Eigen::MatrixXd q(3, lower.size());
  for (int j = 0; j < lower.size(); ++j) {
    const double low = std::max(lower[j], -kPi), high = std::min(upper[j], kPi);
    const double edge = 0.1 * (high - low);
    q(0, j) = between(random, low + edge, high - edge);
    for (int i = 1; i < 3; ++i)
      q(i, j) = between(random, std::max(low, q(i - 1, j) - kStep),
                        std::min(high, q(i - 1, j) + kStep));
  }
  return q;
}

struct Verdict {
  double duration = 0.0, torque = 0.0, speed = 0.0;
  int torque_axis = -1;
};

Verdict judge(const tat::RobotModel &arm, const tat::SampledTrajectory &w) {
  const auto motion =
      tat::controllerMotion(w, tat::probesFor(w, tat::Probing{kJudgeEvery, false}));
  const auto torque = tat::TorqueChecker(arm).check(motion);
  Verdict v;
  v.duration = w.duration;
  v.speed = tat::maxVelocityFraction(motion.velocities, arm.limits().velocity);
  for (int j = 0; j < torque.torques.cols(); ++j) {
    const double used = torque.torques.col(j).cwiseAbs().maxCoeff() /
                        arm.limits().torque[j];
    if (used > v.torque) v.torque = used, v.torque_axis = j + 1;
  }
  return v;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "usage: survey REPO_DIR\n";
    return 2;
  }
  const std::string repo = std::string(argv[1]) + "/";
  std::cout << "arm,payload_kg,acceleration_rad_s2,path,held_torque,"
               "plain_ok,plain_duration_s,plain_torque,plain_axis,plain_speed,"
               "aware_ok,aware_duration_s,aware_torque,aware_axis,aware_speed\n"
            << std::setprecision(10);
  for (const auto &entry : YAML::LoadFile(repo + "tools/arm_survey/arms.yaml")["arms"]) {
    const auto id = entry["id"].as<std::string>();
    const auto file = [&](const char *key, const std::string &otherwise) {
      return repo + (entry[key] ? entry[key].as<std::string>() : otherwise);
    };
    const std::string urdf = file("urdf", "models/" + id + "/" + id + ".urdf");
    const std::string inertia = entry["inertia"] ? file("inertia", "") : "";
    const auto limits =
        tat::Limits::fromYaml(file("limits", "config/" + id + "_limits.yaml"));
    pinocchio::Model range;
    pinocchio::urdf::buildModel(urdf, range);

    for (const double payload : {0.0, entry["payload_kg"].as<double>()}) {
      tat::Payload load{payload, entry["link"].as<std::string>(), {0.0, 0.0, 0.05}};
      const tat::RobotModel arm(urdf, limits, load, inertia);
      const Eigen::VectorXd still = Eigen::VectorXd::Zero(arm.dof());
      for (const double acceleration : {10.0, 60.0}) {
        std::mt19937_64 random(kSeed);  // the same paths for every setting
        for (int n = 0; n < kPaths; ++n) {
          tat::TrajectoryCertifier::Request request;
          request.waypoints = path(random, range.lowerPositionLimit,
                                   range.upperPositionLimit);
          // What holding still at the three configurations takes.
          double held = 0.0;
          for (int i = 0; i < 3; ++i)
            held = std::max(held, (arm.inverseDynamics(request.waypoints.row(i).transpose(),
                                                       still, still)
                                       .cwiseAbs().array() /
                                   arm.limits().torque.array()).maxCoeff());
          request.certify_against = {&arm};
          request.max_waypoint_spacing = kSpacing;
          request.parameterization.sample_period = kSamplePeriod;
          request.parameterization.velocity_limits = arm.limits().velocity;
          request.parameterization.acceleration_limits =
              Eigen::VectorXd::Constant(arm.dof(), acceleration);
          std::cout << id << ',' << payload << ',' << acceleration << ',' << n
                    << ',' << held;
          const auto report = [&](bool ok, const tat::Certificate &done) {
            std::cout << ',' << ok;
            if (!done.parameterized) {
              std::cout << ",,,,";
              return;
            }
            const Verdict v = judge(arm, done.trajectory);
            std::cout << ',' << v.duration << ',' << v.torque << ','
                      << v.torque_axis << ',' << v.speed;
          };
          const auto plain = tat::TrajectoryCertifier::certify(request);
          report(plain.parameterized, plain);
          request.parameterization.torque_model = &arm;
          request.torque_recheck.enabled = true;
          request.controller_recheck.enabled = true;
          const auto aware = tat::TrajectoryCertifier::certify(request);
          report(aware.certified(), aware);
          std::cout << '\n';
        }
      }
    }
    std::cerr << id << " done\n";
  }
}
