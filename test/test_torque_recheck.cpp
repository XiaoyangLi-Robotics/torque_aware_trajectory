// The torque recheck: what it fixes, what it must not fix, and what it
// must not do to a trajectory that was already fine.
//
// TOPP-RA holds the torque constraint at its own gridpoints. The
// rescaling afterwards stretches time so that the samples that are
// actually returned respect the velocity and acceleration limits, and
// it does not look at torque again. A sample landing between two
// gridpoints can therefore come out a little over. Slowing the whole
// trajectory down divides the inertial and Coriolis terms by the square
// of the scale and leaves gravity exactly where it is, so that kind of
// violation can be driven out -- and a gravity one cannot.
//
// The recheck is off by default in the library, because the prototype
// it is aligned against does not do it. These tests turn it on.
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "golden.hpp"
#include "tat/robot_model.hpp"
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
      tat_test::kukaPayload(payload),
      repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));
}

struct Trial {
  Eigen::MatrixXd waypoints;
  Eigen::VectorXd velocity_limits, acceleration_limits;
  double spacing = 0.01, sample_period = 0.02;
};

/// The loaded trials, which are the ones where torque binds.
std::vector<Trial> loadedTrials(std::size_t at_most) {
  std::vector<Trial> trials;
  for (const auto &file : tat_test::trialFiles()) {
    const auto json = tat_test::readJson(file);
    if (std::string(json.at("condition").as_string()) != "constrained_payload")
      continue;
    const auto &parameterization = json.at("parameterization");
    Trial trial;
    trial.waypoints = tat_test::toMatrix(parameterization.at("path"));
    trial.velocity_limits =
        tat_test::toVector(parameterization.at("velocity_limits"));
    trial.acceleration_limits =
        tat_test::toVector(parameterization.at("acceleration_limits"));
    trial.spacing =
        parameterization.at("max_waypoint_spacing").to_number<double>();
    trial.sample_period =
        parameterization.at("sample_period_sec").to_number<double>();
    trials.push_back(trial);
    if (trials.size() >= at_most) break;
  }
  return trials;
}

tat::TrajectoryCertifier::Request requestFor(const Trial &trial,
                                             const tat::RobotModel &model) {
  tat::TrajectoryCertifier::Request request;
  request.waypoints = trial.waypoints;
  request.max_waypoint_spacing = trial.spacing;
  request.parameterization.velocity_limits = trial.velocity_limits;
  request.parameterization.acceleration_limits = trial.acceleration_limits;
  request.parameterization.torque_model = &model;
  request.parameterization.sample_period = trial.sample_period;
  return request;
}

TEST(TorqueRecheck, IsOffUnlessAskedFor) {
  const tat::RobotModel loaded = arm(7.0);
  for (const Trial &trial : loadedTrials(3)) {
    const auto certificate =
        tat::TrajectoryCertifier::certify(requestFor(trial, loaded));
    ASSERT_TRUE(certificate.parameterized);
    EXPECT_EQ(certificate.torque_recheck_passes, 0);
    EXPECT_DOUBLE_EQ(certificate.duration_before_torque_recheck,
                     certificate.trajectory.duration);
  }
}

/// Over the loaded trials: with the recheck on, nothing stays over its
/// limit, nothing gets faster, and the trials that were already inside
/// are not touched at all.
TEST(TorqueRecheck, DrivesOutEveryViolationWithoutShorteningAnything) {
  const tat::RobotModel loaded = arm(7.0);
  int over_before = 0, over_after = 0, touched = 0;
  double worst_before = 0.0, worst_after = 0.0, worst_stretch = 1.0;

  for (const Trial &trial : loadedTrials(40)) {
    auto plain = requestFor(trial, loaded);
    const auto before = tat::TrajectoryCertifier::certify(plain);
    ASSERT_TRUE(before.parameterized);

    auto rechecked = requestFor(trial, loaded);
    rechecked.torque_recheck.enabled = true;
    const auto after = tat::TrajectoryCertifier::certify(rechecked);
    ASSERT_TRUE(after.parameterized);

    const double utilization_before = before.torque.front().max_utilization;
    const double utilization_after = after.torque.front().max_utilization;
    worst_before = std::max(worst_before, utilization_before);
    worst_after = std::max(worst_after, utilization_after);
    if (utilization_before > 1.0) ++over_before;
    if (utilization_after > 1.0) ++over_after;

    // Never faster. A recheck that could shorten a trajectory would be
    // undoing the rescaling, not adding to it.
    EXPECT_GE(after.trajectory.duration, before.trajectory.duration);
    worst_stretch = std::max(
        worst_stretch, after.trajectory.duration / before.trajectory.duration);

    if (utilization_before <= 1.0) {
      // Already inside: the recheck must be a no-op, to the bit.
      EXPECT_EQ(after.torque_recheck_passes, 0);
      EXPECT_DOUBLE_EQ(after.trajectory.duration, before.trajectory.duration);
    } else {
      ++touched;
      EXPECT_GT(after.torque_recheck_passes, 0);
      EXPECT_LE(utilization_after, 1.0);
    }
    EXPECT_FALSE(after.torque_limited_by_gravity);
  }

  std::printf(
      "  over the limit: %d of them before, %d after; worst utilization "
      "%.4f before, %.4f after; %d trajectories lengthened, by at most "
      "%.2f%%\n",
      over_before, over_after, worst_before, worst_after, touched,
      100.0 * (worst_stretch - 1.0));
  EXPECT_EQ(over_after, 0);
}

/// A violation gravity causes must stay a failure. Here the trajectory
/// is timed for the real arm, which the solver can do, and then
/// certified against the same arm fitted with 20 Nm actuators, which
/// cannot hold its own weight: no time scale exists, and the recheck
/// has to say so rather than iterate until it runs out of tries.
///
/// Weak actuators rather than a huge payload, because the inertia
/// file records the prototype's two loads and nothing else, and
/// falling back to the URDF's tensors would change the robot.
TEST(TorqueRecheck, RefusesWhatSlowingDownCannotFix) {
  const tat::RobotModel loaded = arm(7.0);
  const tat::Limits kuka =
      tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"), kDof);
  const tat::RobotModel underpowered(
      repoFile("models/kuka_iiwa/model.urdf"),
      tat::Limits::checked(kuka.joint_names, kuka.velocity,
                           Eigen::VectorXd::Constant(kDof, 20.0),
                           "20 Nm, made up for this test"),
      tat_test::kukaPayload(7.0),
      repoFile("config/kuka_iiwa_pybullet_inertia.yaml"));
  const std::vector<Trial> trials = loadedTrials(1);
  ASSERT_FALSE(trials.empty());

  auto request = requestFor(trials.front(), loaded);
  request.certify_against = {&underpowered};
  request.torque_recheck.enabled = true;
  request.torque_recheck.max_iterations = 8;
  const auto certificate = tat::TrajectoryCertifier::certify(request);

  ASSERT_TRUE(certificate.parameterized);
  EXPECT_TRUE(certificate.torque_limited_by_gravity);
  EXPECT_FALSE(certificate.certified());
  EXPECT_EQ(certificate.torque_recheck_passes, 0);
  EXPECT_NE(certificate.reason.find("gravity"), std::string::npos);
  // And it did not quietly lengthen the trajectory on the way out.
  EXPECT_DOUBLE_EQ(certificate.trajectory.duration,
                   certificate.duration_before_torque_recheck);
}

/// One iteration is not always enough -- resampling moves the samples,
/// so the worst one moves too -- but the loop must stop when told to,
/// and report how far it got rather than pretending.
TEST(TorqueRecheck, StopsAtTheIterationLimit) {
  const tat::RobotModel loaded = arm(7.0);
  for (const Trial &trial : loadedTrials(40)) {
    auto plain = requestFor(trial, loaded);
    const auto before = tat::TrajectoryCertifier::certify(plain);
    if (before.torque.front().max_utilization <= 1.0) continue;

    auto one = requestFor(trial, loaded);
    one.torque_recheck.enabled = true;
    one.torque_recheck.max_iterations = 1;
    const auto after = tat::TrajectoryCertifier::certify(one);
    EXPECT_LE(after.torque_recheck_passes, 1);
    EXPECT_GE(after.trajectory.duration, before.trajectory.duration);
    return;  // one such trial is enough to exercise the bound
  }
  GTEST_SKIP() << "no loaded trial came out over its limit";
}

}  // namespace
