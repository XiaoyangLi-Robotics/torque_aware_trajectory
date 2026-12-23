// Numbers that are not numbers, and times that do not advance.
//
// NaN is the worst input a check like this can be given, because every
// comparison with it is false: "is the torque over the limit" is no, and
// so is "is the payload negative". Each of these used to come back
// certified, or judged as something other than what was asked. None of
// them has an answer, so all of them are refused.
#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <functional>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "golden.hpp"
#include "tat/controller_interpolation.hpp"
#include "tat/robot_model.hpp"
#include "tat/torque_checker.hpp"
#include "tat/trajectory_certifier.hpp"

namespace {

constexpr int kDof = 7;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}
const std::string kUrdf = repoFile("models/kuka_iiwa/model.urdf");
const std::string kInertia =
    repoFile("config/kuka_iiwa_pybullet_inertia.yaml");

std::string read(const std::string &path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open " + path);
  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

tat::Limits kuka() {
  return tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"));
}

/// Two points at rest a second apart, comfortably inside every limit.
tat::SampledTrajectory atRest(int points = 2) {
  tat::SampledTrajectory w;
  w.times = Eigen::VectorXd::LinSpaced(points, 0.0, points - 1.0);
  w.duration = points - 1.0;
  w.positions = Eigen::MatrixXd::Zero(points, kDof);
  w.velocities = w.accelerations = w.positions;
  return w;
}

Eigen::MatrixXd path() {
  Eigen::MatrixXd waypoints(3, kDof);
  waypoints << 0.0, 0.3, 0.0, -1.2, 0.0, 1.0, 0.0,
               0.4, 0.6, 0.0, -1.0, 0.0, 0.8, 0.0,
               0.8, 0.9, 0.0, -0.8, 0.0, 0.6, 0.0;
  return waypoints;
}

}  // namespace

TEST(NotANumber, IsNotALimit) {
  for (const double bad : {kNan, kInf, -kInf}) {
    for (int which = 0; which < 3; ++which) {
      const tat::Limits good = kuka();
      Eigen::VectorXd numbers[3] = {good.velocity, good.torque,
                                    good.dry_friction};
      numbers[which](1) = bad;
      EXPECT_THROW(tat::Limits::checked(good.joint_names, numbers[0],
                                        numbers[1], "this test", numbers[2]),
                   std::runtime_error)
          << bad << " as limit kind " << which;
    }
  }
}

TEST(NotANumber, IsNotAPayload) {
  for (const std::string &inertia : {std::string(), kInertia}) {
    for (const double bad : {kNan, kInf, -kInf})
      EXPECT_ANY_THROW(tat::RobotModel(kUrdf, kuka(),
                                       tat_test::kukaPayload(bad), inertia))
          << bad << " kg with inertia file '" << inertia << "'";
    for (const double bad : {kNan, kInf}) {
      tat::Payload payload = tat_test::kukaPayload(7.0);
      payload.center_of_mass.y() = bad;
      EXPECT_ANY_THROW(tat::RobotModel(kUrdf, kuka(), payload, inertia))
          << "centre of mass at " << bad;
    }
  }
}

/// Each kind of number an inertia file holds, spoiled in turn.
TEST(NotANumber, IsNotAnInertia) {
  const std::string whole = read(kInertia);
  const std::string file = testing::TempDir() + "tat_bad_inertia.yaml";
  for (const std::string key :
       {"mass_kg:", "local_inertia_diagonal:", "local_inertial_position:",
        "local_inertial_orientation_xyzw:"}) {
    // The second link of the 0 kg variant: the first is the fixed base.
    const auto link = whole.find("lbr_iiwa_link_1");
    ASSERT_NE(link, std::string::npos);
    const auto at = whole.find(key, link);
    ASSERT_NE(at, std::string::npos) << key;
    auto from = whole.find_first_of("-0123456789", at + key.size());
    const auto to = whole.find_first_not_of("+-.0123456789e", from);
    for (const std::string bad : {".nan", ".inf"}) {
      std::ofstream(file) << whole.substr(0, from) << bad << whole.substr(to);
      EXPECT_ANY_THROW(tat::RobotModel(kUrdf, kuka(), {}, file))
          << key << " " << bad;
    }
  }
  std::remove(file.c_str());

}

/// The URDF parser prints an error for these and goes on without the
/// link's mass, so the arm that got certified was 3 kg lighter.
TEST(NotANumber, IsNotAnInertiaInTheUrdfEither) {
  const std::string whole = read(kUrdf);
  ASSERT_NO_THROW(tat::RobotModel::fromXml(whole, kuka()));
  const std::string link = "<link name=\"lbr_iiwa_link_3\"";
  const std::string joint = "<joint name=\"lbr_iiwa_joint_3\"";
  for (const auto &[element, before] :
       std::vector<std::pair<std::string, std::string>>{
           {link, "<mass value=\""},
           {link, "ixx=\""},
           {link, "izz=\""},
           {link, "xyz=\""},
           {link, "rpy=\""},
           {joint, "xyz=\""},
           {joint, "rpy=\""}}) {
    const auto start = whole.find(element);
    ASSERT_NE(start, std::string::npos) << element;
    const auto from = whole.find(before, start) + before.size();
    const auto to = whole.find_first_of("\" ", from);
    for (const std::string bad : {"nan", "inf", "-inf", "1e999", "x", ""}) {
      std::string urdf = whole;
      urdf.replace(from, to - from, bad);
      EXPECT_ANY_THROW(tat::RobotModel::fromXml(urdf, kuka()))
          << element << " " << before << bad;
    }
  }
}

TEST(NotANumber, IsNotATrajectory) {
  const tat::RobotModel arm(kUrdf, kuka(), tat_test::kukaPayload(7.0),
                            kInertia);
  const tat::TorqueChecker checker(arm);
  ASSERT_TRUE(checker.check(atRest(3)).certified);
  for (const double bad : {kNan, kInf, -kInf}) {
    for (int axis = 0; axis < kDof; ++axis) {
      auto w = atRest(3);
      w.positions(1, axis) = bad;
      EXPECT_ANY_THROW(checker.check(w)) << "position " << bad;
      w = atRest(3);
      w.velocities(1, axis) = bad;
      EXPECT_ANY_THROW(checker.check(w)) << "velocity " << bad;
      w = atRest(3);
      w.accelerations(1, axis) = bad;
      EXPECT_ANY_THROW(checker.check(w)) << "acceleration " << bad;
    }
    auto w = atRest(3);
    w.times(1) = bad;
    EXPECT_ANY_THROW(checker.check(w)) << "time " << bad;
  }
}

/// Finite inputs can still overflow on the way to a torque.
TEST(NotANumber, IsNotATorque) {
  const tat::RobotModel arm(kUrdf, kuka(), tat_test::kukaPayload(7.0),
                            kInertia);
  auto w = atRest(3);
  w.velocities.row(1).setConstant(1e200);
  EXPECT_ANY_THROW(tat::TorqueChecker(arm).check(w));
}

/// A waypoint that is NaN was taken for a repeat of the one before and
/// dropped, so the path that got certified was not the path given.
TEST(NotANumber, IsNotAWaypointOrASetting) {
  const tat::RobotModel arm(kUrdf, kuka(), {}, kInertia);
  tat::TrajectoryCertifier::Request good;
  good.waypoints = path();
  good.parameterization.velocity_limits = kuka().velocity;
  good.parameterization.acceleration_limits =
      Eigen::VectorXd::Constant(kDof, 60.0);
  good.parameterization.torque_model = &arm;
  good.parameterization.sample_period = 0.02;
  ASSERT_TRUE(tat::TrajectoryCertifier::certify(good).certified());
  for (const double bad : {kNan, kInf}) {
    const std::vector<
        std::function<void(tat::TrajectoryCertifier::Request &)>>
        spoil = {[bad](auto &r) { r.waypoints(1, 2) = bad; },
                 [bad](auto &r) { r.max_waypoint_spacing = bad; },
                 [bad](auto &r) { r.parameterization.sample_period = bad; },
                 [bad](auto &r) { r.parameterization.velocity_limits(0) = bad; },
                 [bad](auto &r) {
                   (*r.parameterization.acceleration_limits)(0) = bad;
                 }};
    for (std::size_t which = 0; which < spoil.size(); ++which) {
      auto request = good;
      spoil[which](request);
      EXPECT_THROW(tat::TrajectoryCertifier::certify(request),
                   std::invalid_argument)
          << bad << " in field " << which;
    }
  }
}

/// A jump of one radian in no time at all. The segment has no length, so
/// it was skipped, and what was left was an arm at rest.
TEST(Times, HaveToAdvance) {
  auto w = atRest(4);
  w.positions.bottomRows(2).col(0).setConstant(1.0);
  ASSERT_NO_THROW(tat::probesFor(w, tat::Probing{}));
  const std::vector<std::vector<double>> bad = {
      {0.0, 1.0, 1.0, 2.0},   // the jump
      {0.0, 1.0, 0.5, 2.0},   // backwards
      {0.0, 0.0, 0.0, 0.0},   // no time at all: a path, not a trajectory
      {0.0, 1.0, kNan, 2.0},  // both segments next to it were skipped
      {0.0, 1.0, 2.0, kInf}};
  for (const auto &times : bad) {
    w.times = Eigen::Map<const Eigen::VectorXd>(times.data(), 4);
    EXPECT_THROW(tat::interpolationFor(w), std::invalid_argument);
    EXPECT_THROW(tat::velocitySteps(w), std::invalid_argument);
    EXPECT_THROW(tat::probesFor(w, tat::Probing{0.0, false}),
                 std::invalid_argument)
        << times[1] << ", " << times[2] << ", " << times[3];
  }
}
