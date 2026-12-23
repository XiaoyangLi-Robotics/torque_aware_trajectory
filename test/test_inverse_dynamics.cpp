#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include "golden.hpp"
#include "tat/robot_model.hpp"

namespace {

constexpr int kDof = 7;
constexpr double kTorqueFloor = 1.0;  // Nm; see relativeError's comment

tat::Limits limits() {
  return tat::Limits::fromYaml(
      std::string(TAT_REPO_DIR) + "/config/kuka_iiwa_limits.yaml", kDof);
}

std::string urdf() {
  return std::string(TAT_REPO_DIR) + "/models/kuka_iiwa/model.urdf";
}

/// The rigid-body parameters the prototype's engine actually used, which
/// are not the URDF's -- see the file's own header.
std::string inertiaConfig() {
  return std::string(TAT_REPO_DIR) + "/config/kuka_iiwa_pybullet_inertia.yaml";
}

/// Pinocchio's RNEA against PyBullet's calculateInverseDynamics, on the
/// 200 random states the prototype was run on, at each payload.
///
/// This is the first real question of the port: two independent
/// rigid-body implementations, the same URDF, the same states. If they
/// disagree, nothing above them can be aligned.
TEST(InverseDynamics, MatchesPyBulletAtEveryPayload) {
  const auto golden = tat_test::readCsv("inverse_dynamics.csv");
  ASSERT_EQ(golden.rows.size(), 600u);

  for (const double payload : {0.0, 2.0, 7.0}) {
    const tat::RobotModel robot(urdf(), limits(), tat_test::kukaPayload(payload),
                                inertiaConfig());
    ASSERT_EQ(robot.dof(), kDof);
    std::vector<double> relative, absolute;
    double worst_torque = 0.0;
    for (std::size_t row = 0; row < golden.rows.size(); ++row) {
      if (golden.number(row, "payload_kg") != payload) continue;
      Eigen::VectorXd q(kDof), velocity(kDof), acceleration(kDof),
          expected(kDof);
      for (int axis = 0; axis < kDof; ++axis) {
        const std::string index = std::to_string(axis);
        q(axis) = golden.number(row, "q" + index);
        velocity(axis) = golden.number(row, "qd" + index);
        acceleration(axis) = golden.number(row, "qdd" + index);
        expected(axis) = golden.number(row, "tau" + index);
      }
      const Eigen::VectorXd tau =
          robot.inverseDynamics(q, velocity, acceleration);
      for (int axis = 0; axis < kDof; ++axis) {
        absolute.push_back(std::abs(tau(axis) - expected(axis)));
        relative.push_back(tat_test::relativeError(tau(axis), expected(axis),
                                                   kTorqueFloor));
        worst_torque = std::max(worst_torque, std::abs(expected(axis)));
      }
    }
    std::printf("[rnea] payload %.0f kg, %zu torques, largest |tau| %.1f Nm\n",
                payload, relative.size(), worst_torque);
    const auto relative_distribution = tat_test::describe(relative);
    tat_test::report("relative to max(|tau|, 1 Nm)", relative_distribution);
    tat_test::report("absolute (Nm)", tat_test::describe(absolute));
    EXPECT_LT(relative_distribution.max, 1e-6);
  }
}

/// The 300 Nm in the URDF is a placeholder; loading has to reject it,
/// and the limits actually in use have to be KUKA's published ones.
TEST(RobotModel, RefusesTheUrdfPlaceholderTorque) {
  const tat::RobotModel robot(urdf(), limits());
  const Eigen::VectorXd torque = robot.limits().torque;
  const double published[kDof] = {176.0, 176.0, 110.0, 110.0, 110.0, 40.0, 40.0};
  for (int axis = 0; axis < kDof; ++axis) {
    EXPECT_DOUBLE_EQ(torque(axis), published[axis]);
    EXPECT_NE(torque(axis), tat::RobotModel::kUrdfPlaceholderTorque);
  }
  EXPECT_TRUE(robot.limits().dry_friction.isZero());

  // A limits file carrying the placeholder must not load at all.
  const std::string temporary = std::string(TAT_REPO_DIR) +
                                "/build/placeholder_limits.yaml";
  {
    std::ofstream file(temporary);
    file << "robot:\n  source: the URDF\n  joints:\n";
    for (int axis = 1; axis <= kDof; ++axis)
      file << "    - {name: lbr_iiwa_joint_" << axis
           << ", velocity_limit_rad_s: 1, torque_limit_nm: 300, "
              "dry_friction_nm: 0}\n";
  }
  try {
    tat::Limits::fromYaml(temporary, kDof);
    ADD_FAILURE() << "the placeholder loaded";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find("placeholder"), std::string::npos)
        << error.what();
  }
}

/// A payload must make the arm heavier, not lighter, and must leave the
/// actuated joint count alone.
TEST(RobotModel, PayloadLoadsTheArm) {
  const Eigen::VectorXd q = Eigen::VectorXd::Zero(kDof);
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(kDof);
  Eigen::VectorXd extended(kDof);
  extended << 0.0, 1.5, 0.0, -0.3, 0.0, 0.2, 0.0;  // arm out, worst moment arm
  const tat::RobotModel empty(urdf(), limits(), tat_test::kukaPayload(0.0),
                              inertiaConfig());
  const tat::RobotModel loaded(urdf(), limits(), tat_test::kukaPayload(7.0),
                               inertiaConfig());
  EXPECT_EQ(empty.dof(), loaded.dof());
  const double shoulder_empty =
      std::abs(empty.inverseDynamics(extended, zero, zero)(1));
  const double shoulder_loaded =
      std::abs(loaded.inverseDynamics(extended, zero, zero)(1));
  EXPECT_GT(shoulder_loaded, shoulder_empty * 1.5)
      << "7 kg at the end effector barely changed the shoulder torque";
}

}  // namespace
