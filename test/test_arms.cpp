// The seven arms added for docs/arm_survey.md: each model loads with its
// rated payload, is held to its own published limits, and gets a timing
// certified inside them. The limits are written down again here, so that a
// slip in one of the files in config/ does not go unseen.
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "tat/robot_model.hpp"
#include "tat/trajectory_certifier.hpp"

namespace {

struct Arm {
  std::string id, link;
  double payload_kg;
  std::vector<double> torque_nm, speed_rad_s;
};

constexpr double kDegree = 3.14159265358979323846 / 180.0;

std::vector<double> degrees(std::vector<double> values) {
  for (double &value : values) value *= kDegree;
  return values;
}

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}

class Arms : public ::testing::TestWithParam<Arm> {
 protected:
  std::string urdf() const {
    return repoFile("models/" + GetParam().id + "/" + GetParam().id + ".urdf");
  }
  tat::RobotModel arm() const {
    return tat::RobotModel(
        urdf(),
        tat::Limits::fromYaml(repoFile("config/" + GetParam().id + "_limits.yaml")),
        {GetParam().payload_kg, GetParam().link, {0.0, 0.0, 0.05}});
  }
};

}  // namespace

TEST_P(Arms, IsHeldToItsOwnPublishedLimits) {
  const tat::RobotModel model = arm();
  ASSERT_EQ(model.dof(), static_cast<int>(GetParam().torque_nm.size()));
  for (int axis = 0; axis < model.dof(); ++axis) {
    EXPECT_DOUBLE_EQ(model.limits().torque(axis), GetParam().torque_nm[axis]);
    EXPECT_NEAR(model.limits().velocity(axis), GetParam().speed_rad_s[axis], 1e-6);
  }
  EXPECT_ANY_THROW(tat::RobotModel(
      urdf(), tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"))));
}

TEST_P(Arms, GetsACertifiedTimingAtItsRatedPayload) {
  const tat::RobotModel model = arm();
  tat::TrajectoryCertifier::Request request;
  // From the middle of what every one of these arms can reach.
  request.waypoints = Eigen::MatrixXd::Zero(3, model.dof());
  request.waypoints.col(1) << -0.5, -0.9, -1.4;
  request.waypoints.col(2) << 0.3, 0.8, 1.0;
  request.waypoints.col(3).setConstant(-1.5);
  request.waypoints.col(5) << 1.0, 1.3, 1.8;
  request.parameterization.torque_model = &model;
  request.parameterization.velocity_limits = model.limits().velocity;
  request.parameterization.acceleration_limits =
      Eigen::VectorXd::Constant(model.dof(), 60.0);
  request.torque_recheck.enabled = request.controller_recheck.enabled = true;
  const tat::Certificate certificate = tat::TrajectoryCertifier::certify(request);
  ASSERT_TRUE(certificate.certified()) << certificate.reason;
  ASSERT_TRUE(certificate.controller);
  EXPECT_LE(certificate.controller->max_velocity_fraction, 1.0);
  EXPECT_LE(certificate.controller->torque.front().max_utilization, 1.0);
}

INSTANTIATE_TEST_SUITE_P(
    Survey, Arms,
    ::testing::Values(
        Arm{"ur3e", "tool0", 3.0, {54, 54, 28, 9, 9, 9},
            degrees({180, 180, 180, 360, 360, 360})},
        Arm{"ur5e", "tool0", 5.0, {150, 150, 150, 28, 28, 28},
            degrees({180, 180, 180, 180, 180, 180})},
        Arm{"ur10e", "tool0", 12.5, {330, 330, 150, 54, 54, 54},
            degrees({120, 120, 180, 180, 180, 180})},
        Arm{"ur16e", "tool0", 16.0, {330, 330, 150, 54, 54, 54},
            degrees({120, 120, 180, 180, 180, 180})},
        Arm{"fer", "fer_link8", 3.0, {87, 87, 87, 87, 12, 12, 12},
            {2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61}},
        Arm{"fr3", "fr3_link8", 3.0, {87, 87, 87, 87, 12, 12, 12},
            {2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26}},
        Arm{"iiwa14", "iiwa_link_ee", 14.0, {320, 320, 176, 176, 110, 40, 40},
            degrees({85, 85, 100, 75, 130, 135, 135})}),
    [](const ::testing::TestParamInfo<Arm> &tested) { return tested.param.id; });
