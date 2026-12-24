// What the wrapper has to get right on its own.
//
// The arithmetic is the library's and is tested against the PyBullet
// prototype there. What is new here is everything around it: reading
// parameters, refusing bad ones, and above all matching joints by name
// rather than by position. That last one is the whole risk of a ROS
// wrapper: MoveIt's group order, a message's order and the URDF's order
// are three different orders, and mixing them up produces torques for a
// robot that does not exist, with no error anywhere.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tat/controller_interpolation.hpp>

#include "torque_aware_trajectory_ros/certification.hpp"

namespace {

using torque_aware_trajectory_ros::Certification;

std::string modelDirectory() { return std::string(TAT_MODEL_DIR); }

std::string readUrdf() {
  const std::string path = modelDirectory() + "/models/kuka_iiwa/model.urdf";
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open " + path);
  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

rclcpp::Node::SharedPtr nodeWith(std::vector<rclcpp::Parameter> overrides,
                                 bool with_description = true) {
  if (with_description)
    overrides.emplace_back("robot_description", readUrdf());
  rclcpp::NodeOptions options;
  options.parameter_overrides(overrides);
  static int counter = 0;
  return std::make_shared<rclcpp::Node>(
      "certification_test_" + std::to_string(counter++), options);
}

/// The arm: its limits, where its inertias come from, what a payload
/// hangs on and where its centre of mass is, and that there is none yet.
std::vector<rclcpp::Parameter> realLimits() {
  return {
      rclcpp::Parameter("inertia_yaml", "urdf"),
      rclcpp::Parameter("end_effector_link", "lbr_iiwa_link_7"),
      rclcpp::Parameter("payload_kg", 0.0),
      rclcpp::Parameter("payload_offset_m",
                        std::vector<double>{0.0, 0.0, 0.05}),
      rclcpp::Parameter("limits_joint_names",
                        std::vector<std::string>{
                            "lbr_iiwa_joint_1", "lbr_iiwa_joint_2",
                            "lbr_iiwa_joint_3", "lbr_iiwa_joint_4",
                            "lbr_iiwa_joint_5", "lbr_iiwa_joint_6",
                            "lbr_iiwa_joint_7"}),
      rclcpp::Parameter("limits_source", "config/kuka_iiwa_limits.yaml"),
      rclcpp::Parameter("torque_limits_nm",
                        std::vector<double>{176.0, 176.0, 110.0, 110.0, 110.0,
                                            40.0, 40.0}),
      rclcpp::Parameter("velocity_limits_rad_s",
                        std::vector<double>{1.71, 1.71, 1.75, 2.27, 2.44, 3.14,
                                            3.14}),
      rclcpp::Parameter("acceleration_limit_rad_s2", 60.0),
  };
}

Certification certificationWith(std::vector<rclcpp::Parameter> overrides) {
  auto node = nodeWith(std::move(overrides));
  return Certification(Certification::Parameters::declare(node, ""));
}

}  // namespace

TEST(Parameters, TakesTheJointsFromTheModelAndNotFromAList) {
  const Certification certification = certificationWith(realLimits());
  EXPECT_EQ(certification.jointNames(),
            (std::vector<std::string>{
                "lbr_iiwa_joint_1", "lbr_iiwa_joint_2", "lbr_iiwa_joint_3",
                "lbr_iiwa_joint_4", "lbr_iiwa_joint_5", "lbr_iiwa_joint_6",
                "lbr_iiwa_joint_7"}));
}

TEST(Parameters, RefusesTheUrdfPlaceholder) {
  auto overrides = realLimits();
  overrides.emplace_back(
      "torque_limits_nm",
      std::vector<double>{300.0, 300.0, 300.0, 300.0, 300.0, 300.0, 300.0});
  // The URDF really does say 300 Nm on every axis, so this is the
  // mistake a user is most likely to make: copying the limits out of
  // the model that is right there.
  EXPECT_THROW(certificationWith(overrides), std::runtime_error);
}

/// The same arm under other joint names: a robot nobody has given limits
/// for. Its seven axes are not a reason to hold it to KUKA's numbers.
std::string otherArm() {
  std::string text = readUrdf();
  const std::string from = "lbr_iiwa_joint_", to = "other_arm_joint_";
  for (auto at = text.find(from); at != std::string::npos;
       at = text.find(from, at + to.size()))
    text.replace(at, from.size(), to);
  return text;
}

TEST(Limits, OfOneArmAreRefusedByAnother) {
  auto inline_limits = realLimits();
  inline_limits.emplace_back("robot_description", otherArm());
  const std::vector<rclcpp::Parameter> from_file = {
      rclcpp::Parameter("robot_description", otherArm()),
      rclcpp::Parameter("inertia_yaml", "urdf"),
      rclcpp::Parameter("payload_kg", 0.0),
      rclcpp::Parameter("limits_yaml",
                        modelDirectory() + "/config/kuka_iiwa_limits.yaml")};
  for (const auto &parameters : {inline_limits, from_file}) {
    auto node = nodeWith(parameters, /*with_description=*/false);
    try {
      const Certification certification(
          Certification::Parameters::declare(node, ""));
      ADD_FAILURE() << "KUKA's limits were accepted for another arm";
    } catch (const std::exception &error) {
      EXPECT_NE(std::string(error.what()).find("other_arm_joint_1"),
                std::string::npos)
          << error.what();
    }
  }
}

/// Two sets of limits, and no telling from outside which one counted.
TEST(Limits, GivenTwiceAreRefused) {
  auto parameters = realLimits();
  parameters.emplace_back("limits_yaml",
                          modelDirectory() + "/config/kuka_iiwa_limits.yaml");
  EXPECT_THROW(certificationWith(parameters), std::runtime_error);
}

/// The speed check and the retiming use the velocity limits outside the
/// model, so matching names inside the model alone is not enough.
TEST(Limits, FollowTheirJointWhateverTheOrder) {
  auto shuffled = realLimits();
  for (rclcpp::Parameter &parameter : shuffled) {
    if (parameter.get_type() == rclcpp::PARAMETER_STRING_ARRAY) {
      auto names = parameter.as_string_array();
      std::reverse(names.begin(), names.end());
      parameter = rclcpp::Parameter(parameter.get_name(), names);
    } else if (parameter.get_type() == rclcpp::PARAMETER_DOUBLE_ARRAY) {
      auto values = parameter.as_double_array();
      std::reverse(values.begin(), values.end());
      parameter = rclcpp::Parameter(parameter.get_name(), values);
    }
  }
  const Certification straight = certificationWith(realLimits());
  const Certification reversed = certificationWith(shuffled);
  EXPECT_EQ(reversed.limits().torque, straight.limits().torque);
  EXPECT_EQ(reversed.limits().velocity, straight.limits().velocity);

  Eigen::MatrixXd velocities = Eigen::MatrixXd::Zero(1, 7);
  velocities(0, 0) = 3.0;  // over joint 1's 1.71 rad/s, under joint 7's 3.14
  EXPECT_NEAR(reversed.maxVelocityFraction(velocities), 3.0 / 1.71, 1e-12);

  Eigen::MatrixXd path(2, 7);
  path.row(0) << 0.0, 0.3, 0.0, -1.2, 0.0, 1.0, 0.0;
  path.row(1) << 0.9, 0.9, 0.2, -0.6, 0.1, 0.5, 0.3;
  EXPECT_EQ(reversed.fromPath(path, 0.0).trajectory.duration,
            straight.fromPath(path, 0.0).trajectory.duration);
}

namespace {
std::vector<rclcpp::Parameter> without(const std::string &name,
                                       std::vector<rclcpp::Parameter> all) {
  all.erase(std::remove_if(all.begin(), all.end(),
                           [&name](const rclcpp::Parameter &parameter) {
                             return parameter.get_name() == name;
                           }),
            all.end());
  return all;
}

std::string refusalOf(const std::vector<rclcpp::Parameter> &parameters) {
  try {
    certificationWith(parameters);
  } catch (const std::exception &error) {
    return error.what();
  }
  return {};
}
}  // namespace

/// Which inertias an arm has is not something to guess: a URDF's can be
/// placeholders, and another file's are another arm's.
TEST(Inertia, HasToSayWhereItComesFrom) {
  const std::string file =
      modelDirectory() + "/config/kuka_iiwa_pybullet_inertia.yaml";
  EXPECT_NE(refusalOf(without("inertia_yaml", realLimits()))
                .find("inertia_yaml"),
            std::string::npos);
  auto parameters = without("inertia_yaml", realLimits());
  parameters.emplace_back("inertia_yaml", "");
  EXPECT_NE(refusalOf(parameters).find("inertia_yaml"), std::string::npos)
      << "an empty string is not a choice";
  for (const std::string &source : {std::string("urdf"), file}) {
    parameters.back() = rclcpp::Parameter("inertia_yaml", source);
    EXPECT_EQ(refusalOf(parameters), "") << source;
  }
}

/// A payload hangs on a link, and only the user knows which.
TEST(EndEffector, HasToBeNamedForAPayload) {
  auto parameters = without("end_effector_link", realLimits());
  EXPECT_EQ(refusalOf(parameters), "") << "an empty arm needs none";
  parameters.emplace_back("payload_kg", 2.0);
  EXPECT_NE(refusalOf(parameters).find("end_effector_link"),
            std::string::npos);

  parameters.pop_back();
  auto node = nodeWith(parameters);
  Certification certification(Certification::Parameters::declare(node, ""));
  const auto handle = certification.followPayloadParameter(node, "");
  EXPECT_FALSE(
      node->set_parameter(rclcpp::Parameter("payload_kg", 2.0)).successful);
  EXPECT_DOUBLE_EQ(certification.payload(), 0.0);
  EXPECT_ANY_THROW(certification.modelFor(2.0));
}

/// Where a load's weight is matters as much as how much there is. 50 mm
/// from the flange, the prototype's load, used to stand in for any other.
TEST(Payload, NeedsACentreOfMass) {
  auto parameters = without("payload_offset_m", realLimits());
  EXPECT_EQ(refusalOf(parameters), "") << "an empty arm needs none";

  auto node = nodeWith(parameters);
  Certification certification(Certification::Parameters::declare(node, ""));
  const auto handle = certification.followPayloadParameter(node, "");
  const auto result = node->set_parameter(rclcpp::Parameter("payload_kg", 2.0));
  EXPECT_FALSE(result.successful);
  EXPECT_NE(result.reason.find("payload_offset_m"), std::string::npos)
      << result.reason;
  EXPECT_DOUBLE_EQ(certification.payload(), 0.0);
  EXPECT_ANY_THROW(certification.modelFor(2.0));
  EXPECT_NO_THROW(certification.modelFor(0.0));

  parameters.emplace_back("payload_kg", 2.0);
  EXPECT_NE(refusalOf(parameters).find("payload_offset_m"), std::string::npos);
  parameters.emplace_back("payload_offset_m", std::vector<double>{0.0, 0.05});
  EXPECT_NE(refusalOf(parameters).find("payload_offset_m"), std::string::npos)
      << "two numbers are not a place";
}

/// Saying nothing about the load is not the same as saying there is none.
TEST(Payload, HasToBeStatedEvenWhenItIsZero) {
  EXPECT_NE(refusalOf(without("payload_kg", realLimits())).find("payload_kg"),
            std::string::npos);
}

/// Only the mass is followed while the node runs. Taking the rest without
/// using it would leave the old load in force and look like the new one.
TEST(Payload, IsOnlyChangedInWhatIsFollowed) {
  auto node = nodeWith(realLimits());
  Certification certification(Certification::Parameters::declare(node, ""));
  const auto handle = certification.followPayloadParameter(node, "");
  for (const rclcpp::Parameter &parameter :
       {rclcpp::Parameter("payload_offset_m",
                          std::vector<double>{0.0, 0.0, 0.3}),
        rclcpp::Parameter("payload_inertia_per_kg_m2",
                          std::vector<double>{0.01, 0.01, 0.01, 0, 0, 0}),
        rclcpp::Parameter("end_effector_link", "lbr_iiwa_link_6")})
    EXPECT_FALSE(node->set_parameter(parameter).successful)
        << parameter.get_name();
  EXPECT_TRUE(
      node->set_parameter(rclcpp::Parameter("payload_kg", 2.0)).successful);
}

/// Any mass, as it is: 7.0004 kg used to be served by the model built for
/// 7 kg, and with an inertia file anything but 0, 2 and 7 was refused.
TEST(Payload, IsNotRounded) {
  auto parameters = without("inertia_yaml", realLimits());
  parameters.emplace_back(
      "inertia_yaml",
      modelDirectory() + "/config/kuka_iiwa_pybullet_inertia.yaml");
  const Certification certification = certificationWith(parameters);
  for (const double mass : {7.0, 7.0004, 3.0, 1e-4})
    EXPECT_EQ(certification.modelFor(mass).payload().mass_kg, mass);
}

TEST(Payload, HasTheShapeItIsGiven) {
  const Eigen::VectorXd q = Eigen::VectorXd::Constant(7, 0.4),
                        a = Eigen::VectorXd::Constant(7, 5.0);
  const auto torque = [&](std::vector<rclcpp::Parameter> extra) {
    auto parameters = realLimits();
    parameters.insert(parameters.end(), extra.begin(), extra.end());
    return Eigen::VectorXd(certificationWith(parameters)
                               .modelFor(3.0)
                               .inverseDynamics(q, 0.0 * q, a));
  };
  const auto parameter = [](std::vector<double> value) {
    return rclcpp::Parameter("payload_inertia_per_kg_m2", std::move(value));
  };
  const Eigen::VectorXd point = torque({});
  EXPECT_EQ(torque({parameter({0, 0, 0, 0, 0, 0})}), point);
  // 3 kg of it is 0.12 kg m^2 about the last axis, and that axis is
  // accelerating at several rad/s^2.
  const Eigen::VectorXd shaped =
      torque({parameter({0.03, 0.03, 0.04, 0.0, 0.0, 0.0})});
  EXPECT_GT((shaped - point).cwiseAbs().maxCoeff(), 0.1);
  // Order: ixx, iyy, izz, ixy, ixz, iyz.
  auto node_parameters = realLimits();
  node_parameters.push_back(parameter({0.03, 0.031, 0.04, 1e-3, 2e-3, 3e-3}));
  const Certification certification = certificationWith(node_parameters);
  Eigen::Matrix3d expected;
  expected << 0.03, 1e-3, 2e-3, 1e-3, 0.031, 3e-3, 2e-3, 3e-3, 0.04;
  EXPECT_EQ(certification.modelFor(1.0).payload().inertia_per_kg, expected);

  for (const std::vector<double> &bad :
       {std::vector<double>{0.03, 0.03, 0.04}, {0.01, 0.01, 0.05, 0, 0, 0},
        {0.01, 0.01, std::nan(""), 0, 0, 0}}) {
    auto parameters = realLimits();
    parameters.push_back(parameter(bad));
    EXPECT_NE(refusalOf(parameters).find("inertia"), std::string::npos)
        << "refused when the node starts, not with the first payload";
  }
}

/// A joint's name is not a link's, and a misspelt link is found out when
/// the node starts rather than with the first payload.
TEST(EndEffector, HasToBeALinkOfTheArm) {
  for (const std::string name : {"tool0", "lbr_iiwa_joint_7"}) {
    auto parameters = without("end_effector_link", realLimits());
    parameters.emplace_back("end_effector_link", name);
    EXPECT_NE(refusalOf(parameters).find(name), std::string::npos) << name;
  }
}

TEST(Limits, WithoutJointNamesAreRefused) {
  const auto parameters = without("limits_joint_names", realLimits());
  EXPECT_THROW(certificationWith(parameters), std::runtime_error);
}

TEST(JointOrder, RefusesAJointTheArmDoesNotHaveOnTopOfItsOwn) {
  const Certification certification = certificationWith(realLimits());
  std::vector<std::string> names = certification.jointNames();
  names.push_back("gripper_joint");
  EXPECT_THROW(certification.reorder(names, Eigen::MatrixXd::Zero(2, 8)),
               std::invalid_argument);
  names.back() = names.front();
  EXPECT_THROW(certification.reorder(names, Eigen::MatrixXd::Zero(2, 8)),
               std::invalid_argument)
      << "the same joint twice has two positions, and one was picked";
}

TEST(Parameters, RefusesToStartWithNoLimitsAtAll) {
  auto node = nodeWith({});
  EXPECT_THROW(Certification::Parameters::declare(node, ""),
               std::runtime_error);
}

TEST(Parameters, RefusesToStartWithNoRobot) {
  auto node = nodeWith(realLimits(), /*with_description=*/false);
  EXPECT_THROW(Certification::Parameters::declare(node, ""),
               std::runtime_error);
}

TEST(Parameters, ReadsTheLibrarysOwnLimitsFile) {
  const Certification certification = certificationWith(
      {rclcpp::Parameter("inertia_yaml", "urdf"),
       rclcpp::Parameter("payload_kg", 0.0),
       rclcpp::Parameter("limits_yaml",
                         modelDirectory() + "/config/kuka_iiwa_limits.yaml")});
  const Eigen::VectorXd torque =
      certification.modelFor(0.0).limits().torque;
  ASSERT_EQ(torque.size(), 7);
  EXPECT_DOUBLE_EQ(torque(0), 176.0);
  EXPECT_DOUBLE_EQ(torque(6), 40.0);
}

TEST(JointOrder, ReordersByNameAndNotByPosition) {
  const Certification certification = certificationWith(realLimits());
  // The same configuration, named in reverse.
  std::vector<std::string> reversed = certification.jointNames();
  std::reverse(reversed.begin(), reversed.end());
  Eigen::MatrixXd values(2, 7);
  values << 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7,
            1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7;
  const Eigen::MatrixXd reordered = certification.reorder(reversed, values);
  for (int axis = 0; axis < 7; ++axis) {
    EXPECT_DOUBLE_EQ(reordered(0, axis), values(0, 6 - axis));
    EXPECT_DOUBLE_EQ(reordered(1, axis), values(1, 6 - axis));
  }
}

TEST(JointOrder, RefusesAConfigurationThatIsMissingAJoint) {
  const Certification certification = certificationWith(realLimits());
  std::vector<std::string> short_list = certification.jointNames();
  short_list.pop_back();
  const Eigen::MatrixXd values = Eigen::MatrixXd::Zero(2, 6);
  EXPECT_THROW(certification.reorder(short_list, values),
               std::invalid_argument);
}

TEST(JointOrder, RefusesAJointTheArmDoesNotHave) {
  const Certification certification = certificationWith(realLimits());
  std::vector<std::string> wrong = certification.jointNames();
  wrong[3] = "shoulder_pan_joint";  // a UR's name, on a KUKA
  EXPECT_THROW(certification.reorder(wrong, Eigen::MatrixXd::Zero(2, 7)),
               std::invalid_argument);
}

TEST(Retiming, TimesAPathAndStaysInsideTheLimits) {
  const Certification certification = certificationWith(realLimits());
  Eigen::MatrixXd path(3, 7);
  path.setZero();
  path.row(0) << 0.0, 0.3, 0.0, -1.2, 0.0, 1.0, 0.0;
  path.row(1) << 0.4, 0.6, 0.0, -1.0, 0.0, 0.8, 0.0;
  path.row(2) << 0.8, 0.9, 0.0, -0.8, 0.0, 0.6, 0.0;

  const tat::Certificate light = certification.fromPath(path, 0.0);
  ASSERT_TRUE(light.parameterized) << light.reason;
  EXPECT_TRUE(light.certified());
  EXPECT_GT(light.trajectory.duration, 0.0);
  ASSERT_EQ(light.torque.size(), 1u);
  EXPECT_LE(light.torque.front().max_utilization, 1.0);

  // The same path with 7 kg on the flange cannot be driven as fast:
  // holding the load costs torque before any of it goes into motion.
  const tat::Certificate loaded = certification.fromPath(path, 7.0);
  ASSERT_TRUE(loaded.parameterized) << loaded.reason;
  EXPECT_TRUE(loaded.certified());
  EXPECT_GT(loaded.trajectory.duration, light.trajectory.duration);
}

/// The sampling convention, which is the prototype's and is easy to
/// get wrong: the samples are spread evenly over the duration, with
/// enough of them that no gap is coarser than the configured period.
/// So the spacing is the period or finer, never exactly the period
/// unless the duration happens to divide by it.
TEST(Retiming, SamplesEvenlyAndNoCoarserThanTheConfiguredPeriod) {
  const Certification certification = certificationWith(realLimits());
  Eigen::MatrixXd path(2, 7);
  path.row(0) << 0.0, 0.3, 0.0, -1.2, 0.0, 1.0, 0.0;
  path.row(1) << 0.9, 0.9, 0.2, -0.6, 0.1, 0.5, 0.3;
  const tat::Certificate certificate = certification.fromPath(path, 0.0);
  ASSERT_TRUE(certificate.parameterized) << certificate.reason;
  const Eigen::VectorXd &times = certificate.trajectory.times;
  const double period = certification.parameters().sample_period_s;
  ASSERT_GT(times.size(), 2);
  EXPECT_DOUBLE_EQ(times(0), 0.0);
  EXPECT_DOUBLE_EQ(times(times.size() - 1), certificate.trajectory.duration);
  const double spacing = times(1) - times(0);
  EXPECT_LE(spacing, period);
  EXPECT_GT(spacing, 0.5 * period) << "many more samples than asked for";
  for (int row = 0; row + 1 < times.size(); ++row)
    EXPECT_NEAR(times(row + 1) - times(row), spacing, 1e-12);
}

TEST(AsGiven, JudgesTheTimingItWasHandedRatherThanOneOfItsOwn) {
  const Certification certification = certificationWith(realLimits());
  // Standing still at full extension: no motion, so whatever torque
  // this needs is gravity alone, and it cannot be reduced by going
  // slower. 7 kg held out at the end of the arm is the case the whole
  // library exists for.
  Eigen::MatrixXd positions(2, 7);
  positions.setZero();
  positions.row(0) << 0.0, 1.57, 0.0, 0.0, 0.0, 0.0, 0.0;
  positions.row(1) = positions.row(0);
  const Eigen::MatrixXd still = Eigen::MatrixXd::Zero(2, 7);
  Eigen::VectorXd times(2);
  times << 0.0, 1.0;

  const auto light =
      certification.asGiven(times, positions, still, still, 0.0);
  const auto loaded =
      certification.asGiven(times, positions, still, still, 7.0);
  EXPECT_GT(loaded.max_utilization, light.max_utilization)
      << "a payload must cost torque even at a standstill";
  EXPECT_EQ(light.samples, 2);
}

TEST(Derivatives, DifferentiatesAPathItWasGivenNoDerivativesFor) {
  // t^3 on one axis, exactly representable by a cubic, so the fitted
  // spline is the function itself and its derivatives are 3t^2 and 6t.
  Eigen::VectorXd times(5);
  times << 0.0, 0.25, 0.5, 0.75, 1.0;
  Eigen::MatrixXd positions(5, 1);
  for (int row = 0; row < times.size(); ++row)
    positions(row, 0) = std::pow(times(row), 3);

  const auto derivatives = Certification::differentiate(times, positions);
  for (int row = 0; row < times.size(); ++row) {
    EXPECT_NEAR(derivatives.velocities(row, 0), 3.0 * times(row) * times(row),
                1e-12);
    EXPECT_NEAR(derivatives.accelerations(row, 0), 6.0 * times(row), 1e-12);
  }
}

TEST(AsGiven, AlsoReportsSpeedAgainstTheJointLimits) {
  const Certification certification = certificationWith(realLimits());
  Eigen::MatrixXd velocities(2, 7);
  velocities.setZero();
  // Axis 1's limit is 1.71 rad/s and axis 7's is 3.14.
  velocities(0, 0) = 1.71 / 2.0;
  velocities(1, 6) = 3.14 * 1.5;
  EXPECT_NEAR(certification.maxVelocityFraction(velocities), 1.5, 1e-12);
  EXPECT_DOUBLE_EQ(
      certification.maxVelocityFraction(Eigen::MatrixXd::Zero(2, 7)), 0.0);
}

TEST(Derivatives, FallsBackToAParabolaOnThreeInstants) {
  // Three points admit no cubic spline -- not-a-knot needs four
  // breakpoints -- and a parabola through them is the interpolant
  // rather than a choice. A three-point trajectory with timing is a
  // perfectly ordinary thing for a caller to send.
  Eigen::VectorXd times(3);
  times << 0.0, 0.3, 0.9;
  Eigen::MatrixXd positions(3, 2);
  const auto value = [](double t) { return 2.0 * t * t - 0.5 * t + 1.0; };
  const auto other = [](double t) { return -t * t + 3.0 * t; };
  for (int row = 0; row < 3; ++row) {
    positions(row, 0) = value(times(row));
    positions(row, 1) = other(times(row));
  }
  const auto derivatives = Certification::differentiate(times, positions);
  EXPECT_NE(derivatives.method.find("parabola"), std::string::npos);
  for (int row = 0; row < 3; ++row) {
    EXPECT_NEAR(derivatives.velocities(row, 0), 4.0 * times(row) - 0.5, 1e-12);
    EXPECT_NEAR(derivatives.velocities(row, 1), -2.0 * times(row) + 3.0,
                1e-12);
    EXPECT_NEAR(derivatives.accelerations(row, 0), 4.0, 1e-12);
    EXPECT_NEAR(derivatives.accelerations(row, 1), -2.0, 1e-12);
  }
}

TEST(Derivatives, TwoInstantsAreAStraightLineAndSaySo) {
  Eigen::VectorXd times(2);
  times << 0.0, 2.0;
  Eigen::MatrixXd positions(2, 1);
  positions << 1.0, 5.0;
  const auto derivatives = Certification::differentiate(times, positions);
  EXPECT_DOUBLE_EQ(derivatives.velocities(0, 0), 2.0);
  EXPECT_DOUBLE_EQ(derivatives.velocities(1, 0), 2.0);
  EXPECT_DOUBLE_EQ(derivatives.accelerations(0, 0), 0.0);
  EXPECT_NE(derivatives.method.find("straight line"), std::string::npos);
}

TEST(Derivatives, RefusesInstantsThatDoNotAdvance) {
  Eigen::VectorXd times(3);
  times << 0.0, 0.5, 0.5;
  EXPECT_THROW(Certification::differentiate(times, Eigen::MatrixXd::Zero(3, 1)),
               std::invalid_argument);
}

TEST(Payload, ChangesWhatTheArmIsTimedForWithoutARestart) {
  auto parameters = realLimits();
  parameters.emplace_back("payload_kg", 0.0);
  auto node = nodeWith(parameters);
  Certification certification(Certification::Parameters::declare(node, ""));
  const auto handle = certification.followPayloadParameter(node, "");

  EXPECT_DOUBLE_EQ(certification.payload(), 0.0);
  const auto result =
      node->set_parameter(rclcpp::Parameter("payload_kg", 7.0));
  ASSERT_TRUE(result.successful) << result.reason;
  EXPECT_DOUBLE_EQ(certification.payload(), 7.0);

  // And it is the payload the work is actually done at, not just a
  // number that was stored: a loaded arm needs more torque to hold
  // still than an empty one.
  Eigen::MatrixXd waypoints(2, 7);
  waypoints << 0.0, 0.4, 0.0, -1.0, 0.0, 1.0, 0.0,
               0.3, 0.4, 0.0, -1.0, 0.0, 1.0, 0.0;
  const double loaded = certification.fromPath(waypoints, 7.0)
                            .torque.front().max_utilization;
  const double empty = certification.fromPath(waypoints, 0.0)
                           .torque.front().max_utilization;
  EXPECT_GT(loaded, empty);
}

TEST(Payload, RefusesAMassThatIsNotOneAndKeepsTheOldValue) {
  auto parameters = realLimits();
  parameters.emplace_back("payload_kg", 7.0);
  auto node = nodeWith(parameters);
  Certification certification(Certification::Parameters::declare(node, ""));
  const auto handle = certification.followPayloadParameter(node, "");

  for (double bad : {-1.0, std::numeric_limits<double>::quiet_NaN()}) {
    const auto result =
        node->set_parameter(rclcpp::Parameter("payload_kg", bad));
    EXPECT_FALSE(result.successful) << bad << " should not be a payload";
    // The old payload has to survive a rejected change. Falling back to
    // zero would quietly certify the arm against an empty gripper.
    EXPECT_DOUBLE_EQ(certification.payload(), 7.0);
  }
}

namespace {
const std::vector<double> kNotNumbers = {
    std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity()};
}  // namespace

/// A request's payload does not go through setPayload. NaN is not less
/// than zero, so it was taken as a mass, and not greater than zero
/// either, so the model was built with none: certified empty.
TEST(NotANumber, IsNotARequestsPayload) {
  auto parameters = realLimits();
  parameters.emplace_back("payload_kg", 2.0);
  const Certification certification = certificationWith(parameters);
  for (const double bad : kNotNumbers) {
    EXPECT_THROW(certification.payloadOrDefault(bad), std::invalid_argument)
        << bad;
    EXPECT_THROW(certification.modelFor(bad), std::invalid_argument) << bad;
  }
}

/// An infinite tolerance passes everything; the others switch off or
/// distort what they configure.
TEST(NotANumber, IsNotAParameter) {
  for (const std::string name :
       {"tolerance", "acceleration_limit_rad_s2", "sample_period_s",
        "max_waypoint_spacing_rad", "payload_kg"})
    for (const double bad : kNotNumbers) {
      auto parameters = realLimits();
      parameters.emplace_back(name, bad);
      EXPECT_ANY_THROW(certificationWith(parameters)) << name << " " << bad;
    }
  for (const std::string name :
       {"torque_limits_nm", "velocity_limits_rad_s"})
    for (const double bad : kNotNumbers) {
      auto parameters = realLimits();
      parameters.emplace_back(name, std::vector<double>{1, bad, 1, 1, 1, 1, 1});
      EXPECT_ANY_THROW(certificationWith(parameters)) << name << " " << bad;
    }
  for (const double bad : kNotNumbers) {
    auto parameters = realLimits();
    parameters.emplace_back("payload_offset_m",
                            std::vector<double>{0.0, bad, 0.05});
    EXPECT_ANY_THROW(certificationWith(parameters)) << "offset " << bad;
  }
}

TEST(NotANumber, IsNotAMotion) {
  const Certification certification = certificationWith(realLimits());
  Eigen::VectorXd times(3);
  times << 0.0, 1.0, 2.0;
  const Eigen::MatrixXd still = Eigen::MatrixXd::Zero(3, 7);
  for (const double bad : kNotNumbers) {
    Eigen::MatrixXd spoiled = still;
    spoiled(1, 3) = bad;
    EXPECT_ANY_THROW(certification.maxVelocityFraction(spoiled)) << bad;
    EXPECT_ANY_THROW(certification.asGiven(times, spoiled, still, still, 0.0));
    EXPECT_ANY_THROW(certification.asGiven(times, still, spoiled, still, 0.0));
    EXPECT_ANY_THROW(certification.asGiven(times, still, still, spoiled, 0.0));
    EXPECT_ANY_THROW(
        certification.asExecuted(times, spoiled, still, still, 0.0));
    Eigen::MatrixXd path = still;
    path.col(0) << 0.0, 0.2, 0.4;
    path(1, 3) = bad;
    EXPECT_ANY_THROW(certification.fromPath(path, 0.0)) << bad;
  }
}

TEST(AsExecuted, RefusesTimesThatDoNotAdvance) {
  const Certification certification = certificationWith(realLimits());
  Eigen::VectorXd times(4);
  Eigen::MatrixXd positions = Eigen::MatrixXd::Zero(4, 7);
  positions.bottomRows(2).col(0).setConstant(1.0);
  const Eigen::MatrixXd still = Eigen::MatrixXd::Zero(4, 7);
  times << 0.0, 1.0, 1.0, 2.0;  // one radian in no time
  EXPECT_THROW(certification.asExecuted(times, positions, still, still, 0.0),
               std::invalid_argument);
}

TEST(Payload, ARequestsOwnPayloadOverridesTheCurrentDefault) {
  auto parameters = realLimits();
  parameters.emplace_back("payload_kg", 2.0);
  Certification certification = certificationWith(parameters);
  EXPECT_DOUBLE_EQ(certification.payloadOrDefault(-1.0), 2.0);
  EXPECT_DOUBLE_EQ(certification.payloadOrDefault(7.0), 7.0);
  certification.setPayload(5.0);
  EXPECT_DOUBLE_EQ(certification.payloadOrDefault(-1.0), 5.0);
}

namespace {

/// A path with enough swing in it that the velocity limits bind, so
/// that halving them has somewhere to show.
Eigen::MatrixXd swingingPath() {
  Eigen::MatrixXd waypoints(3, 7);
  waypoints << 0.0, 0.4, 0.0, -1.0, 0.0, 1.0, 0.0,
               0.6, 0.1, 0.4, -1.6, -0.3, 1.3, 0.4,
               1.2, 0.5, 0.0, -0.9, 0.2, 0.7, 0.0;
  return waypoints;
}

TEST(AsExecuted, JudgesTheControllersQuinticAndNotJustThePoints) {
  // The waypoint-only retiming of the swinging path at 7 kg is inside
  // the limits at its points and over between them; the retiming with
  // the controller recheck is inside both. Judged as handed over, with
  // the velocities and accelerations it carries.
  auto parameters = realLimits();
  parameters.emplace_back("payload_kg", 7.0);
  auto waypoints_only = parameters;
  waypoints_only.emplace_back("controller_recheck", false);
  const Certification certification = certificationWith(parameters);
  const Eigen::MatrixXd path = swingingPath();

  const auto plain = certificationWith(waypoints_only).fromPath(path, 7.0);
  ASSERT_TRUE(plain.certified()) << plain.reason;
  const auto &w = plain.trajectory;
  const auto at_points =
      certification.asGiven(w.times, w.positions, w.velocities, w.accelerations, 7.0);
  const auto between = certification.asExecuted(w.times, w.positions, w.velocities,
                                                w.accelerations, 7.0);
  EXPECT_EQ(between.interpolation, tat::Interpolation::kQuintic);
  EXPECT_LE(at_points.max_utilization, 1.0);
  EXPECT_GT(between.torque.max_utilization, 1.0);
  EXPECT_FALSE(between.within(0.0));
  EXPECT_GT(between.probes, w.times.size());

  const auto checked = certification.fromPath(path, 7.0);
  ASSERT_TRUE(checked.certified()) << checked.reason;
  const auto &c = checked.trajectory;
  const auto fixed = certification.asExecuted(c.times, c.positions, c.velocities,
                                              c.accelerations, 7.0);
  EXPECT_LE(fixed.torque.max_utilization, 1.0);
  EXPECT_TRUE(fixed.within(0.0));
  std::printf("  swinging path at 7 kg, as executed: %.4f of a limit from the "
              "waypoint-only retiming, %.4f from the checked one\n",
              between.torque.max_utilization, fixed.torque.max_utilization);
}

TEST(AsExecuted, InterpolatesWhatThePointsCarryAndNothingElse) {
  const Certification certification = certificationWith(realLimits());
  const auto retimed = certification.fromPath(swingingPath(), 0.0);
  ASSERT_TRUE(retimed.parameterized) << retimed.reason;
  const auto &w = retimed.trajectory;
  const Eigen::MatrixXd none;

  const auto cubic = certification.asExecuted(w.times, w.positions, w.velocities, none, 0.0);
  EXPECT_EQ(cubic.interpolation, tat::Interpolation::kCubic);
  EXPECT_EQ(cubic.velocity_steps, 0);

  // Positions alone: straight lines, whose velocity steps at every point
  // where the path bends. Never certified, whatever the probes say.
  const auto line = certification.asExecuted(w.times, w.positions, none, none, 0.0);
  EXPECT_EQ(line.interpolation, tat::Interpolation::kLinear);
  EXPECT_GT(line.velocity_steps, 0);
  EXPECT_FALSE(line.within(0.0));

  EXPECT_THROW(certification.asExecuted(w.times, w.positions, none, w.accelerations, 0.0),
               std::invalid_argument);
}

TEST(AsExecuted, AStraightLineThatDoesNotBendHasNoStep) {
  // Two points, so one segment and no interior point to step at: the
  // controller's line is the whole motion, at constant speed, and the
  // unloaded arm holds it.
  const Certification certification = certificationWith(realLimits());
  Eigen::VectorXd times(2);
  times << 0.0, 2.0;
  Eigen::MatrixXd positions = Eigen::MatrixXd::Zero(2, 7);
  positions(1, 0) = 0.5;
  const Eigen::MatrixXd none;
  const auto line = certification.asExecuted(times, positions, none, none, 0.0);
  EXPECT_EQ(line.interpolation, tat::Interpolation::kLinear);
  EXPECT_EQ(line.velocity_steps, 0);
  EXPECT_NEAR(line.max_velocity_fraction, 0.25 / 1.71, 1e-12);
  EXPECT_TRUE(line.within(0.0));
}

}  // namespace

TEST(Scaling, HalfSpeedTakesLongerAndStaysUnderHalfTheVelocityLimit) {
  const Certification certification = certificationWith(realLimits());
  const Eigen::MatrixXd waypoints = swingingPath();

  const auto full = certification.fromPath(waypoints, 0.0);
  ASSERT_TRUE(full.parameterized) << full.reason;
  const auto half = certification.fromPath(
      waypoints, 0.0, Certification::Scaling{0.5, 1.0});
  ASSERT_TRUE(half.parameterized) << half.reason;

  EXPECT_GT(half.trajectory.duration, full.trajectory.duration);
  // The point of the factor: not merely slower, but slower by the
  // amount asked for. A tiny allowance because the rescaling that
  // follows the solver carries a 0.1% margin of its own.
  EXPECT_LE(certification.maxVelocityFraction(half.trajectory.velocities),
            0.5 + 1e-6);
  // And the unscaled one really was using more than that, or the
  // assertion above would pass for the wrong reason.
  EXPECT_GT(certification.maxVelocityFraction(full.trajectory.velocities),
            0.5);
}

TEST(Scaling, HalfTheAccelerationAlsoTakesLonger) {
  const Certification certification = certificationWith(realLimits());
  const Eigen::MatrixXd waypoints = swingingPath();

  const auto full = certification.fromPath(waypoints, 0.0);
  const auto half = certification.fromPath(
      waypoints, 0.0, Certification::Scaling{1.0, 0.5});
  ASSERT_TRUE(half.parameterized) << half.reason;
  EXPECT_GT(half.trajectory.duration, full.trajectory.duration);
  EXPECT_LE(half.trajectory.maxAcceleration(), 0.5 * 60.0 * (1.0 + 1e-6));
}

TEST(Scaling, DoesNotRelaxTheTorqueLimits) {
  // Scaling is a caller saying "go gently"; it is not a caller being
  // handed more actuator than the hardware has. Timing the same path
  // at half speed must leave the torque verdict at least as strict.
  //
  // Compared with the controller recheck off: that recheck stretches
  // the full-speed trajectory after the fact, which lowers its peak at
  // the waypoints below the half-speed one's -- a longer trajectory, not
  // a relaxed limit. With it on, the half-speed one is still certified
  // in full, motion between the waypoints included.
  auto parameters = realLimits();
  parameters.emplace_back("payload_kg", 7.0);
  auto waypoints_only = parameters;
  waypoints_only.emplace_back("controller_recheck", false);
  const Certification certification = certificationWith(waypoints_only);
  const Eigen::MatrixXd waypoints = swingingPath();

  const auto full = certification.fromPath(waypoints, 7.0);
  const auto half = certification.fromPath(
      waypoints, 7.0, Certification::Scaling{0.5, 0.5});
  ASSERT_TRUE(half.parameterized) << half.reason;
  // Slower cannot need more of the motors than faster did.
  EXPECT_LE(half.torque.front().max_utilization,
            full.torque.front().max_utilization + 1e-9);

  const auto checked = certificationWith(parameters).fromPath(
      waypoints, 7.0, Certification::Scaling{0.5, 0.5});
  ASSERT_TRUE(checked.controller.has_value());
  EXPECT_TRUE(checked.certified());
}

TEST(Scaling, ClampsWhatTheRequestGotWrongAndSaysSo) {
  std::string complaint;
  const auto scaling = Certification::Scaling::clamped(0.0, 2.5, &complaint);
  EXPECT_DOUBLE_EQ(scaling.velocity, 1.0);
  EXPECT_DOUBLE_EQ(scaling.acceleration, 1.0);
  EXPECT_NE(complaint.find("velocity"), std::string::npos);
  EXPECT_NE(complaint.find("acceleration"), std::string::npos);

  std::string quiet;
  const auto fine = Certification::Scaling::clamped(0.5, 1.0, &quiet);
  EXPECT_DOUBLE_EQ(fine.velocity, 0.5);
  EXPECT_TRUE(quiet.empty());
}

TEST(TorqueRecheck, IsOnByDefaultHereEvenThoughTheLibraryLeavesItOff) {
  const Certification certification = certificationWith(realLimits());
  EXPECT_TRUE(certification.parameters().torque_recheck);
  EXPECT_EQ(certification.parameters().torque_recheck_max_iterations, 8);
}

TEST(TorqueRecheck, CanBeTurnedOffAndRefusesAnImpossibleIterationCount) {
  auto off = realLimits();
  off.emplace_back("torque_recheck", false);
  EXPECT_FALSE(certificationWith(off).parameters().torque_recheck);

  auto bad = realLimits();
  bad.emplace_back("torque_recheck_max_iterations", 0);
  EXPECT_THROW(certificationWith(bad), std::runtime_error);
}

TEST(TorqueRecheck, LeavesNoSampleOverTheLimitAndOnlyEverLengthens) {
  auto parameters = realLimits();
  parameters.emplace_back("payload_kg", 7.0);
  auto without = parameters;
  without.emplace_back("torque_recheck", false);

  const Certification plain = certificationWith(without);
  const Certification rechecking = certificationWith(parameters);
  const Eigen::MatrixXd waypoints = swingingPath();

  const auto before = plain.fromPath(waypoints, 7.0);
  const auto after = rechecking.fromPath(waypoints, 7.0);
  ASSERT_TRUE(before.parameterized) << before.reason;
  ASSERT_TRUE(after.parameterized) << after.reason;

  EXPECT_EQ(before.torque_recheck_passes, 0);
  EXPECT_GE(after.trajectory.duration, before.trajectory.duration);
  EXPECT_LE(after.torque.front().max_utilization, 1.0);
  if (before.torque.front().max_utilization > 1.0)
    EXPECT_GT(after.torque_recheck_passes, 0)
        << "the recheck had work to do and did not do it";
}

TEST(ControllerRecheck, IsOnByDefaultHereEvenThoughTheLibraryLeavesItOff) {
  const Certification certification = certificationWith(realLimits());
  EXPECT_TRUE(certification.parameters().controller_recheck);
  EXPECT_EQ(certification.parameters().controller_recheck_max_iterations, 8);

  auto off = realLimits();
  off.emplace_back("controller_recheck", false);
  EXPECT_FALSE(certificationWith(off).parameters().controller_recheck);

  auto bad = realLimits();
  bad.emplace_back("controller_recheck_max_iterations", 0);
  EXPECT_THROW(certificationWith(bad), std::runtime_error);
}

/// What this package certifies by default is the motion
/// joint_trajectory_controller executes from the returned waypoints:
/// scanned every 0.02 ms, five times finer than the recheck probes,
/// the quintic between them is inside every limit. And it never costs
/// more than slowing down: the trajectory only ever gets longer.
TEST(ControllerRecheck, CertifiesTheMotionBetweenTheWaypoints) {
  auto parameters = realLimits();
  parameters.emplace_back("payload_kg", 7.0);
  auto waypoints_only = parameters;
  waypoints_only.emplace_back("controller_recheck", false);

  const Eigen::MatrixXd path = swingingPath();
  const auto before = certificationWith(waypoints_only).fromPath(path, 7.0);
  const Certification certification = certificationWith(parameters);
  const auto after = certification.fromPath(path, 7.0);
  ASSERT_TRUE(before.parameterized) << before.reason;
  ASSERT_TRUE(after.parameterized) << after.reason;
  EXPECT_FALSE(before.controller.has_value());
  ASSERT_TRUE(after.controller.has_value());
  EXPECT_TRUE(after.certified());
  EXPECT_GE(after.trajectory.duration, before.trajectory.duration);

  const tat::Probing scan{2e-5, false};
  const tat::TorqueChecker checker(certification.modelFor(7.0));
  const double between = checker.check(tat::controllerMotion(
      after.trajectory, tat::probesFor(after.trajectory, scan))).max_utilization;
  EXPECT_LE(between, 1.0);
  std::printf("  swinging path at 7 kg: controller's motion at %.4f of a limit "
              "before, %.4f after, %.2f%% longer\n",
              checker.check(tat::controllerMotion(
                  before.trajectory, tat::probesFor(before.trajectory, scan)))
                  .max_utilization,
              between,
              100.0 * (after.trajectory.duration / before.trajectory.duration - 1.0));
}

/// The words for a refusal cover speed: between the points as the recheck
/// left it, and at them.
TEST(ControllerRecheck, SaysWhereARetimingIsTooFast) {
  const Certification certification = certificationWith(realLimits());
  tat::Certificate certificate = certification.fromPath(swingingPath(), 0.0);
  ASSERT_TRUE(certificate.certified());
  EXPECT_TRUE(certification.firstViolations(certificate).empty());

  auto between = certificate;
  between.controller->max_velocity_fraction = 1.02;
  between.controller->first_over_speed =
      tat::SpeedViolation{0.25, 2, -1.785, 1.75, 1.02};
  EXPECT_FALSE(between.certified());
  auto found = certification.firstViolations(between);
  ASSERT_EQ(found.size(), 1u);
  EXPECT_EQ(found[0].kind, "speed");
  EXPECT_EQ(found[0].joint, "lbr_iiwa_joint_3");
  EXPECT_EQ(found[0].time, 0.25);
  EXPECT_NEAR(found[0].excess, 0.035, 1e-12);

  auto at_points = certificate;
  at_points.velocity_limits *= 0.5;
  found = certification.firstViolations(at_points);
  ASSERT_EQ(found.size(), 1u);
  EXPECT_EQ(found[0].kind, "speed");
  // The limit it was timed for, not the arm's.
  const auto &names = certification.jointNames();
  const auto axis = std::find(names.begin(), names.end(), found[0].joint) -
                    names.begin();
  EXPECT_DOUBLE_EQ(found[0].limit, at_points.velocity_limits(axis));
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
