// What the arm carries, and what it hangs on.
//
// The payload used to hang on a link whose name was written into the
// library. Any arm can carry one now, so where it hangs has to be said,
// and the place has to come out right on an arm whose flange is not at
// its last joint.
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "golden.hpp"
#include "tat/robot_model.hpp"

namespace {

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}
const std::string kInertia =
    repoFile("config/kuka_iiwa_pybullet_inertia.yaml");

std::string kukaUrdf() {
  std::ifstream file(repoFile("models/kuka_iiwa/model.urdf"));
  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

tat::Limits kuka() {
  return tat::Limits::fromYaml(repoFile("config/kuka_iiwa_limits.yaml"));
}

/// The arm with more links on it.
std::string kukaWith(const std::string &extra) {
  std::string urdf = kukaUrdf();
  urdf.insert(urdf.rfind("</robot>"), extra);
  return urdf;
}

/// A massless flange, away from link 7's joint and turned against it.
const std::string kFlange =
    "<link name=\"flange\"/>\n"
    "<joint name=\"flange_joint\" type=\"fixed\">\n"
    "  <parent link=\"lbr_iiwa_link_7\"/><child link=\"flange\"/>\n"
    "  <origin xyz=\"0.02 -0.01 0.045\" rpy=\"0.3 -0.7 1.1\"/>\n"
    "</joint>\n";

/// The largest torque difference over states spread through the arm's
/// range, moving.
double worstDifference(const tat::RobotModel &one, const tat::RobotModel &two) {
  std::srand(3);
  double worst = 0.0;
  for (int state = 0; state < 200; ++state) {
    const Eigen::VectorXd q = 2.0 * Eigen::VectorXd::Random(7);
    const Eigen::VectorXd v = 2.0 * Eigen::VectorXd::Random(7);
    const Eigen::VectorXd a = 20.0 * Eigen::VectorXd::Random(7);
    worst = std::max(worst, (one.inverseDynamics(q, v, a) -
                             two.inverseDynamics(q, v, a))
                                .cwiseAbs()
                                .maxCoeff());
  }
  return worst;
}

}  // namespace

TEST(Payload, HangsOnALinkTheArmHas) {
  EXPECT_THROW(tat::RobotModel::fromXml(kukaUrdf(), kuka(), {2.0, ""}),
               std::invalid_argument);
  for (const double mass : {0.0, 2.0})
    for (const std::string link : {"tool0", "lbr_iiwa_joint_7"})
      EXPECT_ANY_THROW(
          tat::RobotModel::fromXml(kukaUrdf(), kuka(), {mass, link}))
          << link;
  // The base does not move, so a load on it loads no joint.
  for (const std::string &inertia : {std::string(), kInertia})
    EXPECT_ANY_THROW(tat::RobotModel::fromXml(
        kukaUrdf(), kuka(), {2.0, "lbr_iiwa_link_0"}, inertia))
        << "with inertia file '" << inertia << "'";
}

/// The same 7 kg in the same place, named from two links.
TEST(Payload, IsPlacedInTheFrameOfItsLink) {
  const std::string urdf = kukaWith(kFlange);
  // The flange's rotation and position in link 7, from its rpy and xyz.
  const Eigen::Matrix3d turned =
      (Eigen::AngleAxisd(1.1, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(-0.7, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()))
          .toRotationMatrix();
  const Eigen::Vector3d there(0.02, -0.01, 0.045), load(0.03, 0.02, 0.1);
  for (const std::string &inertia : {std::string(), kInertia}) {
    const auto by_flange = tat::RobotModel::fromXml(
        urdf, kuka(), {7.0, "flange", load}, inertia);
    const auto by_link = tat::RobotModel::fromXml(
        urdf, kuka(), {7.0, "lbr_iiwa_link_7", there + turned * load},
        inertia);
    const auto unplaced = tat::RobotModel::fromXml(
        urdf, kuka(), {7.0, "lbr_iiwa_link_7", load}, inertia);
    EXPECT_LT(worstDifference(by_flange, by_link), 1e-3)
        << "with inertia file '" << inertia << "'";
    EXPECT_GT(worstDifference(by_flange, unplaced), 1.0)
        << "the flange is where the link is: this shows nothing";
  }
}
