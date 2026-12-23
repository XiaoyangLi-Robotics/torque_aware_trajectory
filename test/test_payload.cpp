// What the arm carries, and what it hangs on.
//
// The payload used to hang on a link whose name was written into the
// library. Any arm can carry one now, so where it hangs has to be said,
// and the place has to come out right on an arm whose flange is not at
// its last joint.
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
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

/// The torques over states spread through the arm's range, moving or held
/// still. One column per state.
Eigen::MatrixXd torques(const tat::RobotModel &arm, bool moving = true) {
  std::srand(3);
  Eigen::MatrixXd torque(7, 200);
  for (int state = 0; state < torque.cols(); ++state) {
    const Eigen::VectorXd q = 2.0 * Eigen::VectorXd::Random(7);
    const Eigen::VectorXd v = 2.0 * Eigen::VectorXd::Random(7);
    const Eigen::VectorXd a = 20.0 * Eigen::VectorXd::Random(7);
    const double on = moving ? 1.0 : 0.0;
    torque.col(state) = arm.inverseDynamics(q, on * v, on * a);
  }
  return torque;
}

/// The largest torque difference over those states.
double worstDifference(const tat::RobotModel &one, const tat::RobotModel &two) {
  return (torques(one) - torques(two)).cwiseAbs().maxCoeff();
}

/// A massless link fixed to link 7, away from it and turned.
const std::string kMount =
    "<joint name=\"tool_joint\" type=\"fixed\">\n"
    "  <parent link=\"lbr_iiwa_link_7\"/><child link=\"tool\"/>\n"
    "  <origin xyz=\"0.01 0.02 0.045\" rpy=\"0.2 0.3 -0.4\"/>\n"
    "</joint>\n";
const std::string kEmptyTool = "<link name=\"tool\"/>\n" + kMount;
/// The same link as a 5 kg tool, with an inertia of its own.
const std::string kTool =
    "<link name=\"tool\"><inertial>\n"
    "  <origin xyz=\"0.03 -0.02 0.12\" rpy=\"0 0 0\"/><mass value=\"5\"/>\n"
    "  <inertia ixx=\"0.05\" ixy=\"0.004\" ixz=\"-0.003\" iyy=\"0.06\"\n"
    "           iyz=\"0.002\" izz=\"0.03\"/>\n"
    "</inertial></link>\n" + kMount;
/// And as something the arm carries there.
tat::Payload toolAsPayload(double mass) {
  tat::Payload payload{mass, "tool", {0.03, -0.02, 0.12}};
  payload.inertia_per_kg << 0.05, 0.004, -0.003,  //
      0.004, 0.06, 0.002,                         //
      -0.003, 0.002, 0.03;
  payload.inertia_per_kg /= 5.0;
  return payload;
}

/// The payload the prototype's way, and this library's until it took any
/// mass: one more link in the URDF text, for the URDF parser to add up.
/// Written with 17 digits, so that every number is read back as it was.
std::string withPayloadLink(const std::string &urdf,
                            const tat::Payload &payload) {
  std::ostringstream link;
  link.precision(17);
  link << "<joint name=\"payload_joint\" type=\"fixed\">\n"
       << "  <parent link=\"" << payload.link << "\"/>\n"
       << "  <child link=\"payload_link\"/>\n"
       << "  <origin xyz=\"" << payload.center_of_mass.x() << " "
       << payload.center_of_mass.y() << " " << payload.center_of_mass.z()
       << "\" rpy=\"0 0 0\"/>\n"
       << "</joint>\n"
       << "<link name=\"payload_link\"><inertial>\n"
       << "  <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n"
       << "  <mass value=\"" << payload.mass_kg << "\"/>\n"
       << "  <inertia ixx=\"1e-7\" ixy=\"0\" ixz=\"0\" iyy=\"1e-7\" "
          "iyz=\"0\" izz=\"1e-7\"/>\n"
       << "</inertial></link>\n";
  std::string with = urdf;
  with.insert(with.rfind("</robot>"), link.str());
  return with;
}

/// The arm's own inertia file with something changed in it.
class InertiaFile {
 public:
  explicit InertiaFile(const std::string &text)
      : path_(testing::TempDir() + "tat_payload_inertia.yaml") {
    std::ofstream(path_) << text;
  }
  ~InertiaFile() { std::remove(path_.c_str()); }
  const std::string &path() const { return path_; }

 private:
  std::string path_;
};

std::string kukaInertia() {
  std::ifstream file(kInertia);
  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

std::string entry(const std::string &link, double mass) {
  return "  - link_name: " + link + "\n    mass_kg: " + std::to_string(mass) +
         "\n    local_inertia_diagonal: [0.01, 0.02, 0.03]\n"
         "    local_inertial_position: [0.0, 0.0, 0.1]\n"
         "    local_inertial_orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n";
}

std::string refusal(const std::string &urdf, const std::string &inertia) {
  try {
    tat::RobotModel::fromXml(urdf, kuka(), {}, inertia);
  } catch (const std::exception &error) {
    return error.what();
  }
  return {};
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

/// Torque is linear in the mass of the load, whatever the mass is.
TEST(Payload, CanBeAnyMass) {
  for (const std::string &inertia : {std::string(), kInertia}) {
    const auto held = [&inertia](double mass, bool moving) {
      return torques(tat::RobotModel::fromXml(
                         kukaUrdf(), kuka(), tat_test::kukaPayload(mass),
                         inertia),
                     moving);
    };
    for (const bool moving : {false, true}) {
      const Eigen::MatrixXd empty = held(0.0, moving);
      const Eigen::MatrixXd per_kg = held(1.0, moving) - empty;
      ASSERT_GT(per_kg.cwiseAbs().maxCoeff(), 5.0);
      for (const double mass : {1e-3, 0.5, 3.0, 7.1234567, 14.0}) {
        const double off = (held(mass, moving) - empty - mass * per_kg)
                               .cwiseAbs()
                               .maxCoeff();
        // Moving, the point mass has a tensor of its own, 1e-7 to 1e-5.
        EXPECT_LT(off, moving ? 1e-3 : 1e-10)
            << mass << " kg with inertia file '" << inertia << "'";
      }
    }
  }
}

/// The library adds the payload's inertia to its link's itself. The URDF
/// parser doing it from text is an independent way to the same torque.
TEST(Payload, IsWhatTheUrdfParserMakesOfTheSameLink) {
  for (const double mass : {0.0, 2.0, 3.137, 7.0}) {
    const tat::Payload payload = tat_test::kukaPayload(mass);
    const auto added = tat::RobotModel::fromXml(kukaUrdf(), kuka(), payload);
    // An empty arm is the URDF untouched, in both.
    const auto parsed = tat::RobotModel::fromXml(
        mass > 0.0 ? withPayloadLink(kukaUrdf(), payload) : kukaUrdf(),
        kuka());
    const double worst = worstDifference(added, parsed);
    std::cout << "  " << mass << " kg: largest difference " << worst
              << " Nm\n";
    EXPECT_LE(worst, 1e-10) << mass << " kg";
  }
}

/// A tool described in the URDF and the same tool carried as a payload
/// are the same thing. With an inertia file that says nothing about the
/// tool, its 5 kg used to vanish.
TEST(Payload, IsTheSameAsAToolInTheUrdfWithAndWithoutAnInertiaFile) {
  for (const std::string &inertia : {std::string(), kInertia}) {
    const auto bare =
        tat::RobotModel::fromXml(kukaWith(kEmptyTool), kuka(), {}, inertia);
    const auto fixed =
        tat::RobotModel::fromXml(kukaWith(kTool), kuka(), {}, inertia);
    const auto carried = tat::RobotModel::fromXml(
        kukaWith(kEmptyTool), kuka(), toolAsPayload(5.0), inertia);
    EXPECT_GT(worstDifference(fixed, bare), 20.0)
        << "the tool does not count with inertia file '" << inertia << "'";
    EXPECT_LT(worstDifference(fixed, carried), 1e-9)
        << "with inertia file '" << inertia << "'";
    // Both at once: a tool holding something.
    const auto holding = tat::RobotModel::fromXml(
        kukaWith(kTool), kuka(), toolAsPayload(3.0), inertia);
    const auto together = tat::RobotModel::fromXml(
        kukaWith(kEmptyTool), kuka(), toolAsPayload(8.0), inertia);
    EXPECT_LT(worstDifference(holding, together), 1e-9)
        << "with inertia file '" << inertia << "'";
  }
}

TEST(Payload, InertiaIsRefusedWhenNoBodyHasIt) {
  tat::Payload payload = toolAsPayload(5.0);
  const auto refused = [&payload] {
    for (const std::string &inertia : {std::string(), kInertia})
      for (const double mass : {0.0, 5.0}) {
        payload.mass_kg = mass;
        EXPECT_ANY_THROW(tat::RobotModel::fromXml(kukaWith(kEmptyTool), kuka(),
                                                  payload, inertia))
            << payload.inertia_per_kg;
      }
  };
  payload.inertia_per_kg = Eigen::Vector3d(0.01, 0.01, -0.01).asDiagonal();
  refused();
  // More about one axis than about the other two together.
  payload.inertia_per_kg = Eigen::Vector3d(0.01, 0.01, 0.05).asDiagonal();
  refused();
  payload.inertia_per_kg = Eigen::Vector3d(0.01, 0.01, 0.01).asDiagonal();
  payload.inertia_per_kg(0, 1) = 0.001;  // and not (1, 0)
  refused();
  payload.inertia_per_kg(1, 0) = 0.001;
  payload.mass_kg = 5.0;
  EXPECT_NO_THROW(tat::RobotModel::fromXml(kukaWith(kEmptyTool), kuka(),
                                           payload, kInertia));
  payload.inertia_per_kg(2, 2) = std::nan("");
  refused();
}

/// The file replaces what the URDF says of the links it names. A tool it
/// names is one of them.
TEST(InertiaFile, CanDescribeTheToolToo) {
  const InertiaFile file(kukaInertia() + entry("tool", 5.0));
  tat::Payload payload{5.0, "tool", {0.0, 0.0, 0.1}};
  payload.inertia_per_kg = Eigen::Vector3d(0.01, 0.02, 0.03).asDiagonal();
  payload.inertia_per_kg /= 5.0;
  EXPECT_LT(worstDifference(
                tat::RobotModel::fromXml(kukaWith(kTool), kuka(), {},
                                         file.path()),
                tat::RobotModel::fromXml(kukaWith(kEmptyTool), kuka(), payload,
                                         kInertia)),
            1e-9);
}

TEST(InertiaFile, HasToBeThisArms) {
  const std::string whole = kukaInertia();
  {
    const InertiaFile file(whole + entry("gripper", 1.0));
    EXPECT_NE(refusal(kukaUrdf(), file.path()).find("gripper"),
              std::string::npos)
        << "a link the arm does not have";
  }
  {
    const InertiaFile file(whole + entry("lbr_iiwa_link_7", 1.0));
    EXPECT_NE(refusal(kukaUrdf(), file.path()).find("lbr_iiwa_link_7"),
              std::string::npos)
        << "a link given twice";
  }
  {
    const auto at = whole.rfind("  - link_name: lbr_iiwa_link_7");
    ASSERT_NE(at, std::string::npos);
    const InertiaFile file(whole.substr(0, at));
    EXPECT_NE(refusal(kukaUrdf(), file.path()).find("lbr_iiwa_link_7"),
              std::string::npos)
        << "a link left out";
    const InertiaFile lighter(whole.substr(0, at) +
                              entry("lbr_iiwa_link_7", -0.3));
    EXPECT_NE(refusal(kukaUrdf(), lighter.path()).find("lbr_iiwa_link_7"),
              std::string::npos)
        << "a negative mass";
  }
  // The layout with one list per payload, from before any payload worked.
  const InertiaFile old("pybullet_link_dynamics:\n  - payload_kg: 0.0\n"
                        "    links: []\n");
  EXPECT_NE(refusal(kukaUrdf(), old.path()).find("link_inertias"),
            std::string::npos);
}

/// A URDF made for display has no inertias. The parser takes that for no
/// mass, and an arm that weighs nothing passes anything.
TEST(UrdfInertia, HasToBeThereToBeUsed) {
  std::string urdf = kukaUrdf();
  const auto link = urdf.find("<link name=\"lbr_iiwa_link_3\"");
  const auto from = urdf.find("<inertial>", link);
  const std::string end = "</inertial>";
  const auto to = urdf.find(end, from) + end.size();
  ASSERT_LT(from, urdf.find("</link>", link));
  const std::string without = urdf.substr(0, from) + urdf.substr(to);
  EXPECT_NE(refusal(without, "").find("lbr_iiwa_joint_3"), std::string::npos);
  EXPECT_EQ(refusal(without, kInertia), "") << "the file has it";

  const auto mass = urdf.find("<mass value=\"", link) + 13;
  urdf.insert(mass, "-");
  EXPECT_NE(refusal(urdf, "").find("lbr_iiwa_link_3"), std::string::npos)
      << "a negative mass";
}
