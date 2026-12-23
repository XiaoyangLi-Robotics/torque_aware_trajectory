// The limits belong to named joints, and a model only takes limits that
// name exactly its own.
//
// Seven numbers in a row fit any seven-axis arm. Matched by position,
// KUKA's limits certified an arm that was not a KUKA, and a list in the
// wrong order held each axis to another one's limit, with no error
// either time. These tests are the ways that must not come back.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "tat/robot_model.hpp"

namespace {

std::string repoFile(const std::string &relative) {
  return std::string(TAT_REPO_DIR) + "/" + relative;
}

std::string read(const std::string &path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open " + path);
  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

std::string replaced(std::string text, const std::string &from,
                     const std::string &to) {
  for (auto at = text.find(from); at != std::string::npos;
       at = text.find(from, at + to.size()))
    text.replace(at, from.size(), to);
  return text;
}

std::string kukaUrdf() { return read(repoFile("models/kuka_iiwa/model.urdf")); }

/// The same arm under other joint names: as far as names go, a robot
/// nobody has given limits for.
std::string otherArm() {
  return replaced(kukaUrdf(), "lbr_iiwa_joint_", "other_arm_joint_");
}

std::string kukaLimits() { return repoFile("config/kuka_iiwa_limits.yaml"); }

/// What the exception said, or nothing if there was none.
template <typename Call>
std::string refusal(Call call) {
  try {
    call();
  } catch (const std::exception &error) {
    return error.what();
  }
  return {};
}

/// Written to a file of its own, and removed again.
class TemporaryFile {
 public:
  explicit TemporaryFile(const std::string &text)
      : path_(testing::TempDir() + "tat_limits_" +
              testing::UnitTest::GetInstance()->current_test_info()->name() +
              ".yaml") {
    std::ofstream(path_) << text;
  }
  ~TemporaryFile() { std::remove(path_.c_str()); }
  const std::string &path() const { return path_; }

 private:
  std::string path_;
};

}  // namespace

TEST(Limits, OfOneArmAreRefusedByAnother) {
  const std::string why = refusal([] {
    tat::RobotModel::fromXml(otherArm(), tat::Limits::fromYaml(kukaLimits()));
  });
  EXPECT_NE(why.find("other_arm_joint_1"), std::string::npos)
      << "an arm nobody gave limits for was accepted, or refused without "
         "naming the joint: '" << why << "'";
}

/// The file format before limits were named: real numbers, and nothing
/// to say whose they are.
TEST(Limits, WithoutJointNamesAreRefused) {
  const TemporaryFile file(
      "robot:\n"
      "  real_velocity_limits_rad_s: [1.7, 1.7, 1.7, 2.2, 2.4, 3.1, 3.1]\n"
      "  published_maximum_joint_torque_nm: [176, 176, 110, 110, 110, 40, 40]\n"
      "  dry_friction_coefficients: [0, 0, 0, 0, 0, 0, 0]\n");
  const std::string why =
      refusal([&file] { tat::Limits::fromYaml(file.path()); });
  EXPECT_NE(why.find("name"), std::string::npos)
      << "limits that name no joints were accepted: '" << why << "'";
}

namespace {

struct Entry {
  std::string name;
  double velocity, torque, friction;
};

/// The KUKA limits as entries, to be spoiled one way at a time.
std::vector<Entry> kukaEntries() {
  const tat::Limits limits = tat::Limits::fromYaml(kukaLimits());
  std::vector<Entry> entries;
  for (std::size_t k = 0; k < limits.joint_names.size(); ++k)
    entries.push_back({limits.joint_names[k],
                       limits.velocity(static_cast<int>(k)),
                       limits.torque(static_cast<int>(k)), 0.0});
  return entries;
}

tat::Limits limitsFrom(const std::vector<Entry> &entries) {
  std::vector<std::string> names;
  const int count = static_cast<int>(entries.size());
  Eigen::VectorXd velocity(count), torque(count), friction(count);
  for (int k = 0; k < count; ++k) {
    names.push_back(entries[k].name);
    velocity(k) = entries[k].velocity;
    torque(k) = entries[k].torque;
    friction(k) = entries[k].friction;
  }
  return tat::Limits::checked(names, velocity, torque, "this test", friction);
}

std::string refusalOf(const std::vector<Entry> &entries) {
  return refusal([&entries] {
    tat::RobotModel::fromXml(kukaUrdf(), limitsFrom(entries));
  });
}

}  // namespace

/// The order in the file is nobody's business but the file's.
TEST(Limits, FollowTheirJointWhateverTheOrder) {
  std::vector<Entry> entries = kukaEntries();
  for (std::size_t k = 0; k < entries.size(); ++k)
    entries[k].friction = 0.1 * static_cast<double>(k + 1);
  const auto expected =
      tat::RobotModel::fromXml(kukaUrdf(), limitsFrom(entries));
  std::reverse(entries.begin(), entries.end());
  const auto got = tat::RobotModel::fromXml(kukaUrdf(), limitsFrom(entries));
  EXPECT_EQ(got.limits().joint_names, got.jointNames());
  EXPECT_EQ(got.limits().torque, expected.limits().torque);
  EXPECT_EQ(got.limits().velocity, expected.limits().velocity);
  EXPECT_EQ(got.limits().dry_friction, expected.limits().dry_friction);
  EXPECT_DOUBLE_EQ(got.limits().torque(0), 176.0);
  EXPECT_DOUBLE_EQ(got.limits().torque(6), 40.0);
}

TEST(Limits, MissingOneJointAreRefusedByName) {
  std::vector<Entry> entries = kukaEntries();
  entries.erase(entries.begin() + 3);
  const std::string why = refusalOf(entries);
  EXPECT_NE(why.find("without limits: lbr_iiwa_joint_4."), std::string::npos)
      << why;
}

TEST(Limits, ForOneJointTooManyAreRefusedByName) {
  std::vector<Entry> entries = kukaEntries();
  entries.push_back({"gripper_joint", 1.0, 10.0, 0.0});
  const std::string why = refusalOf(entries);
  EXPECT_NE(why.find("does not have: gripper_joint."), std::string::npos)
      << why;
}

TEST(Limits, NamingAJointTwiceAreRefused) {
  std::vector<Entry> entries = kukaEntries();
  entries.push_back(entries.front());
  entries.back().torque = 1000.0;
  EXPECT_NE(refusalOf(entries).find("more than once"), std::string::npos);
}

TEST(Limits, WithoutASourceAreRefused) {
  const tat::Limits kuka = tat::Limits::fromYaml(kukaLimits());
  EXPECT_THROW(
      tat::Limits::checked(kuka.joint_names, kuka.velocity, kuka.torque, ""),
      std::runtime_error);
}

/// Leaving a number out is a mistake to report, not a zero to assume.
TEST(Limits, LeavingANumberOutAreRefused) {
  const std::string whole =
      "robot:\n  source: this test\n  joints:\n    - {name: a, "
      "velocity_limit_rad_s: 1, torque_limit_nm: 2, dry_friction_nm: 0}\n";
  {
    const TemporaryFile file(whole);
    EXPECT_EQ(refusal([&file] { tat::Limits::fromYaml(file.path()); }), "");
  }
  for (const std::string part :
       {"name: a, ", "velocity_limit_rad_s: 1, ", "torque_limit_nm: 2, ",
        ", dry_friction_nm: 0", "  source: this test\n"}) {
    const TemporaryFile file(replaced(whole, part, ""));
    EXPECT_NE(refusal([&file] { tat::Limits::fromYaml(file.path()); }), "")
        << "accepted without '" << part << "'";
  }
}

/// 300 Nm everywhere is the bundled URDF's placeholder. One joint at
/// 300 Nm is a joint that has 300 Nm.
TEST(Limits, OfExactly300AreRefusedOnlyWhenEveryJointHasThem) {
  std::vector<Entry> entries = kukaEntries();
  entries[1].torque = 300.0;
  EXPECT_EQ(refusalOf(entries), "");
  for (Entry &entry : entries) entry.torque = 300.0;
  EXPECT_NE(refusalOf(entries).find("placeholder"), std::string::npos);
}

/// A name stands for one angle and one torque, so a joint without that
/// has no place in this check.
TEST(Limits, AreOnlyForRevoluteJoints) {
  const std::string revolute = "name=\"lbr_iiwa_joint_7\" type=\"revolute\"";
  ASSERT_NE(kukaUrdf().find(revolute), std::string::npos);
  for (const std::string kind : {"continuous", "prismatic"}) {
    const std::string urdf = replaced(
        kukaUrdf(), revolute,
        "name=\"lbr_iiwa_joint_7\" type=\"" + kind + "\"");
    const std::string why = refusal([&urdf] {
      tat::RobotModel::fromXml(urdf, tat::Limits::fromYaml(kukaLimits()));
    });
    EXPECT_NE(why.find("'lbr_iiwa_joint_7' is not a revolute"),
              std::string::npos)
        << kind << ": " << why;
  }
}
