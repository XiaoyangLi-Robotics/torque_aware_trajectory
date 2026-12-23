#include "tat/robot_model.hpp"

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/frame.hpp>
#include <pinocchio/spatial/inertia.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <yaml-cpp/yaml.h>

#include <Eigen/Eigenvalues>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace tat {
namespace {

/// One of a joint's numbers. A missing one is refused rather than
/// defaulted: every default here would be a number nobody published.
double readLimit(const YAML::Node &joint, const std::string &name,
                 const std::string &key) {
  if (!joint[key])
    throw std::runtime_error("the limits of joint '" + name + "' have no " +
                             key);
  try {
    return joint[key].as<double>();
  } catch (const YAML::Exception &) {
    throw std::runtime_error("the " + key + " of joint '" + name +
                             "' is not a number");
  }
}

std::string listed(const std::vector<std::string> &names) {
  std::string text;
  for (const auto &name : names) text += (text.empty() ? "" : ", ") + name;
  return text;
}

std::string readFile(const std::string &path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open " + path);
  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

/// Refuse a URDF with an <inertial> the URDF parser cannot read.
///
/// The parser does not refuse it. It prints an error, leaves the link's
/// mass at zero and carries on, so by the time there is a model there is
/// nothing in it to notice: a link of 3 kg with its mass written as
/// "nan" is an arm that is 3 kg lighter.
void requireReadableInertias(const std::string &urdf) {
  boost::property_tree::ptree document;
  std::istringstream text(urdf);
  try {
    boost::property_tree::read_xml(text, document);
  } catch (const boost::property_tree::xml_parser_error &error) {
    throw std::runtime_error(std::string("the URDF is not readable XML: ") +
                             error.what());
  }
  const auto robot = document.get_child_optional("robot");
  if (!robot) throw std::runtime_error("the URDF has no <robot>");
  for (const auto &[tag, link] : *robot) {
    if (tag != "link") continue;
    const auto inertial = link.get_child_optional("inertial");
    if (!inertial) continue;
    const auto require = [&link = link, &inertial](const std::string &where,
                                                   int count, bool optional) {
      const auto written = inertial->get_optional<std::string>(where);
      if (!written && optional) return;
      std::istringstream numbers(written ? *written : std::string());
      numbers.imbue(std::locale::classic());
      double value = 0.0;
      int read = 0;
      while (numbers >> value && std::isfinite(value)) ++read;
      if (read != count || !numbers.eof())
        throw std::runtime_error(
            "link '" + link.get<std::string>("<xmlattr>.name", "") +
            "' has an <inertial> that cannot be read: '" +
            (written ? *written : std::string()) + "' where " +
            std::to_string(count) + " finite number(s) belong");
    };
    require("mass.<xmlattr>.value", 1, false);
    if (inertial->get<double>("mass.<xmlattr>.value") < 0.0)
      throw std::runtime_error("link '" +
                               link.get<std::string>("<xmlattr>.name", "") +
                               "' has a negative mass");
    for (const char *element : {"ixx", "ixy", "ixz", "iyy", "iyz", "izz"})
      require(std::string("inertia.<xmlattr>.") + element, 1, false);
    require("origin.<xmlattr>.xyz", 3, true);
    require("origin.<xmlattr>.rpy", 3, true);
  }
}

/// The URDF without the <inertial> of the links something else describes,
/// so that what the parser adds up for a joint is the rest: whatever is
/// fixed to that link and is not described there.
std::string withoutInertials(const std::string &urdf,
                             const std::vector<LinkInertia> &described) {
  boost::property_tree::ptree document;
  std::istringstream text(urdf);
  boost::property_tree::read_xml(text, document);
  for (auto &[tag, link] : document.get_child("robot")) {
    if (tag != "link") continue;
    const auto name = link.get<std::string>("<xmlattr>.name", "");
    if (std::any_of(described.begin(), described.end(),
                    [&name](const LinkInertia &one) {
                      return one.link_name == name;
                    }))
      link.erase("inertial");
  }
  std::ostringstream rest;
  boost::property_tree::write_xml(rest, document);
  return rest.str();
}

/// A payload's inertia in its link's frame. A point mass still gets a
/// tensor, a negligible one, because the prototype's did: 1e-7 on each
/// axis in its URDF, and in PyBullet, whose numbers an inertia file goes
/// with, that of the 2 mm cube it takes a body without a shape for.
pinocchio::Inertia payloadInertia(const Payload &payload, bool as_pybullet) {
  Eigen::Matrix3d tensor = payload.mass_kg * payload.inertia_per_kg;
  if (payload.inertia_per_kg.isZero(0.0)) {
    constexpr double kSide = 0.002;
    tensor.diagonal().setConstant(
        as_pybullet ? payload.mass_kg / 12.0 * (kSide * kSide + kSide * kSide)
                    : 1e-7);
  }
  return pinocchio::Inertia(payload.mass_kg, payload.center_of_mass, tensor);
}

/// Refuse an inertia no body has: one that is not symmetric, or with a
/// principal moment that is negative or larger than the other two
/// together. A slip in one of its numbers usually shows here.
void requirePossibleInertia(const Eigen::Matrix3d &inertia) {
  bool possible = inertia.allFinite() && inertia == inertia.transpose();
  if (possible) {
    const Eigen::Vector3d moments =
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(inertia).eigenvalues();
    const double slack = 1e-9 * std::abs(moments(2));
    possible = moments(0) >= -slack &&
               moments(0) + moments(1) >= moments(2) - slack;
  }
  if (!possible)
    throw std::invalid_argument(
        "no body has the payload's inertia: it has to be symmetric and "
        "finite, with no principal moment negative or larger than the other "
        "two together");
}

}  // namespace

InertiaOverride InertiaOverride::fromYaml(const std::string &path) {
  const YAML::Node entries = YAML::LoadFile(path)["link_inertias"];
  if (!entries || !entries.IsSequence() || entries.size() == 0)
    throw std::runtime_error(
        path + " has no link_inertias: list. The layout with a list for each "
        "payload is no longer read: a payload is described on its own");
  InertiaOverride override;
  for (const auto &entry : entries) {
    LinkInertia link;
    link.link_name = entry["link_name"].as<std::string>();
    link.mass = entry["mass_kg"].as<double>();
    const auto diagonal =
        entry["local_inertia_diagonal"].as<std::vector<double>>();
    const auto position =
        entry["local_inertial_position"].as<std::vector<double>>();
    const auto orientation =
        entry["local_inertial_orientation_xyzw"].as<std::vector<double>>();
    const std::string where = path + ": link '" + link.link_name + "' ";
    if (diagonal.size() != 3 || position.size() != 3 ||
        orientation.size() != 4)
      throw std::runtime_error(where + "has a list of the wrong length");
    link.inertia_diagonal << diagonal[0], diagonal[1], diagonal[2];
    link.inertial_position << position[0], position[1], position[2];
    link.inertial_orientation_xyzw << orientation[0], orientation[1],
        orientation[2], orientation[3];
    if (!std::isfinite(link.mass) || !link.inertia_diagonal.allFinite() ||
        !link.inertial_position.allFinite() ||
        !link.inertial_orientation_xyzw.allFinite())
      throw std::runtime_error(where + "has a number that is not finite");
    if (link.mass < 0.0 || link.inertia_diagonal.minCoeff() < 0.0)
      throw std::runtime_error(where + "has a negative mass or moment");
    if (std::abs(link.inertial_orientation_xyzw.norm() - 1.0) > 1e-6)
      throw std::runtime_error(where + "has an orientation that is not a "
                                       "unit quaternion");
    for (const auto &other : override.links)
      if (other.link_name == link.link_name)
        throw std::runtime_error(where + "is there twice");
    override.links.push_back(link);
  }
  return override;
}

Limits Limits::checked(const std::vector<std::string> &joint_names,
                       const Eigen::VectorXd &velocity,
                       const Eigen::VectorXd &torque,
                       const std::string &source,
                       const Eigen::VectorXd &dry_friction) {
  if (joint_names.empty())
    throw std::runtime_error(
        "the limits name no joints; without names there is no telling which "
        "robot, or which axis, each number belongs to");
  const auto joints = static_cast<Eigen::Index>(joint_names.size());
  if (velocity.size() != joints || torque.size() != joints)
    throw std::runtime_error(
        "one velocity limit and one torque limit per named joint are "
        "required: " + std::to_string(joints) + " names, " +
        std::to_string(velocity.size()) + " velocity limits, " +
        std::to_string(torque.size()) + " torque limits");
  if (source.empty())
    throw std::runtime_error(
        "the limits do not say where they come from; give a source");
  Limits limits;
  limits.joint_names = joint_names;
  limits.source = source;
  limits.velocity = velocity;
  limits.torque = torque;
  limits.dry_friction = dry_friction.size() == 0
                            ? Eigen::VectorXd::Zero(torque.size()).eval()
                            : dry_friction;
  if (limits.dry_friction.size() != torque.size())
    throw std::runtime_error("dry friction must have one value per joint, or "
                             "none at all");
  for (std::size_t joint = 0; joint < joint_names.size(); ++joint) {
    const std::string &name = joint_names[joint];
    if (name.empty())
      throw std::runtime_error("a joint in the limits has an empty name");
    if (std::count(joint_names.begin(), joint_names.end(), name) > 1)
      throw std::runtime_error("the limits name joint '" + name +
                               "' more than once");
    const auto axis = static_cast<Eigen::Index>(joint);
    // First, because NaN is neither positive nor not: a torque compared
    // with it is never over the limit.
    if (!std::isfinite(limits.torque(axis)) ||
        !std::isfinite(limits.velocity(axis)) ||
        !std::isfinite(limits.dry_friction(axis)))
      throw std::runtime_error("the limits of joint '" + name +
                               "' must be finite numbers");
    if (limits.torque(axis) <= 0.0 || limits.velocity(axis) <= 0.0)
      throw std::runtime_error("the limits of joint '" + name +
                               "' must be positive");
  }
  if ((limits.torque.array() == RobotModel::kUrdfPlaceholderTorque).all())
    throw std::runtime_error(
        "every joint has a torque limit of 300 Nm, which is the placeholder "
        "in the URDF this library ships with, not a published figure");
  return limits;
}

Limits Limits::forJoints(const std::vector<std::string> &joints) const {
  std::vector<std::string> missing, extra;
  for (const auto &joint : joints)
    if (std::find(joint_names.begin(), joint_names.end(), joint) ==
        joint_names.end())
      missing.push_back(joint);
  for (const auto &joint : joint_names)
    if (std::find(joints.begin(), joints.end(), joint) == joints.end())
      extra.push_back(joint);
  if (!missing.empty() || !extra.empty())
    throw std::runtime_error(
        "the limits are not this robot's (they are from: " + source + ")." +
        (missing.empty() ? "" : " The robot's joints without limits: " +
                                    listed(missing) + ".") +
        (extra.empty() ? "" : " Limits for joints the robot does not have: " +
                                  listed(extra) + ".") +
        " Limits are matched by joint name and there is no fallback");
  Limits ordered;
  ordered.joint_names = joints;
  ordered.source = source;
  const auto size = static_cast<Eigen::Index>(joints.size());
  ordered.velocity.resize(size);
  ordered.torque.resize(size);
  ordered.dry_friction.resize(size);
  for (Eigen::Index axis = 0; axis < size; ++axis) {
    const auto from = std::distance(
        joint_names.begin(),
        std::find(joint_names.begin(), joint_names.end(),
                  joints[static_cast<std::size_t>(axis)]));
    ordered.velocity(axis) = velocity(from);
    ordered.torque(axis) = torque(from);
    ordered.dry_friction(axis) = dry_friction(from);
  }
  return ordered;
}

Limits Limits::fromYaml(const std::string &path) {
  const YAML::Node document = YAML::LoadFile(path);
  const YAML::Node robot = document["robot"];
  if (!robot) throw std::runtime_error(path + " has no 'robot' entry");
  const YAML::Node joints = robot["joints"];
  if (!joints || !joints.IsSequence())
    throw std::runtime_error(
        path + " has no robot: joints: list, so its limits name no joints. "
        "Lists of bare numbers are no longer read, because they fit any arm "
        "with as many axes; give each joint an entry with name, "
        "torque_limit_nm, velocity_limit_rad_s and dry_friction_nm, as "
        "config/kuka_iiwa_limits.yaml does");
  std::vector<std::string> names;
  const auto count = static_cast<Eigen::Index>(joints.size());
  Eigen::VectorXd velocity(count), torque(count), dry_friction(count);
  for (Eigen::Index axis = 0; axis < count; ++axis) {
    const YAML::Node joint = joints[static_cast<std::size_t>(axis)];
    if (!joint.IsMap() || !joint["name"])
      throw std::runtime_error(path + ": entry " + std::to_string(axis + 1) +
                               " of robot: joints: has no name");
    const auto name = joint["name"].as<std::string>();
    names.push_back(name);
    velocity(axis) = readLimit(joint, name, "velocity_limit_rad_s");
    torque(axis) = readLimit(joint, name, "torque_limit_nm");
    dry_friction(axis) = readLimit(joint, name, "dry_friction_nm");
  }
  const auto source =
      robot["source"] ? robot["source"].as<std::string>() : std::string();
  try {
    return Limits::checked(names, velocity, torque, source, dry_friction);
  } catch (const std::exception &error) {
    throw std::runtime_error(path + ": " + error.what());
  }
}

Limits Limits::fromYaml(const std::string &path, int dof) {
  Limits limits = fromYaml(path);
  if (limits.torque.size() != dof)
    throw std::runtime_error(path + " has limits for " +
                             std::to_string(limits.torque.size()) +
                             " joints, not " + std::to_string(dof));
  return limits;
}

RobotModel::RobotModel(const std::string &urdf_path, const Limits &limits,
                       const Payload &payload,
                       const std::string &inertia_override_path)
    : RobotModel(FromXml(), readFile(urdf_path), limits, payload,
                 inertia_override_path, urdf_path,
                 urdf_path.substr(0, urdf_path.find_last_of("/\\"))) {}

std::vector<std::string> RobotModel::jointNames() const {
  std::vector<std::string> names;
  // Joint 0 is the universe joint, which no configuration value
  // belongs to.
  for (std::size_t joint = 1; joint < model_->names.size(); ++joint)
    names.push_back(model_->names[joint]);
  return names;
}

RobotModel RobotModel::fromXml(const std::string &urdf_xml,
                               const Limits &limits, const Payload &payload,
                               const std::string &inertia_override_path,
                               const std::string &mesh_directory) {
  return RobotModel(FromXml(), urdf_xml, limits, payload,
                    inertia_override_path, std::string(), mesh_directory);
}

RobotModel::RobotModel(FromXml, const std::string &urdf,
                       const Limits &limits, const Payload &payload,
                       const std::string &inertia_override_path,
                       const std::string &urdf_path,
                       const std::string &mesh_directory)
    : model_(std::make_unique<pinocchio::Model>()),
      payload_(payload),
      urdf_path_(urdf_path),
      mesh_directory_(mesh_directory) {
  const double payload_mass_kg = payload.mass_kg;
  // NaN is not negative and not positive either: it would load the arm
  // with nothing.
  if (!std::isfinite(payload_mass_kg) || !payload.center_of_mass.allFinite())
    throw std::invalid_argument(
        "a payload's mass and position have to be finite numbers");
  if (payload_mass_kg < 0.0)
    throw std::invalid_argument("a payload cannot have negative mass");
  if (payload_mass_kg > 0.0 && payload.link.empty())
    throw std::invalid_argument(
        "a payload of " + std::to_string(payload_mass_kg) +
        " kg was asked for without naming the link it is fixed to");
  requirePossibleInertia(payload.inertia_per_kg);
  requireReadableInertias(urdf);
  const bool override_inertia = !inertia_override_path.empty();
  InertiaOverride override;
  if (override_inertia)
    override = InertiaOverride::fromYaml(inertia_override_path);
  pinocchio::urdf::buildModelFromXML(
      override_inertia ? withoutInertials(urdf, override.links) : urdf,
      *model_);
  // One angle, one speed and one torque per joint, which is what a name
  // in the limits stands for. Joint 0 is the universe.
  for (int joint = 1; joint < model_->njoints; ++joint) {
    const auto &kind = model_->joints[joint];
    if (kind.nq() != 1 || kind.nv() != 1 ||
        kind.shortname().rfind("JointModelR", 0) != 0)
      throw std::runtime_error(
          "joint '" + model_->names[joint] + "' is not a revolute joint with "
          "a range (" + kind.shortname() + "); only those are supported");
  }
  // By type as well as name, because a joint and a link can share one.
  if (!payload.link.empty() &&
      !model_->existFrame(payload.link, pinocchio::BODY))
    throw std::invalid_argument("the robot has no link '" + payload.link +
                                "' to fix a payload to");
  if (!payload.link.empty() &&
      model_->frames[model_->getFrameId(payload.link, pinocchio::BODY)]
              .parentJoint == 0)
    throw std::invalid_argument("the payload's link '" + payload.link +
                                "' does not move with any joint, so a load "
                                "on it would not count");
  limits_ = limits.forJoints(jointNames());
  // The limits the constraint will read are the ones given, never the
  // URDF's -- see Limits.
  for (int axis = 0; axis < model_->nv; ++axis) {
    model_->effortLimit(axis) = limits_.torque(axis);
    model_->velocityLimit(axis) = limits_.velocity(axis);
  }
  std::vector<std::string> undescribed;
  for (const auto &frame : model_->frames)
    if (override_inertia && frame.type == pinocchio::BODY &&
        model_->frames[frame.parentFrame].type == pinocchio::JOINT)
      undescribed.push_back(frame.name);  // the links the joints carry
  for (const auto &link : override.links) {
    if (!model_->existFrame(link.link_name, pinocchio::BODY))
      throw std::runtime_error(inertia_override_path +
                               " is not this robot's: it has no link '" +
                               link.link_name + "'");
    undescribed.erase(std::remove(undescribed.begin(), undescribed.end(),
                                  link.link_name),
                      undescribed.end());
    const auto &frame =
        model_->frames[model_->getFrameId(link.link_name, pinocchio::BODY)];
    if (frame.parentJoint == 0) continue;  // the fixed base has no dynamics
    Eigen::Matrix3d tensor = Eigen::Matrix3d::Zero();
    tensor.diagonal() = link.inertia_diagonal;
    const Eigen::Quaterniond rotation(link.inertial_orientation_xyzw(3),
                                      link.inertial_orientation_xyzw(0),
                                      link.inertial_orientation_xyzw(1),
                                      link.inertial_orientation_xyzw(2));
    const Eigen::Matrix3d in_link_frame = rotation.toRotationMatrix() *
                                          tensor *
                                          rotation.toRotationMatrix().transpose();
    // frame.placement carries the link frame relative to its joint; for a
    // link that is on the joint itself it is the identity.
    const pinocchio::Inertia own = frame.placement.act(
        pinocchio::Inertia(link.mass, link.inertial_position, in_link_frame));
    // Added to what else the joint moves. Set where there is nothing else,
    // because adding to nothing rounds.
    pinocchio::Inertia &moved = model_->inertias[frame.parentJoint];
    if (moved.toDynamicParameters().isZero(0.0))
      moved = own;
    else
      moved += own;
  }
  if (!undescribed.empty())
    throw std::runtime_error(inertia_override_path +
                             " has no inertia for: " + listed(undescribed) +
                             ". Taking the URDF's for those would mix two "
                             "sources without saying so");
  for (int joint = 1; joint < model_->njoints; ++joint)
    if (!(model_->inertias[joint].mass() > 0.0))
      throw std::runtime_error(
          "what joint '" + model_->names[joint] + "' moves has no mass, so "
          "the robot has no inertias to compute a torque from");
  if (payload_mass_kg > 0.0) {
    // Rigidly attached bodies add their inertias once both are in the
    // same frame. The payload is given in its link's, and the link need
    // not sit at its joint: a flange often does not.
    const auto &frame =
        model_->frames[model_->getFrameId(payload.link, pinocchio::BODY)];
    model_->inertias[frame.parentJoint] =
        model_->inertias[frame.parentJoint] +
        frame.placement.act(payloadInertia(payload, override_inertia));
  }
  // Whatever the inertias came from, by the time they are here.
  for (int joint = 1; joint < model_->njoints; ++joint)
    if (!model_->inertias[joint].toDynamicParameters().allFinite() ||
        !model_->jointPlacements[joint].toHomogeneousMatrix().allFinite())
      throw std::runtime_error(
          "the mass, centre of mass, inertia or placement of what joint '" +
          model_->names[joint] + "' moves is not a finite number");
  data_ = std::make_unique<pinocchio::Data>(*model_);
}

RobotModel::~RobotModel() = default;
RobotModel::RobotModel(RobotModel &&) noexcept = default;

int RobotModel::dof() const { return model_->nv; }

Eigen::VectorXd RobotModel::inverseDynamics(
    const Eigen::VectorXd &q, const Eigen::VectorXd &velocity,
    const Eigen::VectorXd &acceleration) const {
  if (q.size() != model_->nq || velocity.size() != model_->nv ||
      acceleration.size() != model_->nv)
    throw std::invalid_argument("inverse dynamics got the wrong dimensions");
  const Eigen::VectorXd torque =
      pinocchio::rnea(*model_, *data_, q, velocity, acceleration);
  // NaN would pass every comparison with a limit there is.
  if (!torque.allFinite())
    throw std::invalid_argument(
        "the torque for this motion is not a finite number");
  return torque;
}

}  // namespace tat
