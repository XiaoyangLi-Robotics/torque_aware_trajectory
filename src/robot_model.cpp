#include "tat/robot_model.hpp"

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/frame.hpp>
#include <pinocchio/spatial/inertia.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <yaml-cpp/yaml.h>

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace tat {
namespace {

Eigen::VectorXd readLimit(const YAML::Node &node, const std::string &key,
                          int dof) {
  if (!node[key])
    throw std::runtime_error("the limits file has no entry '" + key + "'");
  const auto values = node[key].as<std::vector<double>>();
  if (static_cast<int>(values.size()) != dof)
    throw std::runtime_error("'" + key + "' must have one value per axis");
  Eigen::VectorXd result(dof);
  for (int index = 0; index < dof; ++index) result(index) = values[index];
  return result;
}

std::string readFile(const std::string &path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open " + path);
  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

/// The prototype's payload link, spliced into the URDF text verbatim
/// (src/constraints/payload_model.py): a fixed joint at the given offset
/// in link 7's own frame, carrying a point mass with a negligible but
/// non-zero inertia.
std::string withPayload(const std::string &urdf, double mass,
                        const Eigen::Vector3d &offset) {
  std::ostringstream payload;
  payload << "\n  <joint name=\"payload_joint\" type=\"fixed\">\n"
          << "    <parent link=\"" << RobotModel::kEndEffectorLink << "\"/>\n"
          << "    <child link=\"payload_link\"/>\n"
          << "    <origin xyz=\"" << offset.x() << " " << offset.y() << " "
          << offset.z() << "\" rpy=\"0 0 0\"/>\n"
          << "  </joint>\n"
          << "  <link name=\"payload_link\">\n"
          << "    <inertial>\n"
          << "      <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n"
          << "      <mass value=\"" << mass << "\"/>\n"
          << "      <inertia ixx=\"1e-7\" ixy=\"0\" ixz=\"0\" iyy=\"1e-7\" "
             "iyz=\"0\" izz=\"1e-7\"/>\n"
          << "    </inertial>\n"
          << "  </link>\n";
  const std::string closing = "</robot>";
  const auto position = urdf.rfind(closing);
  if (position == std::string::npos)
    throw std::runtime_error("the URDF has no closing </robot>");
  return urdf.substr(0, position) + payload.str() + urdf.substr(position);
}

/// The inertia of a rigid point mass held at `offset` in the frame the
/// inertia is expressed in, with the engine's own tensor for it.
pinocchio::Inertia payloadInertia(double mass, const Eigen::Vector3d &offset,
                                  const Eigen::Vector3d &diagonal) {
  Eigen::Matrix3d tensor = Eigen::Matrix3d::Zero();
  tensor.diagonal() = diagonal;
  return pinocchio::Inertia(mass, offset, tensor);
}

}  // namespace

InertiaOverride InertiaOverride::fromYaml(const std::string &path,
                                          double payload_kg) {
  const YAML::Node document = YAML::LoadFile(path);
  const YAML::Node variants = document["pybullet_link_dynamics"];
  if (!variants)
    throw std::runtime_error(path + " has no pybullet_link_dynamics");
  for (const auto &variant : variants) {
    if (variant["payload_kg"].as<double>() != payload_kg) continue;
    InertiaOverride override;
    override.payload_kg = payload_kg;
    for (const auto &entry : variant["links"]) {
      LinkInertia link;
      link.link_name = entry["link_name"].as<std::string>();
      link.mass = entry["mass_kg"].as<double>();
      const auto diagonal =
          entry["local_inertia_diagonal"].as<std::vector<double>>();
      const auto position =
          entry["local_inertial_position"].as<std::vector<double>>();
      const auto orientation =
          entry["local_inertial_orientation_xyzw"].as<std::vector<double>>();
      if (diagonal.size() != 3 || position.size() != 3 ||
          orientation.size() != 4)
        throw std::runtime_error("malformed link entry for " + link.link_name);
      link.inertia_diagonal << diagonal[0], diagonal[1], diagonal[2];
      link.inertial_position << position[0], position[1], position[2];
      link.inertial_orientation_xyzw << orientation[0], orientation[1],
          orientation[2], orientation[3];
      override.links.push_back(link);
    }
    return override;
  }
  throw std::runtime_error(
      path + " has no entry for a payload of " + std::to_string(payload_kg) +
      " kg; falling back to the URDF's inertia tensors would silently "
      "change the robot being modelled");
}

Limits Limits::checked(const Eigen::VectorXd &velocity,
                       const Eigen::VectorXd &torque,
                       const Eigen::VectorXd &dry_friction) {
  if (velocity.size() != torque.size())
    throw std::runtime_error("one velocity limit and one torque limit per "
                             "axis are required");
  Limits limits;
  limits.velocity = velocity;
  limits.torque = torque;
  limits.dry_friction = dry_friction.size() == 0
                            ? Eigen::VectorXd::Zero(torque.size()).eval()
                            : dry_friction;
  if (limits.dry_friction.size() != torque.size())
    throw std::runtime_error("dry friction must have one value per axis, or "
                             "none at all");
  for (int axis = 0; axis < torque.size(); ++axis) {
    if (limits.torque(axis) == RobotModel::kUrdfPlaceholderTorque)
      throw std::runtime_error(
          "axis " + std::to_string(axis + 1) +
          " has a torque limit of 300 Nm, which is the URDF's placeholder, "
          "not a published KUKA figure");
    if (limits.torque(axis) <= 0.0 || limits.velocity(axis) <= 0.0)
      throw std::runtime_error("limits must be positive");
  }
  return limits;
}

Limits Limits::fromYaml(const std::string &path) {
  const YAML::Node document = YAML::LoadFile(path);
  const YAML::Node file = document["robot"] ? document["robot"] : document;
  const std::string key = "published_maximum_joint_torque_nm";
  if (!file[key])
    throw std::runtime_error("the limits file has no entry '" + key + "'");
  return fromYaml(path,
                  static_cast<int>(file[key].as<std::vector<double>>().size()));
}

Limits Limits::fromYaml(const std::string &path, int dof) {
  const YAML::Node document = YAML::LoadFile(path);
  // The limits live under a "robot" node, as they do in the prototype's
  // own configs/robot_config.yaml this file was copied from.
  const YAML::Node file = document["robot"] ? document["robot"] : document;
  Limits limits;
  limits.velocity = readLimit(file, "real_velocity_limits_rad_s", dof);
  limits.torque = readLimit(file, "published_maximum_joint_torque_nm", dof);
  limits.dry_friction = readLimit(file, "dry_friction_coefficients", dof);
  return Limits::checked(limits.velocity, limits.torque, limits.dry_friction);
}

RobotModel::RobotModel(const std::string &urdf_path, const Limits &limits,
                       double payload_mass_kg,
                       const std::string &inertia_override_path,
                       const Eigen::Vector3d &payload_offset)
    : RobotModel(FromXml(), readFile(urdf_path), limits, payload_mass_kg,
                 inertia_override_path, payload_offset, urdf_path,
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
                               const Limits &limits, double payload_mass_kg,
                               const std::string &inertia_override_path,
                               const Eigen::Vector3d &payload_offset,
                               const std::string &mesh_directory) {
  return RobotModel(FromXml(), urdf_xml, limits, payload_mass_kg,
                    inertia_override_path, payload_offset, std::string(),
                    mesh_directory);
}

RobotModel::RobotModel(FromXml, const std::string &urdf,
                       const Limits &limits, double payload_mass_kg,
                       const std::string &inertia_override_path,
                       const Eigen::Vector3d &payload_offset,
                       const std::string &urdf_path,
                       const std::string &mesh_directory)
    : model_(std::make_unique<pinocchio::Model>()),
      limits_(limits),
      payload_mass_(payload_mass_kg),
      urdf_path_(urdf_path),
      mesh_directory_(mesh_directory) {
  if (payload_mass_kg < 0.0)
    throw std::invalid_argument("a payload cannot have negative mass");
  // With an override the payload is added as an inertia further down,
  // so the model is always built from the plain URDF in that case; the
  // spliced URDF is the prototype's own route and is kept for when the
  // URDF's tensors are what the caller wants.
  const bool override_inertia = !inertia_override_path.empty();
  pinocchio::urdf::buildModelFromXML(
      (!override_inertia && payload_mass_kg > 0.0)
          ? withPayload(urdf, payload_mass_kg, payload_offset)
          : urdf,
      *model_);
  if (model_->nv != limits.torque.size())
    throw std::runtime_error(
        "the limits file describes " + std::to_string(limits.torque.size()) +
        " axes but the model has " + std::to_string(model_->nv));
  // The limits the constraint will read come from the YAML, never from
  // the URDF -- see Limits.
  for (int axis = 0; axis < model_->nv; ++axis) {
    model_->effortLimit(axis) = limits.torque(axis);
    model_->velocityLimit(axis) = limits.velocity(axis);
  }
  if (override_inertia) {
    const auto override =
        InertiaOverride::fromYaml(inertia_override_path, payload_mass_kg);
    int applied = 0;
    for (const auto &link : override.links) {
      if (link.link_name == "payload_link") continue;  // added below
      if (!model_->existFrame(link.link_name)) continue;
      const auto &frame = model_->frames[model_->getFrameId(link.link_name)];
      const auto joint = frame.parentJoint;
      if (joint == 0) continue;  // the fixed base carries no dynamics
      Eigen::Matrix3d tensor = Eigen::Matrix3d::Zero();
      tensor.diagonal() = link.inertia_diagonal;
      const Eigen::Quaterniond rotation(link.inertial_orientation_xyzw(3),
                                        link.inertial_orientation_xyzw(0),
                                        link.inertial_orientation_xyzw(1),
                                        link.inertial_orientation_xyzw(2));
      const Eigen::Matrix3d in_link_frame =
          rotation.toRotationMatrix() * tensor *
          rotation.toRotationMatrix().transpose();
      const pinocchio::Inertia inertia(link.mass, link.inertial_position,
                                       in_link_frame);
      // frame.placement carries the link frame relative to its joint;
      // for a URDF child link it is the identity, applied anyway.
      model_->inertias[joint] = frame.placement.act(inertia);
      ++applied;
    }
    if (applied != model_->nv)
      throw std::runtime_error(
          "the inertia override set " + std::to_string(applied) +
          " of " + std::to_string(model_->nv) + " moving links");
    if (payload_mass_kg > 0.0) {
      const LinkInertia *payload = nullptr;
      for (const auto &link : override.links)
        if (link.link_name == "payload_link") payload = &link;
      if (payload == nullptr)
        throw std::runtime_error(
            "a payload of " + std::to_string(payload_mass_kg) +
            " kg was asked for but the override file has no payload_link");
      const auto &frame = model_->frames[model_->getFrameId(kEndEffectorLink)];
      // Rigidly attached bodies add their inertias once both are in the
      // same frame: the payload sits at payload_offset in link 7's.
      model_->inertias[frame.parentJoint] =
          model_->inertias[frame.parentJoint] +
          payloadInertia(payload->mass, payload_offset,
                         payload->inertia_diagonal);
    }
  }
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
  return pinocchio::rnea(*model_, *data_, q, velocity, acceleration);
}

}  // namespace tat
