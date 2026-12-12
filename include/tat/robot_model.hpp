#ifndef TAT_ROBOT_MODEL_HPP
#define TAT_ROBOT_MODEL_HPP

#include <Eigen/Core>
#include <memory>
#include <string>
#include <vector>

// Only the forward declarations of Model and Data, so that including
// this header does not drag in pinocchio's full template machinery.
#include <pinocchio/multibody/fwd.hpp>

namespace tat {

/// The per-axis limits the robot is actually held to.
///
/// Not the URDF's: the bundled kuka_iiwa model states 300 Nm and
/// 10 rad/s on every axis, which are placeholders, not KUKA's figures.
/// These come from config/kuka_iiwa_limits.yaml, which records where
/// each number was published. Loading refuses a torque limit of exactly
/// 300 Nm so the placeholder cannot quietly come back.
struct Limits {
  Eigen::VectorXd velocity;      ///< rad/s, per axis
  Eigen::VectorXd torque;        ///< Nm, per axis
  Eigen::VectorXd dry_friction;  ///< Nm, per axis; zero, as in the prototype

  static Limits fromYaml(const std::string &path, int dof);
};

/// One link's rigid-body parameters, as a dynamics engine holds them
/// rather than as the URDF states them. See
/// config/kuka_iiwa_pybullet_inertia.yaml for why the two differ here.
struct LinkInertia {
  std::string link_name;
  double mass = 0.0;
  Eigen::Vector3d inertia_diagonal = Eigen::Vector3d::Zero();
  Eigen::Vector3d inertial_position = Eigen::Vector3d::Zero();
  Eigen::Vector4d inertial_orientation_xyzw = {0.0, 0.0, 0.0, 1.0};
};

/// The link parameters for one payload variant, read from that file.
struct InertiaOverride {
  double payload_kg = 0.0;
  std::vector<LinkInertia> links;

  /// Reads the variant whose payload matches, and throws if the file
  /// has none -- a silent fallback to the URDF's tensors is exactly the
  /// failure this file exists to prevent.
  static InertiaOverride fromYaml(const std::string &path, double payload_kg);
};

/// The arm, optionally carrying a payload, and its inverse dynamics.
///
/// A payload is a rigid point mass on a fixed joint at the end
/// effector, exactly as the prototype models it: the same extra link is
/// spliced into the same URDF text and the whole thing is re-parsed, so
/// the payload shifts the combined centre of mass and inertia the way a
/// real link does rather than being folded into link 7 by hand.
class RobotModel {
 public:
  /// payload_mass_kg == 0 loads the URDF untouched, which is what the
  /// prototype does, so the unloaded case is the identical body rather
  /// than a zero-mass link.
  /// inertia_override_path: a config file of per-link rigid-body
  /// parameters to use instead of the URDF's inertia tensors. Empty
  /// means trust the URDF, which is right for a model whose inertias
  /// were authored rather than derived -- but it is NOT what the
  /// prototype did, so the golden tests pass
  /// config/kuka_iiwa_pybullet_inertia.yaml here.
  RobotModel(const std::string &urdf_path, const Limits &limits,
             double payload_mass_kg = 0.0,
             const std::string &inertia_override_path = {},
             const Eigen::Vector3d &payload_offset = {0.0, 0.0, 0.05});
  ~RobotModel();
  RobotModel(RobotModel &&) noexcept;

  /// Required joint torque for a motion: gravity, inertia, Coriolis.
  Eigen::VectorXd inverseDynamics(const Eigen::VectorXd &q,
                                  const Eigen::VectorXd &velocity,
                                  const Eigen::VectorXd &acceleration) const;

  int dof() const;
  const Limits &limits() const { return limits_; }
  const pinocchio::Model &model() const { return *model_; }
  pinocchio::Model &model() { return *model_; }
  double payloadMass() const { return payload_mass_; }
  /// Where the URDF was read from, and the directory its mesh paths are
  /// relative to -- the collision checker needs both to load the same
  /// meshes this model's links were built from.
  const std::string &urdfPath() const { return urdf_path_; }
  const std::string &meshDirectory() const { return mesh_directory_; }
  /// The scratch space pinocchio's algorithms write into. Exposed
  /// because the collision checker runs its own algorithms on this
  /// model; it is not part of the model's state.
  pinocchio::Data &mutableData() const { return *data_; }

  /// The end-effector link the payload hangs from.
  static constexpr const char *kEndEffectorLink = "lbr_iiwa_link_7";
  /// What the URDF claims each axis can produce. Treated as a tripwire.
  static constexpr double kUrdfPlaceholderTorque = 300.0;

 private:
  std::unique_ptr<pinocchio::Model> model_;
  mutable std::unique_ptr<pinocchio::Data> data_;
  Limits limits_;
  double payload_mass_;
  std::string urdf_path_, mesh_directory_;
};

}  // namespace tat

#endif  // TAT_ROBOT_MODEL_HPP
