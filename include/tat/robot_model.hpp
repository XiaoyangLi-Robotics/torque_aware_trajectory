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

/// The limits the robot is actually held to, each belonging to a named
/// joint.
///
/// Not the URDF's: the bundled kuka_iiwa model states 300 Nm and
/// 10 rad/s on every axis, which are placeholders, not KUKA's figures.
/// These come from a file such as config/kuka_iiwa_limits.yaml, which
/// records where each number was published.
///
/// Named, because a list of numbers fits every arm with that many axes.
/// Matched by position, one arm's limits certify another without a
/// word, and a list in the wrong order holds each axis to its
/// neighbour's limit.
struct Limits {
  std::vector<std::string> joint_names;
  Eigen::VectorXd velocity;      ///< rad/s, one per joint_names entry
  Eigen::VectorXd torque;        ///< Nm, likewise
  Eigen::VectorXd dry_friction;  ///< Nm, likewise; zero, as in the prototype
  /// Where the numbers were published. Required: limits nobody can trace
  /// are not something to certify against.
  std::string source;

  /// Reads a `robot:` entry with a `source` and a list of `joints`, each
  /// with its `name`, `torque_limit_nm`, `velocity_limit_rad_s` and
  /// `dry_friction_nm`. Nothing has a default: an entry that leaves one
  /// out is refused, and so is a file from before limits had names.
  static Limits fromYaml(const std::string &path);
  /// The same, and refuses a file for any other number of joints.
  static Limits fromYaml(const std::string &path, int dof);

  /// Limits given directly, held to the same bar: every joint named once,
  /// a source, nothing non-positive or not finite, and not the URDF's placeholder of
  /// 300 Nm on every joint. dry_friction may be left empty for zero
  /// friction, as the prototype has it.
  static Limits checked(const std::vector<std::string> &joint_names,
                        const Eigen::VectorXd &velocity,
                        const Eigen::VectorXd &torque,
                        const std::string &source,
                        const Eigen::VectorXd &dry_friction = {});

  /// These limits in the order of `joints`. Throws unless they name
  /// exactly those joints, saying which are missing and which are extra.
  Limits forJoints(const std::vector<std::string> &joints) const;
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
///
/// The limits have to name exactly this arm's movable joints, in any
/// order, and every joint has to be a revolute one with a range: a
/// torque limit in Nm means nothing on a sliding joint. A payload or an
/// inertia that is not a finite number is refused.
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
  /// The same, from a URDF already in memory. A ROS node has one: the
  /// description arrives as a parameter, not as a file it can open, and
  /// in a deployed system there may be no file -- the description is
  /// often assembled by xacro at launch. mesh_directory is only needed
  /// if the model will also be used for collision geometry; inverse
  /// dynamics never reads a mesh.
  static RobotModel fromXml(const std::string &urdf_xml, const Limits &limits,
                            double payload_mass_kg = 0.0,
                            const std::string &inertia_override_path = {},
                            const Eigen::Vector3d &payload_offset =
                                {0.0, 0.0, 0.05},
                            const std::string &mesh_directory = {});

  ~RobotModel();
  RobotModel(RobotModel &&) noexcept;

  /// Required joint torque for a motion: gravity, inertia, Coriolis.
  /// Throws rather than return a torque that is not a finite number.
  Eigen::VectorXd inverseDynamics(const Eigen::VectorXd &q,
                                  const Eigen::VectorXd &velocity,
                                  const Eigen::VectorXd &acceleration) const;

  int dof() const;
  /// In this model's joint order, whatever order they were given in.
  const Limits &limits() const { return limits_; }
  const pinocchio::Model &model() const { return *model_; }
  pinocchio::Model &model() { return *model_; }
  double payloadMass() const { return payload_mass_; }
  /// Where the URDF was read from, and the directory its mesh paths are
  /// relative to -- the collision checker needs both to load the same
  /// meshes this model's links were built from.
  const std::string &urdfPath() const { return urdf_path_; }
  /// The movable joints, in the order this model expects a configuration
  /// vector in. Whoever hands us joint values has their own order --
  /// MoveIt's group order, or whatever a message carries -- and the two
  /// are not the same; names are how the two get reconciled.
  std::vector<std::string> jointNames() const;
  const std::string &meshDirectory() const { return mesh_directory_; }
  /// The scratch space pinocchio's algorithms write into. Exposed
  /// because the collision checker runs its own algorithms on this
  /// model; it is not part of the model's state.
  pinocchio::Data &mutableData() const { return *data_; }

  /// The end-effector link the payload hangs from.
  static constexpr const char *kEndEffectorLink = "lbr_iiwa_link_7";
  /// What the bundled URDF claims every axis can produce. Limits that say
  /// so for every joint are refused; one axis that really has 300 Nm is
  /// not.
  static constexpr double kUrdfPlaceholderTorque = 300.0;

 private:
  std::unique_ptr<pinocchio::Model> model_;
  mutable std::unique_ptr<pinocchio::Data> data_;
  Limits limits_;
  double payload_mass_;
  struct FromXml {};
  RobotModel(FromXml, const std::string &urdf_xml, const Limits &limits,
             double payload_mass_kg,
             const std::string &inertia_override_path,
             const Eigen::Vector3d &payload_offset,
             const std::string &urdf_path,
             const std::string &mesh_directory);
  std::string urdf_path_, mesh_directory_;
};

}  // namespace tat

#endif  // TAT_ROBOT_MODEL_HPP
