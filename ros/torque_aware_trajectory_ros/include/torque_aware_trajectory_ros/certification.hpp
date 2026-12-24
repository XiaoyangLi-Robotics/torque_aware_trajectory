#ifndef TORQUE_AWARE_TRAJECTORY_ROS_CERTIFICATION_HPP
#define TORQUE_AWARE_TRAJECTORY_ROS_CERTIFICATION_HPP

#include <Eigen/Core>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/node.hpp>
#include <tat/controller_interpolation.hpp>
#include <tat/payload_range.hpp>
#include <tat/robot_model.hpp>
#include <tat/trajectory_certifier.hpp>

namespace torque_aware_trajectory_ros {

/// How much of the velocity and acceleration limits a request is
/// willing to use. MoveIt carries these on every motion plan request
/// and every caller of MoveGroupInterface can set them; ignoring them
/// would mean an arm told to move at half speed moving at full speed,
/// which is not a subtle failure.
///
/// They scale the kinematic limits only. The torque limits are the
/// hardware's and are not a caller's to relax -- and because they are
/// not scaled, a slower request is strictly easier to certify.
struct Scaling {
  double velocity = 1.0;
  double acceleration = 1.0;

  /// MoveIt's own convention: anything outside (0, 1] is a mistake in
  /// the request, and the stock adapters warn and use 1.0 rather than
  /// refuse the plan. `complaint` is set when that happens, so the
  /// caller can log it.
  static Scaling clamped(double velocity, double acceleration,
                         std::string *complaint = nullptr);
};

/// Everything both entry points need: the service node and the planning
/// adapter ask the same questions of the same library, and differ only
/// in where the trajectory comes from.
///
/// Nothing in here is ROS-specific except reading the parameters. The
/// library it wraps does not depend on ROS and this class does not
/// change that: it holds models, maps joint names, and calls in.
class Certification {
 public:
  /// Read from ROS parameters, which is to say from a YAML file the
  /// launch passes in. See config/torque_certification.yaml.
  struct Parameters {
    /// The URDF itself, not a path to one: in a running system the
    /// description is a parameter, often assembled by xacro at launch,
    /// and there may be no file to open.
    std::string robot_description;
    /// The limits, as a file in the library's own format; see
    /// config/kuka_iiwa_limits.yaml.
    std::string limits_yaml;
    /// Or the limits stated as parameters: the joints, where the numbers
    /// were published, and one number per joint in the order of the
    /// names. All four, or none and limits_yaml; both are refused, so that
    /// there is never a question of which one was used. The names are what ties a number to an
    /// axis; without them seven numbers fit any seven-axis arm.
    std::vector<std::string> limits_joint_names;
    std::string limits_source;
    Eigen::VectorXd torque_limits_nm;
    Eigen::VectorXd velocity_limits_rad_s;
    /// Where the arm's inertias come from: a file of per-link rigid-body
    /// parameters, see config/kuka_iiwa_pybullet_inertia.yaml, or the
    /// word "urdf" for the ones in robot_description. Required, with no
    /// default: a URDF's inertias can be placeholders and a file's can be
    /// another arm's, and neither shows in the answer.
    std::string inertia_yaml;
    static constexpr const char *kUrdfInertia = "urdf";
    /// The link a payload is fixed to. Required for any payload but zero.
    std::string end_effector_link;
    /// A single acceleration limit for every axis. Not optional in the
    /// sense that TOPP-RA needs some bound on acceleration to be
    /// well-posed near a stop, but zero means "do not constrain it".
    double acceleration_limit_rad_s2 = 0.0;
    /// Required, with no default: an arm that carries nothing says 0.
    double payload_kg = 0.0;
    /// The payload's centre of mass, in the frame of end_effector_link.
    /// Unset if nobody gave it, and then no payload but zero is taken.
    std::optional<Eigen::Vector3d> payload_offset_m;
    /// Its inertia about that point, per kilogram; see
    /// tat::Payload::inertia_per_kg. All zero is a point mass. As a
    /// parameter: ixx, iyy, izz, ixy, ixz, iyz.
    Eigen::Matrix3d payload_inertia_per_kg_m2 = Eigen::Matrix3d::Zero();
    double sample_period_s = 0.02;
    double max_waypoint_spacing_rad = 0.01;
    /// How much slack a trajectory handed to us may use before it is
    /// called infeasible, as a fraction of each limit. Zero holds it to
    /// the limit exactly.
    double tolerance = 0.0;

    /// After the velocity and acceleration rescaling, check torque
    /// again on the samples that will actually be returned, and slow
    /// the trajectory down further if an axis is over.
    ///
    /// On here, off in the library. The library's default keeps it
    /// aligned with the Python prototype, which the golden tests
    /// compare durations against; this side has no such obligation and
    /// a real planning pipeline would rather have a trajectory 1%
    /// longer than one it has to refuse.
    ///
    /// It cannot rescue everything, and must not look as if it can: a
    /// path where gravity alone takes an axis past its limit is still
    /// refused, however many iterations are allowed.
    bool torque_recheck = true;
    int torque_recheck_max_iterations = 8;

    /// Then certify the motion joint_trajectory_controller will execute
    /// from the returned waypoints -- the quintic it fits between them,
    /// probed every 0.1 ms (tat::ControllerRecheck) -- and slow the whole
    /// trajectory down until that is inside the torque limits and the
    /// velocity limits, the request's scaling included, as well.
    ///
    /// On here, off in the library, for the same reason as above. With
    /// it off, the zero this package reports is a zero at the
    /// waypoints only; see docs/followup_results.md for how far over
    /// the motion between them can be.
    ///
    /// The certification service reads it too: with it on, a trajectory
    /// it is handed is also judged on what the controller would execute
    /// from it (asExecuted), not only at its points.
    bool controller_recheck = true;
    int controller_recheck_max_iterations = 8;

    /// Declares every parameter above on the node and reads it back.
    /// Throws if the limits are missing or name no joints, if nothing
    /// says where the inertias come from or what the payload is, or if any
    /// number here is not a finite one.
    static Parameters declare(const rclcpp::Node::SharedPtr &node,
                              const std::string &prefix);
  };

  /// Throws unless the limits name exactly the arm's movable joints:
  /// limits are matched by name, and there is nothing to fall back to.
  explicit Certification(Parameters parameters);

  const Parameters &parameters() const { return parameters_; }

  /// The joints, in the order the model wants a configuration in.
  const std::vector<std::string> &jointNames() const { return joint_names_; }

  /// Where the limits and inertias in force come from and what a payload
  /// hangs on, for the log: the choices a wrong answer would come from.
  std::string describe() const;

  /// The limits in force, in that same order.
  const tat::Limits &limits() const { return limits_; }

  /// The model carrying this payload. Built once per payload and kept:
  /// a payload changes the inertia of the last link, so it changes the
  /// model, and building one costs more than a solve.
  const tat::RobotModel &modelFor(double payload_kg) const;

  /// The payload in force right now, in kilograms. Not simply
  /// `parameters().payload_kg`: the payload is the one thing about a
  /// cell that changes between one motion and the next, and a node that
  /// had to be restarted before it would believe in a different gripper
  /// load would be useless in the place this library is for.
  double payload() const;

  /// Change it. Throws if the value is negative or not finite, or if
  /// it is more than zero and there is no end_effector_link to hang it on
  /// or no payload_offset_m to say where its weight is, so the
  /// caller can turn that into a rejected parameter rather than let it
  /// through. Models are cached per payload, so alternating between two
  /// loads costs a model build only the first time.
  void setPayload(double payload_kg);

  /// Wire `setPayload` to a node's parameter service, so that
  ///   ros2 param set <node> <prefix>.payload_kg 7.0
  /// takes effect on the next trajectory, with no restart. The rest of
  /// the payload's description is read at the start, and a change to it is
  /// refused rather than taken and not used. Returns the
  /// handle, which the caller must keep: rclcpp drops the callback when
  /// the handle dies.
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
  followPayloadParameter(const rclcpp::Node::SharedPtr &node,
                         const std::string &prefix);

  /// The first moment something is over one kind of limit, in the words
  /// both entry points use. See msg/LimitViolation.msg.
  struct Violation {
    std::string kind;
    double time = 0.0;
    std::string joint;
    double value = 0.0, limit = 0.0, excess = 0.0;
    /// "over at 0.4123 s: lbr_iiwa_joint_2 needs -190.2 Nm of 176 Nm, ..."
    std::string describe() const;
  };
  using Violations = std::vector<Violation>;
  /// The first of each kind in either, earliest first.
  static Violations earliest(const Violations &one, const Violations &other);

  /// The first torque and the first speed over a limit in a motion that was
  /// checked, at this node's tolerance.
  Violations firstViolations(const tat::TorqueCertificate &torque,
                             const Eigen::VectorXd &times,
                             const Eigen::MatrixXd &velocities) const;
  /// The first torque and the first speed over a limit in a retiming, at
  /// its points or between them; speed against the limits it was timed
  /// for, the request's scaling included. Without tolerance, like the
  /// retiming's own verdict, so empty when that is a yes.
  Violations firstViolations(const tat::Certificate &retimed) const;

  /// Reorder columns of `values`, whose columns are named by
  /// `names`, into the model's own joint order. Throws if a joint the
  /// model needs is not named, if one is named twice, or if one is named
  /// that the model does not have: its motion would be left out of the
  /// answer without a word. This is not a formality: MoveIt's group
  /// order, a message's order and the URDF's order are three different
  /// things, and silently mixing them would produce torques for a robot
  /// that does not exist.
  Eigen::MatrixXd reorder(const std::vector<std::string> &names,
                          const Eigen::MatrixXd &values) const;

  /// See Scaling, below the class: a nested type's defaults are not
  /// available to a default argument of its own enclosing class.
  using Scaling = ::torque_aware_trajectory_ros::Scaling;

  /// Retime a path under the torque limits and certify the result.
  tat::Certificate fromPath(const Eigen::MatrixXd &waypoints,
                            double payload_kg,
                            const Scaling &scaling = Scaling()) const;

  /// Judge a trajectory on the timing it came with. Needs velocities
  /// and accelerations: torque is a function of all three. Point by
  /// point: whether the times advance is tat::requireIncreasing's
  /// question, and asExecuted asks it.
  tat::TorqueCertificate asGiven(const Eigen::VectorXd &times,
                                 const Eigen::MatrixXd &positions,
                                 const Eigen::MatrixXd &velocities,
                                 const Eigen::MatrixXd &accelerations,
                                 double payload_kg) const;

  /// What joint_trajectory_controller would execute from a timed
  /// trajectory exactly as it was handed over: the interpolation it
  /// picks from the fields the points carry -- quintic with velocity
  /// and acceleration, cubic with velocity alone, a straight line with
  /// position alone -- probed as the controller recheck probes, every
  /// 0.1 ms. An empty `velocities` or `accelerations` means the points
  /// did not carry that field; nothing is differentiated, because the
  /// controller does not differentiate either. Throws for accelerations
  /// without velocities, which the controller does not interpolate, and
  /// for times that do not increase from point to point.
  ///
  /// Not judged: the stretch from wherever the arm is to the first
  /// point, when the first point is not at time zero.
  struct Executed {
    tat::Interpolation interpolation = tat::Interpolation::kQuintic;
    tat::TorqueCertificate torque;
    /// Over the probes, as maxVelocityFraction.
    double max_velocity_fraction = 0.0;
    /// Interior points where a straight line changes slope. The
    /// velocity steps there, so acceleration and torque are unbounded
    /// and the motion cannot be certified, whatever the probes say.
    int velocity_steps = 0;
    /// At this node's tolerance: empty exactly when within() that.
    Violations first_violations;
    int probes = 0;
    /// Within every limit, allowing `tolerance` over.
    bool within(double tolerance) const {
      const double slack = 1.0 + tolerance;
      return velocity_steps == 0 && torque.max_utilization <= slack &&
             max_velocity_fraction <= slack;
    }
  };
  Executed asExecuted(const Eigen::VectorXd &times,
                      const Eigen::MatrixXd &positions,
                      const Eigen::MatrixXd &velocities,
                      const Eigen::MatrixXd &accelerations,
                      double payload_kg) const;

  /// How much the arm could carry through a trajectory on its own timing:
  /// the masses for which both asExecuted and asGiven would pass at this
  /// node's tolerance, of the load the parameters describe. The points are
  /// as asExecuted takes them; `judged` is what asGiven was given, with
  /// velocities and accelerations the points may not carry. Throws without
  /// an end_effector_link or a payload_offset_m.
  tat::PayloadRange payloadRange(const Eigen::VectorXd &times,
                                 const Eigen::MatrixXd &positions,
                                 const Eigen::MatrixXd &velocities,
                                 const Eigen::MatrixXd &accelerations,
                                 const tat::SampledTrajectory &judged) const;
  /// The same in words.
  std::string describe(const tat::PayloadRange &range) const;

  /// The largest speed in `velocities` as a fraction of that axis's
  /// limit. Torque is what this library is about, but a caller asking
  /// "can the arm drive this" is owed the other answer too: a
  /// trajectory can be well inside every torque limit and still ask an
  /// axis to turn faster than it can.
  double maxVelocityFraction(const Eigen::MatrixXd &velocities) const;

  /// Velocity and acceleration for a trajectory that carries neither,
  /// by interpolating its instants and differentiating. An
  /// approximation of what a controller would do with it, and labelled
  /// as one wherever it is used -- including in `method`, because which
  /// interpolant was available changes the answer and the sender is
  /// entitled to know which one they got.
  struct Derivatives {
    Eigen::MatrixXd velocities, accelerations;
    std::string method;
  };
  static Derivatives differentiate(const Eigen::VectorXd &times,
                                   const Eigen::MatrixXd &positions);

  /// Negative asks for the payload in force. Throws for a payload that
  /// is not a finite number, which is neither a mass nor a request for
  /// the default.
  double payloadOrDefault(double requested) const;

 private:
  /// Throws unless a payload of this mass can be modelled from what the
  /// parameters say.
  void requirePayload(double payload_kg) const;
  /// The arm carrying it, for one use; modelFor keeps the ones it builds.
  tat::RobotModel build(double payload_kg) const;

  Parameters parameters_;
  tat::Limits limits_;
  /// Guarded by mutex_: the parameter callback runs on the node's
  /// executor thread while a plan is being retimed on another.
  double payload_kg_ = 0.0;
  std::vector<std::string> joint_names_;
  /// Keyed by payload in kilograms, exactly: a model answers for the mass
  /// it was built with and no other.
  mutable std::map<double, std::unique_ptr<tat::RobotModel>> models_;
  mutable std::mutex mutex_;
};

}  // namespace torque_aware_trajectory_ros

#endif  // TORQUE_AWARE_TRAJECTORY_ROS_CERTIFICATION_HPP
