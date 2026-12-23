// Stage 0 acceptance program.
//
// Proves the three libraries the port depends on are installed, link
// together, and agree on a robot model:
//
//   1. pinocchio parses the vendored URDF and runs one RNEA,
//   2. coal computes one distance,
//   3. toppra time-parameterizes a path under velocity, acceleration AND
//      joint-torque constraints -- the last one through its header-only
//      pinocchio backend, which is the piece the whole port depends on.
//
// It also exercises the two traps found before any code was written:
//   * the URDF's torque limits are a 300 Nm placeholder, so the real
//     published limits are loaded from YAML and checked,
//   * toppra's C++ and Python defaults for the discretization scheme
//     differ, so every constraint sets it explicitly.
//
// Exit code 0 means stage 0 passes.

#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <coal/collision_data.h>
#include <coal/distance.h>
#include <coal/shape/geometric_shapes.h>

#include <toppra/algorithm/toppra.hpp>
#include <toppra/constraint/joint_torque/pinocchio.hpp>
#include <toppra/constraint/linear_joint_acceleration.hpp>
#include <toppra/constraint/linear_joint_velocity.hpp>
#include <toppra/geometric_path/piecewise_poly_path.hpp>
#include <toppra/parametrizer/const_accel.hpp>
#include <toppra/toppra.hpp>

#include <yaml-cpp/yaml.h>

namespace {

constexpr double kUrdfPlaceholderTorque = 300.0;

void heading(const std::string& text) {
  std::cout << "\n== " << text << "\n";
}

/// One number per joint of the model, in the model's order, looked up by
/// joint name. tat::Limits does this for the library; this program uses
/// nothing of it on purpose.
std::vector<double> readLimits(const YAML::Node& config, const std::string& key,
                               const pinocchio::Model& model) {
  std::vector<double> values;
  for (int joint = 1; joint < model.njoints; ++joint) {
    for (const YAML::Node& entry : config["robot"]["joints"]) {
      if (entry["name"].as<std::string>() == model.names[joint]) {
        values.push_back(entry[key].as<double>());
      }
    }
    if (values.size() != static_cast<std::size_t>(joint)) {
      throw std::runtime_error("the limits file needs one entry for joint " +
                               model.names[joint]);
    }
  }
  return values;
}

toppra::Vector toVector(const std::vector<double>& values) {
  return Eigen::Map<const Eigen::VectorXd>(values.data(),
                                           static_cast<Eigen::Index>(values.size()));
}

}  // namespace

int main(int argc, char** argv) {
  // Optional argument: scale the published torque limits. Running the
  // program twice, at 1.0 and at something small, is what shows the torque
  // constraint is actually binding rather than merely linked.
  const double torque_scale = (argc > 1) ? std::stod(argv[1]) : 1.0;

  const std::string repo = TAT_REPO_DIR;
  const std::string urdf_path = repo + "/models/kuka_iiwa/model.urdf";
  const std::string limits_path = repo + "/config/kuka_iiwa_limits.yaml";
  const Eigen::IOFormat row(4, 0, ", ", "", "", "", "[", "]");

  std::cout << std::fixed << std::setprecision(4);

  // ---------------------------------------------------------- 1. pinocchio
  heading("1. pinocchio: parse the URDF");
  pinocchio::Model model;
  pinocchio::urdf::buildModel(urdf_path, model);
  std::cout << "   model          " << model.name << "\n"
            << "   nq / nv        " << model.nq << " / " << model.nv << "\n"
            << "   joints         " << model.njoints << " (including the universe)\n";

  std::cout << "   effort limits the URDF states: "
            << model.effortLimit.transpose().format(row) << "\n";

  heading("2. the placeholder trap: load the published limits and overwrite");
  const YAML::Node config = YAML::LoadFile(limits_path);
  const std::vector<double> torque = readLimits(config, "torque_limit_nm", model);
  const std::vector<double> velocity = readLimits(config, "velocity_limit_rad_s", model);
  const std::vector<double> friction = readLimits(config, "dry_friction_nm", model);

  for (Eigen::Index i = 0; i < model.nv; ++i) {
    model.effortLimit[i] = torque_scale * torque[static_cast<std::size_t>(i)];
    model.velocityLimit[i] = velocity[static_cast<std::size_t>(i)];
  }
  std::cout << "   torque limits scaled by:       " << torque_scale << "\n";
  std::cout << "   effort limits now in use:      "
            << model.effortLimit.transpose().format(row) << "\n";

  for (Eigen::Index i = 0; i < model.nv; ++i) {
    if (model.effortLimit[i] == kUrdfPlaceholderTorque) {
      std::cerr << "!! joint " << i << " still carries the 300 Nm URDF placeholder\n";
      return 1;
    }
  }
  std::cout << "   checked: no axis is left on the 300 Nm placeholder\n";

  // ------------------------------------------------------------- 3. RNEA
  heading("3. pinocchio: one inverse-dynamics evaluation");
  pinocchio::Data data(model);
  Eigen::VectorXd q(model.nq);
  q << 0.0, 0.3, 0.0, -1.2, 0.0, 0.8, 0.0;
  const Eigen::VectorXd v = Eigen::VectorXd::Constant(model.nv, 0.1);
  const Eigen::VectorXd a = Eigen::VectorXd::Constant(model.nv, 0.5);
  const Eigen::VectorXd tau = pinocchio::rnea(model, data, q, v, a);

  std::cout << "   q              " << q.transpose().format(row) << "\n"
            << "   tau (Nm)       " << tau.transpose().format(row) << "\n"
            << "   utilisation    "
            << (tau.cwiseAbs().cwiseQuotient(model.effortLimit)).transpose().format(row) << "\n";

  // ------------------------------------------------------------- 4. coal
  heading("4. coal: one distance query");
  const coal::Box box_a(0.2, 0.2, 0.2);
  const coal::Box box_b(0.3, 0.3, 0.9);
  coal::Transform3s pose_a;
  pose_a.setIdentity();
  coal::Transform3s pose_b;
  pose_b.setIdentity();
  pose_b.setTranslation(Eigen::Vector3d(0.5, 0.0, 0.0));

  coal::DistanceRequest request;
  request.enable_nearest_points = true;
  coal::DistanceResult result;
  coal::distance(&box_a, pose_a, &box_b, pose_b, request, result);

  const double expected_gap = 0.5 - 0.1 - 0.15;
  std::cout << "   two boxes, centres 0.5 m apart\n"
            << "   distance       " << result.min_distance
            << "   (expected " << expected_gap << ")\n";
  if (std::abs(result.min_distance - expected_gap) > 1e-9) {
    std::cerr << "!! coal did not return the geometric answer\n";
    return 1;
  }

  // ----------------------------------------------------------- 5. toppra
  heading("5. toppra: time-parameterize a path under a torque constraint");
  const Eigen::Index dof = model.nv;
  toppra::Vector start(dof), middle(dof), end(dof);
  start << 0.0, 0.3, 0.0, -1.2, 0.0, 0.8, 0.0;
  middle << 0.4, 0.5, -0.2, -1.0, 0.3, 0.6, 0.2;
  end << 0.8, 0.2, -0.4, -1.4, 0.1, 1.0, -0.2;

  const toppra::Vectors positions{start, middle, end};
  const toppra::Vectors velocities{toppra::Vector::Zero(dof), toppra::Vector::Zero(dof),
                                   toppra::Vector::Zero(dof)};
  const std::vector<toppra::value_type> knots{0.0, 0.5, 1.0};
  auto path = std::make_shared<toppra::PiecewisePolyPath>(
      toppra::PiecewisePolyPath::CubicHermiteSpline(positions, velocities, knots));

  const toppra::Vector velocity_limit = toVector(velocity);
  const toppra::Vector acceleration_limit = toppra::Vector::Constant(dof, 2.0);

  // Every discretization scheme is set explicitly. The C++ default is
  // Interpolation and the Python side's velocity constraint ends up on
  // Collocation, so relying on either default would silently diverge.
  auto velocity_constraint = std::make_shared<toppra::constraint::LinearJointVelocity>(
      -velocity_limit, velocity_limit);
  velocity_constraint->discretizationType(toppra::Collocation);

  auto acceleration_constraint = std::make_shared<toppra::constraint::LinearJointAcceleration>(
      -acceleration_limit, acceleration_limit);
  acceleration_constraint->discretizationType(toppra::Interpolation);

  // Limits come from the model, which now carries the published numbers.
  auto torque_constraint =
      std::make_shared<toppra::constraint::jointTorque::Pinocchio<>>(model, toVector(friction));
  torque_constraint->discretizationType(toppra::Interpolation);

  std::cout << "   torque bounds the constraint will enforce: "
            << torque_constraint->upperBounds().transpose().format(row) << "\n";

  toppra::LinearConstraintPtrs constraints{velocity_constraint, acceleration_constraint,
                                           torque_constraint};
  toppra::algorithm::TOPPRA algorithm(constraints, path);
  algorithm.setN(100);
  const toppra::ReturnCode code = algorithm.computePathParametrization(0.0, 0.0);
  if (code != toppra::ReturnCode::OK) {
    std::cerr << "!! toppra returned code " << static_cast<int>(code) << "\n";
    return 1;
  }

  const toppra::ParametrizationData& solution = algorithm.getParameterizationData();
  toppra::parametrizer::ConstAccel parametrizer(path, solution.gridpoints,
                                                solution.parametrization);
  const toppra::Bound interval = parametrizer.pathInterval();
  std::cout << "   gridpoints     " << solution.gridpoints.size() << "\n"
            << "   duration       " << (interval[1] - interval[0]) << " s\n";

  // Is the torque constraint doing anything? Solve again without it: if the
  // duration is unchanged, velocity and acceleration are the only active
  // limits and this run says nothing about the torque path.
  toppra::LinearConstraintPtrs without_torque{velocity_constraint, acceleration_constraint};
  toppra::algorithm::TOPPRA reference(without_torque, path);
  reference.setN(100);
  if (reference.computePathParametrization(0.0, 0.0) != toppra::ReturnCode::OK) {
    std::cerr << "!! the reference solve without the torque constraint failed\n";
    return 1;
  }
  const toppra::ParametrizationData& reference_solution = reference.getParameterizationData();
  toppra::parametrizer::ConstAccel reference_parametrizer(path, reference_solution.gridpoints,
                                                          reference_solution.parametrization);
  const toppra::Bound reference_interval = reference_parametrizer.pathInterval();
  const double reference_duration = reference_interval[1] - reference_interval[0];
  const double duration = interval[1] - interval[0];
  std::cout << "   same path without the torque constraint: " << reference_duration << " s\n"
            << "   torque constraint is "
            << ((duration > reference_duration * (1.0 + 1e-6)) ? "BINDING (it slowed the trajectory down)"
                                                               : "not binding here")
            << "\n";

  heading("HELLO-WORLD OK");
  std::cout << "pinocchio, coal and toppra are installed, link together, and "
               "agree on one model.\n";
  return 0;
}
