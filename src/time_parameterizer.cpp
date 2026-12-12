#include "tat/time_parameterizer.hpp"

#include <pinocchio/multibody/model.hpp>
#include <toppra/algorithm/toppra.hpp>
#include <toppra/constraint/joint_torque/pinocchio.hpp>
#include <toppra/constraint/linear_joint_acceleration.hpp>
#include <toppra/constraint/linear_joint_velocity.hpp>
#include <toppra/geometric_path/piecewise_poly_path.hpp>
#include <toppra/solver/seidel.hpp>

#include <memory>
#include <stdexcept>
#include <vector>

#include "tat/parametrizer.hpp"
#include "tat/path.hpp"

namespace tat {
namespace {

const char *describe(toppra::ReturnCode code) {
  switch (code) {
    case toppra::ReturnCode::OK:
      return "ok";
    case toppra::ReturnCode::ERR_FAIL_CONTROLLABLE:
      return "no controllable set: the problem looks infeasible";
    case toppra::ReturnCode::ERR_FAIL_FORWARD_PASS:
      return "the forward pass failed numerically";
    case toppra::ReturnCode::ERR_FAIL_FEASIBLE:
      return "the feasible sets could not be computed";
    case toppra::ReturnCode::ERR_UNINITIALIZED:
      return "the algorithm was not initialized";
    default:
      return "unknown error";
  }
}

/// Our (power, segment, dof) coefficients in toppra's layout: one
/// matrix per segment, powers down the rows, highest first. The local
/// variable is the same in both -- s minus the segment's breakpoint.
toppra::Matrices toToppra(const std::array<Eigen::MatrixXd, 4> &coefficients) {
  const int segments = static_cast<int>(coefficients[0].rows());
  const int dof = static_cast<int>(coefficients[0].cols());
  toppra::Matrices matrices;
  matrices.reserve(segments);
  for (int segment = 0; segment < segments; ++segment) {
    toppra::Matrix matrix(4, dof);
    for (int power = 0; power < 4; ++power)
      matrix.row(power) = coefficients[power].row(segment);
    matrices.push_back(matrix);
  }
  return matrices;
}

}  // namespace

TimeParameterizer::Result TimeParameterizer::run(const CubicPath &path,
                                                 const Options &options) {
  Result result;
  const Eigen::VectorXd &breakpoints = path.breakpoints();
  const int dof = path.dof();
  if (options.velocity_limits.size() != dof)
    throw std::invalid_argument("velocity limits must match the path's DOF");
  if (options.acceleration_limits &&
      options.acceleration_limits->size() != dof)
    throw std::invalid_argument("acceleration limits must match the path's DOF");
  if (!options.acceleration_limits && options.torque_model == nullptr)
    throw std::invalid_argument(
        "with neither an acceleration limit nor a torque constraint the "
        "problem has no second-order constraint at all, and the answer "
        "would be a trajectory of unbounded acceleration");
  if (options.torque_model != nullptr && options.torque_model->dof() != dof)
    throw std::invalid_argument("the torque model has a different DOF");

  // The solver needs the path in toppra's own type; everything after
  // the solver uses our CubicPath, through our own parametrizer.
  std::vector<toppra::value_type> knots(
      breakpoints.data(), breakpoints.data() + breakpoints.size());
  auto solver_path = std::make_shared<toppra::PiecewisePolyPath>(
      toToppra(path.coefficients()), knots);

  // Each constraint's discretization is set here, never left to the
  // library's default -- the two toppra builds have different ones, and
  // the prototype's velocity constraint has no way to set it at all, so
  // it runs on Collocation while the others run on Interpolation.
  toppra::LinearConstraintPtrs constraints;
  auto velocity = std::make_shared<toppra::constraint::LinearJointVelocity>(
      -options.velocity_limits, options.velocity_limits);
  velocity->discretizationType(toppra::Collocation);
  constraints.push_back(velocity);
  if (options.acceleration_limits) {
    auto acceleration =
        std::make_shared<toppra::constraint::LinearJointAcceleration>(
            -*options.acceleration_limits, *options.acceleration_limits);
    acceleration->discretizationType(toppra::Interpolation);
    constraints.push_back(acceleration);
  }
  if (options.torque_model != nullptr) {
    // Bounds come from the model's effort limits, which RobotModel has
    // already overwritten with the published per-axis figures -- never
    // the URDF's 300 Nm placeholder.
    auto torque =
        std::make_shared<toppra::constraint::jointTorque::Pinocchio<>>(
            options.torque_model->model(),
            options.torque_model->limits().dry_friction);
    torque->discretizationType(toppra::Interpolation);
    constraints.push_back(torque);
  }

  toppra::algorithm::TOPPRA algorithm(constraints, solver_path);
  algorithm.solver(std::make_shared<toppra::solver::Seidel>());
  const Eigen::VectorXd gridpoints =
      options.gridpoints.size() > 0
          ? options.gridpoints
          : gridpointsFor(static_cast<int>(breakpoints.size()));
  algorithm.setGridpoints(gridpoints);

  const toppra::ReturnCode code = algorithm.computePathParametrization(0.0, 0.0);
  if (code != toppra::ReturnCode::OK) {
    result.reason = describe(code);
    return result;
  }

  const auto &data = algorithm.getParameterizationData();
  result.gridpoints = data.gridpoints;
  result.squared_path_velocities = data.parametrization;
  auto trajectory = std::make_shared<SplineTrajectory>(
      path, data.gridpoints, data.parametrization);
  result.solver_duration = trajectory->duration();
  result.dropped_gridpoints = trajectory->droppedGridpoints();
  result.stalled_intervals = trajectory->stalledIntervals();

  const TrajectorySampler sampler = [trajectory](const Eigen::VectorXd &times,
                                                 int order) {
    return trajectory->eval(times, order);
  };
  result.sampler = sampler;
  result.trajectory =
      rescaleAndSample(sampler, result.solver_duration,
                       options.velocity_limits, options.acceleration_limits,
                       options.sample_period);
  result.success = true;
  result.reason = "parameterized";
  return result;
}

}  // namespace tat
