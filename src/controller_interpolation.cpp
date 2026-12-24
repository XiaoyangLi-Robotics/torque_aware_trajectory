#include "tat/controller_interpolation.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

namespace tat {
namespace {

/// The polynomial joint_trajectory_controller fits between two
/// waypoints, in its own form: coefficients of tau^0 .. tau^5, tau being
/// the time since the segment started. Its quintic by default; the
/// cubic and the line fill the coefficients they have and leave the
/// rest zero.
struct Quintic {
  double c[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  static Quintic line(double q0, double q1, double T) {
    Quintic p;
    p.c[0] = q0;
    p.c[1] = (q1 - q0) / T;
    return p;
  }
  static Quintic cubic(double q0, double v0, double q1, double v1, double T) {
    Quintic p;
    p.c[0] = q0;
    p.c[1] = v0;
    p.c[2] = (-3.0 * q0 + 3.0 * q1 - 2.0 * v0 * T - v1 * T) / (T * T);
    p.c[3] = (2.0 * q0 - 2.0 * q1 + v0 * T + v1 * T) / (T * T * T);
    return p;
  }
  static Quintic of(Interpolation kind, const SampledTrajectory &w, int s,
                    int axis) {
    const double T = w.times(s + 1) - w.times(s);
    switch (kind) {
      case Interpolation::kLinear:
        return line(w.positions(s, axis), w.positions(s + 1, axis), T);
      case Interpolation::kCubic:
        return cubic(w.positions(s, axis), w.velocities(s, axis),
                     w.positions(s + 1, axis), w.velocities(s + 1, axis), T);
      case Interpolation::kQuintic:
        break;
    }
    return Quintic(w.positions(s, axis), w.velocities(s, axis),
                   w.accelerations(s, axis), w.positions(s + 1, axis),
                   w.velocities(s + 1, axis), w.accelerations(s + 1, axis), T);
  }

  Quintic() = default;
  Quintic(double q0, double v0, double a0, double q1, double v1, double a1,
          double T) {
    const double T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
    c[0] = q0;
    c[1] = v0;
    c[2] = 0.5 * a0;
    c[3] = (-20.0 * q0 + 20.0 * q1 - 3.0 * a0 * T2 + a1 * T2 - 12.0 * v0 * T -
            8.0 * v1 * T) / (2.0 * T3);
    c[4] = (30.0 * q0 - 30.0 * q1 + 3.0 * a0 * T2 - 2.0 * a1 * T2 +
            16.0 * v0 * T + 14.0 * v1 * T) / (2.0 * T4);
    c[5] = (-12.0 * q0 + 12.0 * q1 - a0 * T2 + a1 * T2 - 6.0 * v0 * T -
            6.0 * v1 * T) / (2.0 * T5);
  }
  double position(double t) const {
    return c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
  }
  double velocity(double t) const {
    return c[1] + t * (2.0 * c[2] + t * (3.0 * c[3] + t * (4.0 * c[4] + t * 5.0 * c[5])));
  }
  double acceleration(double t) const {
    return 2.0 * c[2] + t * (6.0 * c[3] + t * (12.0 * c[4] + t * 20.0 * c[5]));
  }
};

Interpolation requireWaypoints(const SampledTrajectory &w) {
  const auto n = w.times.size();
  if (n < 2) throw std::invalid_argument("a controller needs at least two waypoints");
  requireIncreasing(w.times);
  if (w.positions.rows() != n)
    throw std::invalid_argument("every waypoint needs a position");
  const auto present = [n](const Eigen::MatrixXd &field, const char *what) {
    if (field.rows() == 0) return false;
    if (field.rows() != n)
      throw std::invalid_argument(std::string("some waypoints carry ") + what +
                                  " and others do not");
    return true;
  };
  const bool velocities = present(w.velocities, "velocities");
  const bool accelerations = present(w.accelerations, "accelerations");
  if (accelerations && !velocities)
    throw std::invalid_argument(
        "accelerations without velocities: joint_trajectory_controller "
        "interpolates position alone, position and velocity, or all three");
  return accelerations ? Interpolation::kQuintic
                       : (velocities ? Interpolation::kCubic : Interpolation::kLinear);
}

/// The torque at rest, at the probes that are over a limit, and only
/// those: the one part of the torque a stretch cannot reduce.
std::optional<double> stretchThatWouldFit(const RobotModel &arm,
                                          const SampledTrajectory &motion,
                                          const TorqueCertificate &torque) {
  const Eigen::VectorXd &limits = arm.limits().torque;
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(arm.dof());
  double needed = 1.0;
  int last_row = -1;
  Eigen::VectorXd rest;
  for (int row = 0; row < torque.torques.rows(); ++row) {
    for (int axis = 0; axis < torque.torques.cols(); ++axis) {
      const double tau = torque.torques(row, axis);
      if (std::abs(tau) <= limits(axis)) continue;
      if (row != last_row) {
        rest = arm.inverseDynamics(motion.positions.row(row).transpose(), zero, zero);
        last_row = row;
      }
      if (std::abs(rest(axis)) >= limits(axis)) return std::nullopt;
      // Same algebra as the waypoint recheck: (tau - g) / s^2 must land
      // inside [-limit - g, limit - g].
      const double moving = tau - rest(axis);
      const double room = moving > 0.0 ? limits(axis) - rest(axis)
                                       : limits(axis) + rest(axis);
      needed = std::max(needed, std::sqrt(std::abs(moving) / room));
    }
  }
  return needed;
}

}  // namespace

void requireIncreasing(const Eigen::VectorXd &times) {
  if (!times.allFinite())
    throw std::invalid_argument("a time is not a finite number");
  for (int row = 0; row + 1 < times.size(); ++row)
    if (!(times(row + 1) > times(row)))
      throw std::invalid_argument(
          "the times must increase from point to point, but point " +
          std::to_string(row + 2) + " is at " + std::to_string(times(row + 1)) +
          " s and the one before it at " + std::to_string(times(row)) + " s");
}

Interpolation interpolationFor(const SampledTrajectory &waypoints) {
  return requireWaypoints(waypoints);
}

const char *nameOf(Interpolation interpolation) {
  switch (interpolation) {
    case Interpolation::kLinear: return "linear";
    case Interpolation::kCubic: return "cubic";
    case Interpolation::kQuintic: return "quintic";
  }
  return "unknown";
}

int velocitySteps(const SampledTrajectory &w, double tolerance) {
  if (requireWaypoints(w) != Interpolation::kLinear) return 0;
  int steps = 0;
  for (int s = 1; s + 1 < w.times.size(); ++s) {
    const double before = w.times(s) - w.times(s - 1), after = w.times(s + 1) - w.times(s);
    for (int axis = 0; axis < w.positions.cols(); ++axis) {
      const double in = (w.positions(s, axis) - w.positions(s - 1, axis)) / before;
      const double out = (w.positions(s + 1, axis) - w.positions(s, axis)) / after;
      if (std::abs(out - in) > tolerance) {
        ++steps;
        break;
      }
    }
  }
  return steps;
}

std::optional<VelocityStep> firstVelocityStep(const SampledTrajectory &w,
                                              double tolerance) {
  if (requireWaypoints(w) != Interpolation::kLinear) return std::nullopt;
  for (int s = 1; s + 1 < w.times.size(); ++s) {
    const Eigen::VectorXd in =
        (w.positions.row(s) - w.positions.row(s - 1)).transpose() /
        (w.times(s) - w.times(s - 1));
    const Eigen::VectorXd out =
        (w.positions.row(s + 1) - w.positions.row(s)).transpose() /
        (w.times(s + 1) - w.times(s));
    int axis = 0;
    if ((out - in).cwiseAbs().maxCoeff(&axis) > tolerance)
      return VelocityStep{w.times(s), axis, out(axis) - in(axis)};
  }
  return std::nullopt;
}

Probes probesFor(const SampledTrajectory &w, const Probing &probing) {
  const Interpolation kind = requireWaypoints(w);
  if (probing.grid_step < 0.0) throw std::invalid_argument("grid_step must not be negative");
  const int dof = static_cast<int>(w.positions.cols());
  std::vector<double> times;
  std::vector<int> segments;
  std::vector<double> inside;
  for (int s = 0; s + 1 < w.times.size(); ++s) {
    const double a = w.times(s), b = w.times(s + 1), T = b - a;
    inside.clear();
    if (probing.grid_step > 0.0) {
      for (double k = std::floor(a / probing.grid_step) + 1.0;; k += 1.0) {
        const double t = k * probing.grid_step;
        if (t >= b) break;
        if (t > a) inside.push_back(t);
      }
    }
    if (probing.acceleration_extrema && kind == Interpolation::kQuintic) {
      for (int axis = 0; axis < dof; ++axis) {
        const Quintic p(w.positions(s, axis), w.velocities(s, axis),
                        w.accelerations(s, axis), w.positions(s + 1, axis),
                        w.velocities(s + 1, axis), w.accelerations(s + 1, axis), T);
        // jerk(tau) = 6 c3 + 24 c4 tau + 60 c5 tau^2
        const double A = 60.0 * p.c[5], B = 24.0 * p.c[4], C = 6.0 * p.c[3];
        const auto keep = [&](double tau) {
          if (tau > 0.0 && tau < T) inside.push_back(a + tau);
        };
        const double scale = std::max({std::abs(A) * T * T, std::abs(B) * T, std::abs(C)});
        if (scale == 0.0) continue;  // constant acceleration
        if (std::abs(A) * T * T <= 1e-12 * scale) {
          if (B != 0.0) keep(-C / B);
          continue;
        }
        const double disc = B * B - 4.0 * A * C;
        if (disc < 0.0) continue;
        // The numerically stable pair of roots.
        const double q = -0.5 * (B + std::copysign(std::sqrt(disc), B));
        keep(q / A);
        if (q != 0.0) keep(C / q);
      }
    }
    std::sort(inside.begin(), inside.end());
    times.push_back(a);
    segments.push_back(s);
    for (double t : inside) {
      times.push_back(t);
      segments.push_back(s);
    }
    times.push_back(b);
    segments.push_back(s);
  }
  Probes probes;
  probes.times = Eigen::Map<Eigen::VectorXd>(times.data(), static_cast<int>(times.size()));
  probes.segments = Eigen::Map<Eigen::VectorXi>(segments.data(), static_cast<int>(segments.size()));
  return probes;
}

SampledTrajectory controllerMotion(const SampledTrajectory &w, const Probes &probes) {
  const Interpolation kind = requireWaypoints(w);
  const int dof = static_cast<int>(w.positions.cols());
  const int n = probes.size();
  SampledTrajectory out;
  out.times = probes.times;
  out.duration = n > 0 ? probes.times.maxCoeff() : 0.0;
  out.time_scale = w.time_scale;
  out.passes = w.passes;
  out.positions.resize(n, dof);
  out.velocities.resize(n, dof);
  out.accelerations.resize(n, dof);
  int cached = -1;
  std::vector<Quintic> polynomials;
  for (int k = 0; k < n; ++k) {
    const int s = probes.segments(k);
    if (s < 0 || s + 1 >= w.times.size())
      throw std::out_of_range("a probe names a segment the trajectory does not have");
    const double a = w.times(s), T = w.times(s + 1) - a;
    if (s != cached) {
      polynomials.clear();
      for (int axis = 0; axis < dof; ++axis)
        polynomials.push_back(Quintic::of(kind, w, s, axis));
      cached = s;
    }
    // Clamped to the segment, as the controller samples it.
    const double tau = std::clamp(probes.times(k) - a, 0.0, T);
    for (int axis = 0; axis < dof; ++axis) {
      out.positions(k, axis) = polynomials[axis].position(tau);
      out.velocities(k, axis) = polynomials[axis].velocity(tau);
      out.accelerations(k, axis) = polynomials[axis].acceleration(tau);
    }
  }
  return out;
}

SampledTrajectory stretched(const SampledTrajectory &w, double scale) {
  if (!(scale > 0.0)) throw std::invalid_argument("the stretch must be positive");
  SampledTrajectory out = w;
  out.times = w.times * scale;
  out.duration = w.duration * scale;
  out.time_scale = w.time_scale * scale;
  out.velocities = w.velocities / scale;
  out.accelerations = w.accelerations / (scale * scale);
  return out;
}

ControllerRecheck::Result ControllerRecheck::run(
    const SampledTrajectory &waypoints,
    const std::vector<const RobotModel *> &arms,
    const Eigen::VectorXd &velocity_limits) const {
  if (arms.empty()) throw std::invalid_argument("no arm to check the motion against");
  if (stages.empty()) throw std::invalid_argument("the controller recheck needs a probing stage");
  if (max_iterations < 1) throw std::invalid_argument("the controller recheck needs at least one iteration");
  if (!(margin >= 1.0)) throw std::invalid_argument("the margin must be at least 1");

  Result result;
  result.trajectory = waypoints;
  for (std::size_t stage = 0; stage < stages.size(); ++stage) {
    for (int pass = 0;; ++pass) {
      const Probes probes = probesFor(result.trajectory, stages[stage]);
      const SampledTrajectory motion = controllerMotion(result.trajectory, probes);
      result.torque.clear();
      result.max_velocity_fraction =
          maxVelocityFraction(motion.velocities, velocity_limits);
      result.first_over_speed =
          firstOverSpeed(motion.times, motion.velocities, velocity_limits);
      // Velocity divides by the stretch, so this one needs no solving.
      double wanted = std::max(1.0, result.max_velocity_fraction);
      for (const RobotModel *arm : arms) {
        result.torque.push_back(TorqueChecker(*arm).check(motion));
        if (result.torque.back().certified) continue;
        const auto needed = stretchThatWouldFit(*arm, motion, result.torque.back());
        if (!needed) {
          result.limited_by_gravity = true;
          result.trajectory = waypoints;
          result.scale = 1.0;
          result.probes = probes.size();
          return result;
        }
        wanted = std::max(wanted, *needed);
      }
      result.probes = probes.size();
      if (wanted <= 1.0 || pass == max_iterations) break;
      result.scale *= wanted * margin;
      result.trajectory = stretched(waypoints, result.scale);
      ++result.passes;
    }
  }
  return result;
}

}  // namespace tat
