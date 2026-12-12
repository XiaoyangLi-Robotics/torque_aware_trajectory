#include "tat/spline.hpp"

#include <Eigen/SparseLU>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <array>

namespace tat {
namespace {

/// Solve the tridiagonal system the spline's knot derivatives satisfy.
///
/// The interior rows are diagonally dominant, but the two boundary rows
/// are not -- the first row is [dx1, dx0 + dx1], whose off-diagonal is
/// always the larger of the two entries. Plain forward elimination is
/// therefore not safe here, and scipy does not use it either: it calls
/// LAPACK's banded solver, which pivots. Eigen has no banded solver, so
/// the system goes to SparseLU, which pivots and still runs in linear
/// time on a tridiagonal pattern.
Eigen::MatrixXd solveTridiagonal(const Eigen::VectorXd &lower,
                                 const Eigen::VectorXd &diagonal,
                                 const Eigen::VectorXd &upper,
                                 const Eigen::MatrixXd &rhs) {
  const int n = static_cast<int>(diagonal.size());
  Eigen::SparseMatrix<double> matrix(n, n);
  matrix.reserve(Eigen::VectorXi::Constant(n, 3));
  for (int row = 0; row < n; ++row) {
    if (row > 0) matrix.insert(row, row - 1) = lower(row - 1);
    matrix.insert(row, row) = diagonal(row);
    if (row + 1 < n) matrix.insert(row, row + 1) = upper(row);
  }
  matrix.makeCompressed();
  Eigen::SparseLU<Eigen::SparseMatrix<double>> solver;
  solver.compute(matrix);
  if (solver.info() != Eigen::Success)
    throw std::runtime_error("spline: the tridiagonal system is singular");
  return solver.solve(rhs);
}

/// The end conditions scipy offers that this project needs.
enum class Ends { NotAKnot, Clamped };

/// scipy's CubicSpline, for the two end conditions above: build the
/// tridiagonal system for the first derivative at each knot, solve it,
/// then turn those derivatives into per-segment cubic coefficients.
CubicPath fit(const Eigen::VectorXd &breakpoints,
              const Eigen::MatrixXd &waypoints, Ends ends,
              const Eigen::VectorXd &start_slope,
              const Eigen::VectorXd &end_slope) {
  const int n = static_cast<int>(breakpoints.size());
  const int minimum = ends == Ends::NotAKnot ? 4 : 2;
  if (n < minimum)
    throw std::invalid_argument(
        "too few breakpoints for this end condition; scipy falls back to a "
        "parabola or a line below that, and this does not implement those "
        "cases because no path in this project is that short");
  if (waypoints.rows() != n)
    throw std::invalid_argument("one waypoint row per breakpoint");
  for (int i = 0; i + 1 < n; ++i)
    if (!(breakpoints(i + 1) > breakpoints(i)))
      throw std::invalid_argument("breakpoints must be strictly increasing");

  const int dof = static_cast<int>(waypoints.cols());
  const int segments = n - 1;
  if (ends == Ends::Clamped &&
      (start_slope.size() != dof || end_slope.size() != dof))
    throw std::invalid_argument("one end slope per joint is required");

  Eigen::VectorXd dx(segments);
  Eigen::MatrixXd slope(segments, dof);
  for (int i = 0; i < segments; ++i) {
    dx(i) = breakpoints(i + 1) - breakpoints(i);
    slope.row(i) = (waypoints.row(i + 1) - waypoints.row(i)) / dx(i);
  }

  Eigen::VectorXd diagonal(n), lower(segments), upper(segments);
  Eigen::MatrixXd rhs(n, dof);
  for (int i = 1; i < n - 1; ++i) {
    diagonal(i) = 2.0 * (dx(i - 1) + dx(i));
    lower(i - 1) = dx(i);  // multiplies s(i-1) in row i
    upper(i) = dx(i - 1);  // multiplies s(i+1) in row i
    rhs.row(i) = 3.0 * (dx(i) * slope.row(i - 1) + dx(i - 1) * slope.row(i));
  }
  if (ends == Ends::Clamped) {
    // The derivative is given, so the boundary rows say just that.
    diagonal(0) = 1.0;
    upper(0) = 0.0;
    rhs.row(0) = start_slope.transpose();
    diagonal(n - 1) = 1.0;
    lower(segments - 1) = 0.0;
    rhs.row(n - 1) = end_slope.transpose();
  } else {
    // Not-a-knot at the left end.
    double span = breakpoints(2) - breakpoints(0);
    diagonal(0) = dx(1);
    upper(0) = span;
    rhs.row(0) = ((dx(0) + 2.0 * span) * dx(1) * slope.row(0) +
                  dx(0) * dx(0) * slope.row(1)) /
                 span;
    // ... and at the right end.
    span = breakpoints(n - 1) - breakpoints(n - 3);
    diagonal(n - 1) = dx(segments - 2);
    lower(segments - 1) = span;
    rhs.row(n - 1) =
        (dx(segments - 1) * dx(segments - 1) * slope.row(segments - 2) +
         (2.0 * span + dx(segments - 1)) * dx(segments - 2) *
             slope.row(segments - 1)) /
        span;
  }

  const Eigen::MatrixXd derivatives =
      solveTridiagonal(lower, diagonal, upper, rhs);

  std::array<Eigen::MatrixXd, 4> coefficients;
  for (int power = 0; power < 4; ++power)
    coefficients[power].resize(segments, dof);
  for (int i = 0; i < segments; ++i) {
    const Eigen::RowVectorXd t =
        (derivatives.row(i) + derivatives.row(i + 1) - 2.0 * slope.row(i)) /
        dx(i);
    coefficients[0].row(i) = t / dx(i);
    coefficients[1].row(i) = (slope.row(i) - derivatives.row(i)) / dx(i) - t;
    coefficients[2].row(i) = derivatives.row(i);
    coefficients[3].row(i) = waypoints.row(i);
  }
  return CubicPath(breakpoints, coefficients);
}

}  // namespace

CubicPath::CubicPath(const Eigen::VectorXd &breakpoints,
                     const std::array<Eigen::MatrixXd, 4> &coefficients)
    : breakpoints_(breakpoints), coefficients_(coefficients) {
  const int segments = static_cast<int>(breakpoints.size()) - 1;
  if (segments < 1)
    throw std::invalid_argument("a path needs at least two breakpoints");
  for (int power = 0; power < 4; ++power)
    if (coefficients[power].rows() != segments ||
        coefficients[power].cols() != coefficients[0].cols())
      throw std::invalid_argument(
          "coefficients must be (segments x dof) for each of the 4 powers");
  for (int i = 0; i + 1 < breakpoints.size(); ++i)
    if (!(breakpoints(i + 1) > breakpoints(i)))
      throw std::invalid_argument("breakpoints must be strictly increasing");
}

CubicPath CubicPath::notAKnotThrough(const Eigen::VectorXd &breakpoints,
                                     const Eigen::MatrixXd &waypoints) {
  return fit(breakpoints, waypoints, Ends::NotAKnot, Eigen::VectorXd(),
             Eigen::VectorXd());
}

CubicPath CubicPath::clampedThrough(const Eigen::VectorXd &breakpoints,
                                    const Eigen::MatrixXd &waypoints,
                                    const Eigen::VectorXd &start_slope,
                                    const Eigen::VectorXd &end_slope) {
  return fit(breakpoints, waypoints, Ends::Clamped, start_slope, end_slope);
}

int CubicPath::segmentFor(double s) const {
  const double *begin = breakpoints_.data();
  const double *end = begin + breakpoints_.size();
  // The segment whose half-open interval holds s, clamped at both ends
  // so that evaluating exactly at the last breakpoint uses the last
  // segment instead of falling off it.
  int index = static_cast<int>(std::upper_bound(begin, end, s) - begin) - 1;
  return std::min(std::max(index, 0), segments() - 1);
}

Eigen::MatrixXd CubicPath::evaluate(const Eigen::VectorXd &positions,
                                    int derivative) const {
  Eigen::MatrixXd values(positions.size(), dof());
  for (int row = 0; row < positions.size(); ++row)
    values.row(row) = evaluate(positions(row), derivative).transpose();
  return values;
}

Eigen::VectorXd CubicPath::evaluate(double s, int derivative) const {
  const int segment = segmentFor(s);
  const double local = s - breakpoints_(segment);
  Eigen::VectorXd value = Eigen::VectorXd::Zero(dof());
  for (int power = 0; power < 4; ++power) {
    const int order = 3 - power;
    if (order < derivative) continue;
    double factor = 1.0;
    for (int step = 0; step < derivative; ++step) factor *= order - step;
    value += coefficients_[power].row(segment).transpose() * factor *
             std::pow(local, order - derivative);
  }
  return value;
}

}  // namespace tat
