#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "golden.hpp"
#include "tat/spline.hpp"

using tat_test::describe;
using tat_test::readJson;
using tat_test::report;
using tat_test::toMatrix;
using tat_test::toVector;

namespace {

/// Fitting the same waypoints must give scipy's coefficients back.
///
/// The comparison is relative to each coefficient's own magnitude,
/// because the cubic term runs to 1e4 on these paths while the constant
/// term is a joint angle of order 1: a single absolute tolerance would
/// be either meaningless at the top or impossible at the bottom.
TEST(CubicPath, ReproducesScipyCoefficients) {
  std::vector<double> errors[4];
  std::vector<double> value_errors;
  int splines = 0;
  for (const auto &scenario :
       {"single_box", "large_box", "narrow_passage"}) {
    for (int trial = 0; trial < 20; ++trial) {
      char name[128];
      std::snprintf(name, sizeof(name), "splines/%s/trial_%04d.json",
                    scenario, trial);
      const auto golden = readJson(name);
      const Eigen::VectorXd breakpoints = toVector(golden.at("breakpoints"));
      const Eigen::MatrixXd waypoints =
          toMatrix(golden.at("densified_waypoints"));

      const tat::CubicPath spline =
      tat::CubicPath::notAKnotThrough(breakpoints, waypoints);
      ++splines;

      const auto &planes = golden.at("coefficients").as_array();
      for (int power = 0; power < 4; ++power) {
        const Eigen::MatrixXd expected = toMatrix(planes[power]);
        ASSERT_EQ(expected.rows(), spline.coefficients(power).rows());
        ASSERT_EQ(expected.cols(), spline.coefficients(power).cols());
        const double scale = std::max(expected.cwiseAbs().maxCoeff(), 1e-12);
        for (int row = 0; row < expected.rows(); ++row)
          for (int column = 0; column < expected.cols(); ++column)
            errors[power].push_back(
                std::abs(spline.coefficients(power)(row, column) -
                         expected(row, column)) /
                scale);
      }

      // And the curve itself, sampled between the knots where the
      // coefficients actually get used.
      for (int segment = 0; segment + 1 < breakpoints.size(); segment += 7) {
        const double s = 0.5 * (breakpoints(segment) + breakpoints(segment + 1));
        const Eigen::VectorXd value = spline.evaluate(s);
        for (int joint = 0; joint < value.size(); ++joint) {
          double expected = 0.0;
          for (int power = 0; power < 4; ++power)
            expected += planes[power].as_array()[segment]
                            .as_array()[joint]
                            .to_number<double>() *
                        std::pow(s - breakpoints(segment), 3 - power);
          value_errors.push_back(std::abs(value(joint) - expected));
        }
      }
    }
  }
  std::printf("[spline] %d splines against scipy's coefficients\n", splines);
  const char *names[4] = {"cubic term", "quadratic term", "linear term",
                          "constant term"};
  for (int power = 0; power < 4; ++power) {
    const auto distribution = describe(errors[power]);
    report(std::string(names[power]) + " (relative to the plane's peak)",
           distribution);
    EXPECT_LT(distribution.max, 1e-9);
  }
  const auto values = describe(value_errors);
  report("value at segment midpoints (absolute, rad)", values);
  EXPECT_LT(values.max, 1e-12);
}

/// A straight line is its own cubic: the higher coefficients vanish,
/// whatever the spacing of the breakpoints.
///
/// "Vanish" is judged by what they contribute to the curve, not by
/// their own size: a cubic coefficient carries 1/dx^3, so on a segment
/// 0.1 wide a rounding error of 1e-16 in the knot derivatives shows up
/// as 1e-13 in that coefficient while moving the curve by 1e-16.
TEST(CubicPath, IsExactOnALine) {
  Eigen::VectorXd breakpoints(6);
  breakpoints << 0.0, 0.1, 0.35, 0.5, 0.75, 1.0;
  Eigen::MatrixXd waypoints(6, 2);
  for (int row = 0; row < 6; ++row) {
    waypoints(row, 0) = 2.0 * breakpoints(row) - 1.0;
    waypoints(row, 1) = -0.5 * breakpoints(row);
  }
  const tat::CubicPath spline =
      tat::CubicPath::notAKnotThrough(breakpoints, waypoints);
  double narrowest = 1.0;
  for (int i = 0; i + 1 < breakpoints.size(); ++i)
    narrowest = std::min(narrowest, breakpoints(i + 1) - breakpoints(i));
  EXPECT_LT(spline.coefficients(0).cwiseAbs().maxCoeff() *
                narrowest * narrowest * narrowest,
            1e-15);
  EXPECT_LT(spline.coefficients(1).cwiseAbs().maxCoeff() *
                narrowest * narrowest,
            1e-15);
  EXPECT_NEAR(spline.coefficients(2)(0, 0), 2.0, 1e-14);
  EXPECT_NEAR(spline.evaluate(0.42)(0), 2.0 * 0.42 - 1.0, 1e-14);
  EXPECT_NEAR(spline.evaluate(0.42, 1)(1), -0.5, 1e-14);
}

/// A single cubic through four points has to come back exactly, because
/// not-a-knot says the first two segments and the last two are one
/// cubic each -- with four points that is one cubic throughout.
TEST(CubicPath, RecoversASingleCubic) {
  Eigen::VectorXd breakpoints(5);
  breakpoints << 0.0, 0.2, 0.55, 0.8, 1.0;
  Eigen::MatrixXd waypoints(5, 1);
  const auto cubic = [](double s) {
    return 1.5 * s * s * s - 0.4 * s * s + 2.0 * s + 0.25;
  };
  for (int row = 0; row < 5; ++row) waypoints(row, 0) = cubic(breakpoints(row));
  const tat::CubicPath spline =
      tat::CubicPath::notAKnotThrough(breakpoints, waypoints);
  for (double s = 0.0; s <= 1.0; s += 0.05)
    EXPECT_NEAR(spline.evaluate(s)(0), cubic(s), 1e-13) << "at s = " << s;
}

TEST(CubicPath, RefusesWhatItCannotFit) {
  Eigen::VectorXd three(3);
  three << 0.0, 0.5, 1.0;
  EXPECT_THROW(tat::CubicPath::notAKnotThrough(three, Eigen::MatrixXd::Zero(3, 2)),
               std::invalid_argument);
  Eigen::VectorXd repeated(4);
  repeated << 0.0, 0.5, 0.5, 1.0;
  EXPECT_THROW(tat::CubicPath::notAKnotThrough(repeated, Eigen::MatrixXd::Zero(4, 2)),
               std::invalid_argument);
}

}  // namespace
