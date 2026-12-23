#ifndef TAT_TEST_GOLDEN_HPP
#define TAT_TEST_GOLDEN_HPP

#include <boost/json.hpp>
#include <Eigen/Core>
#include <string>
#include <vector>

#include "tat/robot_model.hpp"

namespace tat_test {

/// The load the prototype puts on the arm: a point mass 50 mm along the
/// z axis of link 7.
inline tat::Payload kukaPayload(double mass_kg) {
  return {mass_kg, "lbr_iiwa_link_7", {0.0, 0.0, 0.05}};
}

/// Where the golden data lives; set by CMake.
std::string goldenRoot();

/// Read one golden JSON file, by path relative to the golden root.
boost::json::value readJson(const std::string &relative_path);

/// Read one golden CSV file into its header and its rows of fields.
struct Csv {
  std::vector<std::string> header;
  std::vector<std::vector<std::string>> rows;
  int column(const std::string &name) const;
  double number(std::size_t row, const std::string &name) const;
};
Csv readCsv(const std::string &relative_path);

Eigen::VectorXd toVector(const boost::json::value &value);
Eigen::MatrixXd toMatrix(const boost::json::value &value);

/// Every trial file under trajectories/, as relative paths, sorted.
std::vector<std::string> trialFiles();

/// Relative error |a - b| / max(|b|, floor), the comparison used
/// throughout: a plain relative error is meaningless when the reference
/// is a torque passing through zero, and a plain absolute one is
/// meaningless at 300 Nm.
double relativeError(double value, double reference, double floor_value);

/// Min, median, 99th percentile and max of a sample, for reporting a
/// distribution instead of asserting a tolerance nobody has agreed yet.
struct Distribution {
  std::size_t count = 0;
  double min = 0.0, median = 0.0, p99 = 0.0, max = 0.0;
};
Distribution describe(std::vector<double> values);
void report(const std::string &label, const Distribution &distribution);

}  // namespace tat_test

#endif  // TAT_TEST_GOLDEN_HPP
