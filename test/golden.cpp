#include "golden.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace tat_test {

std::string goldenRoot() { return std::string(TAT_GOLDEN_DIR) + "/"; }

boost::json::value readJson(const std::string &relative_path) {
  std::ifstream file(goldenRoot() + relative_path);
  if (!file) throw std::runtime_error("cannot open " + relative_path);
  std::stringstream buffer;
  buffer << file.rdbuf();
  // Ask for exact number parsing. Boost.JSON's default is a fast path
  // that is allowed to land one unit in the last place away from the
  // nearest double, and it does: on one of the prototype's paths two
  // joint values came back a ulp off, which made a segment length that
  // divides exactly into the resampling spacing come out a hair long,
  // which inserted a waypoint the prototype does not have. The golden
  // data was written to round-trip exactly, so the reader has to.
  boost::json::parse_options options;
  options.numbers = boost::json::number_precision::precise;
  return boost::json::parse(buffer.str(), boost::json::storage_ptr(), options);
}

int Csv::column(const std::string &name) const {
  for (std::size_t index = 0; index < header.size(); ++index)
    if (header[index] == name) return static_cast<int>(index);
  throw std::runtime_error("no column named " + name);
}

double Csv::number(std::size_t row, const std::string &name) const {
  return std::stod(rows.at(row).at(column(name)));
}

Csv readCsv(const std::string &relative_path) {
  std::ifstream file(goldenRoot() + relative_path);
  if (!file) throw std::runtime_error("cannot open " + relative_path);
  Csv csv;
  std::string line;
  bool first = true;
  while (std::getline(file, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty()) continue;
    std::vector<std::string> fields;
    std::string field;
    std::stringstream stream(line);
    while (std::getline(stream, field, ',')) fields.push_back(field);
    if (first) {
      csv.header = fields;
      first = false;
    } else {
      csv.rows.push_back(fields);
    }
  }
  return csv;
}

Eigen::VectorXd toVector(const boost::json::value &value) {
  const auto &array = value.as_array();
  Eigen::VectorXd result(array.size());
  for (std::size_t index = 0; index < array.size(); ++index)
    result(static_cast<int>(index)) = array[index].to_number<double>();
  return result;
}

Eigen::MatrixXd toMatrix(const boost::json::value &value) {
  const auto &rows = value.as_array();
  if (rows.empty()) return {};
  const auto columns = rows[0].as_array().size();
  Eigen::MatrixXd result(rows.size(), columns);
  for (std::size_t row = 0; row < rows.size(); ++row) {
    const auto &entries = rows[row].as_array();
    for (std::size_t column = 0; column < columns; ++column)
      result(static_cast<int>(row), static_cast<int>(column)) =
          entries[column].to_number<double>();
  }
  return result;
}

std::vector<std::string> trialFiles() {
  std::vector<std::string> files;
  const std::string root = goldenRoot() + "trajectories";
  for (const auto &entry :
       std::filesystem::recursive_directory_iterator(root)) {
    if (!entry.is_regular_file()) continue;
    files.push_back(
        std::filesystem::relative(entry.path(), goldenRoot()).generic_string());
  }
  std::sort(files.begin(), files.end());
  return files;
}

double relativeError(double value, double reference, double floor_value) {
  const double scale = std::max(std::abs(reference), floor_value);
  return std::abs(value - reference) / scale;
}

Distribution describe(std::vector<double> values) {
  Distribution distribution;
  if (values.empty()) return distribution;
  std::sort(values.begin(), values.end());
  distribution.count = values.size();
  distribution.min = values.front();
  distribution.max = values.back();
  distribution.median = values[values.size() / 2];
  const std::size_t index =
      std::min(values.size() - 1,
               static_cast<std::size_t>(0.99 * (values.size() - 1) + 0.5));
  distribution.p99 = values[index];
  return distribution;
}

void report(const std::string &label, const Distribution &distribution) {
  std::printf("  %-42s n=%-6zu min %.3e  median %.3e  p99 %.3e  max %.3e\n",
              label.c_str(), distribution.count, distribution.min,
              distribution.median, distribution.p99, distribution.max);
}

}  // namespace tat_test
