#include "tat/collision_checker.hpp"

#include <pinocchio/multibody/fwd.hpp>
#include <pinocchio/multibody/geometry.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/collision/distance.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <coal/shape/geometric_shapes.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "tat/robot_model.hpp"

namespace tat {
namespace {

/// The link index the prototype reports for a pinocchio frame name.
///
/// PyBullet numbers links by the joint that drives them, so the URDF's
/// root link is -1 and lbr_iiwa_link_1 is 0. The names carry the URDF's
/// own numbering, so the translation is just a shift -- done by name
/// rather than by index because the two libraries order geometries
/// differently.
int pybulletLinkIndex(const std::string &frame_name) {
  const std::size_t underscore = frame_name.rfind('_');
  if (underscore == std::string::npos) return -2;
  try {
    return std::stoi(frame_name.substr(underscore + 1)) - 1;
  } catch (const std::exception &) {
    return -2;
  }
}

}  // namespace

CollisionChecker::CollisionChecker(const RobotModel &model,
                                  const std::vector<BoxObstacle> &obstacles,
                                  const std::string &collision_urdf,
                                  const Settings &settings)
    : model_(model), settings_(settings), obstacles_(obstacles) {
  if (!(settings_.query_distance >= settings_.safety_distance))
    throw std::invalid_argument(
        "the query distance must be at least the safety distance, or a "
        "configuration could be too close to be safe and too far to be "
        "looked at");
  if (settings_.joint_lower.size() != settings_.joint_upper.size())
    throw std::invalid_argument("joint limits must come in pairs");

  geometry_ = std::make_shared<pinocchio::GeometryModel>();
  pinocchio::urdf::buildGeom(
      model_.model(),
      collision_urdf.empty() ? model_.urdfPath() : collision_urdf,
      pinocchio::COLLISION, *geometry_, model_.meshDirectory());

  const std::size_t robot_geometries = geometry_->ngeoms;
  std::map<int, std::size_t> geometry_of_link;
  for (std::size_t index = 0; index < robot_geometries; ++index) {
    const int link = pybulletLinkIndex(
        model_.model().frames[geometry_->geometryObjects[index].parentFrame]
            .name);
    geometry_of_link.emplace(link, index);
  }

  for (std::size_t index = 0; index < obstacles.size(); ++index) {
    const BoxObstacle &box = obstacles[index];
    pinocchio::SE3 placement = pinocchio::SE3::Identity();
    placement.translation() = box.center;
    geometry_->addGeometryObject(pinocchio::GeometryObject(
        "obstacle_" + std::to_string(index), 0, 0, placement,
        std::make_shared<coal::Box>(box.size(0), box.size(1), box.size(2))));
  }

  for (const auto &entry : geometry_of_link)
    for (std::size_t index = 0; index < obstacles.size(); ++index) {
      geometry_->addCollisionPair(
          pinocchio::CollisionPair(entry.second, robot_geometries + index));
      Pair pair;
      pair.link = entry.first;
      pair.obstacle = static_cast<int>(index);
      pairs_.push_back(pair);
    }

  if (settings_.check_self_collision) {
    std::vector<std::pair<int, int>> self_pairs = settings_.self_collision_pairs;
    if (self_pairs.empty()) {
      // Every pair of links that is not parent and child. Adjacency
      // comes from the model's joint tree rather than from the
      // assumption that the arm is a simple chain.
      const pinocchio::Model &pinocchio_model = model_.model();
      const auto parent_link = [&](int link) {
        const pinocchio::JointIndex joint =
            static_cast<pinocchio::JointIndex>(link + 1);
        if (joint == 0 || joint >= pinocchio_model.parents.size()) return -2;
        return static_cast<int>(pinocchio_model.parents[joint]) - 1;
      };
      for (auto left = geometry_of_link.begin();
           left != geometry_of_link.end(); ++left)
        for (auto right = std::next(left); right != geometry_of_link.end();
             ++right)
          if (parent_link(left->first) != right->first &&
              parent_link(right->first) != left->first)
            self_pairs.emplace_back(left->first, right->first);
    }
    for (const auto &entry : self_pairs) {
      const auto left = geometry_of_link.find(entry.first);
      const auto right = geometry_of_link.find(entry.second);
      if (left == geometry_of_link.end() || right == geometry_of_link.end())
        throw std::invalid_argument(
            "a self-collision pair names a link with no collision geometry");
      geometry_->addCollisionPair(
          pinocchio::CollisionPair(left->second, right->second));
      Pair pair;
      pair.self = true;
      pair.link = entry.first;
      pair.other_link = entry.second;
      pairs_.push_back(pair);
    }
  }
  geometry_data_ = std::make_shared<pinocchio::GeometryData>(*geometry_);
}

CollisionChecker::CollisionChecker(const RobotModel &model,
                                  const std::vector<BoxObstacle> &obstacles,
                                  const std::string &collision_urdf)
    : CollisionChecker(model, obstacles, collision_urdf, Settings()) {}

CollisionChecker::~CollisionChecker() = default;

void CollisionChecker::computeDistances(const Eigen::VectorXd &q) const {
  if (q.size() != model_.dof())
    throw std::invalid_argument("a configuration needs one value per joint");
  pinocchio::computeDistances(model_.model(), model_.mutableData(), *geometry_,
                              *geometry_data_, q);
}

CollisionChecker::ConfigurationReport CollisionChecker::analyze(
    const Eigen::VectorXd &q) const {
  ConfigurationReport report;

  // Joint limits first, and on their own: the prototype stops here and
  // reports no clearance at all, so a sample outside its limits
  // contributes nothing to a trajectory's clearance.
  if (settings_.joint_lower.size() > 0) {
    if (settings_.joint_lower.size() != q.size())
      throw std::invalid_argument("joint limits must match the DOF");
    for (int axis = 0; axis < q.size(); ++axis)
      if (q(axis) < settings_.joint_lower(axis) ||
          q(axis) > settings_.joint_upper(axis))
        report.joint_limit = true;
    if (report.joint_limit) return report;
  }

  computeDistances(q);
  for (std::size_t index = 0; index < pairs_.size(); ++index) {
    const Pair &pair = pairs_[index];
    const double distance = geometry_data_->distanceResults[index].min_distance;
    if (pair.self) {
      if (distance <= 0.0) report.self_collision = true;
      continue;
    }
    if (obstacles_[pair.obstacle].ignored_links.count(pair.link) != 0) continue;
    if (distance > settings_.query_distance) continue;
    if (!report.clearance_known || distance < report.clearance) {
      report.clearance = distance;
      report.clearance_known = true;
    }
    if (distance <= 0.0) report.obstacle_collision = true;
  }
  // Contact and merely-too-close are the same reason graded twice, so
  // the prototype reports only the first of them; keeping that order
  // here keeps the reasons comparable.
  report.below_safety_distance = !report.obstacle_collision &&
                                 report.clearance_known &&
                                 report.clearance < settings_.safety_distance;
  report.feasible = !report.obstacle_collision &&
                    !report.below_safety_distance && !report.self_collision;
  return report;
}

std::map<int, double> CollisionChecker::linkDistances(
    const Eigen::VectorXd &q) const {
  computeDistances(q);
  std::map<int, double> nearest;
  for (std::size_t index = 0; index < pairs_.size(); ++index) {
    if (pairs_[index].self) continue;
    const double distance = geometry_data_->distanceResults[index].min_distance;
    const auto found = nearest.find(pairs_[index].link);
    if (found == nearest.end())
      nearest.emplace(pairs_[index].link, distance);
    else
      found->second = std::min(found->second, distance);
  }
  return nearest;
}

std::map<std::pair<int, int>, double> CollisionChecker::selfPairDistances(
    const Eigen::VectorXd &q) const {
  computeDistances(q);
  std::map<std::pair<int, int>, double> distances;
  for (std::size_t index = 0; index < pairs_.size(); ++index)
    if (pairs_[index].self)
      distances.emplace(
          std::make_pair(pairs_[index].link, pairs_[index].other_link),
          geometry_data_->distanceResults[index].min_distance);
  return distances;
}

double CollisionChecker::clearance(const Eigen::VectorXd &q) const {
  double smallest = std::numeric_limits<double>::infinity();
  for (const auto &entry : linkDistances(q))
    smallest = std::min(smallest, entry.second);
  return smallest;
}

bool CollisionChecker::isFree(const Eigen::VectorXd &q, double margin) const {
  return clearance(q) > margin;
}

CollisionChecker::TrajectoryCheck CollisionChecker::checkTrajectory(
    const Eigen::VectorXd &times, const Eigen::MatrixXd &positions,
    double resolution) const {
  if (positions.rows() != times.size())
    throw std::invalid_argument("one configuration per instant is required");
  if (times.size() == 0)
    throw std::invalid_argument(
        "an empty trajectory cannot be rechecked; nothing checked must not "
        "read as checked and clear");
  if (!(resolution > 0.0))
    throw std::invalid_argument("the recheck resolution must be positive");

  TrajectoryCheck check;
  const auto visit = [&](double time, const Eigen::VectorXd &q) {
    const ConfigurationReport report = analyze(q);
    ++check.samples_checked;
    if (!report.feasible || report.joint_limit) {
      check.feasible = false;
      ++check.invalid_samples;
    }
    if (report.clearance_known &&
        (!check.clearance_known || report.clearance < check.minimum_clearance)) {
      check.minimum_clearance = report.clearance;
      check.clearance_known = true;
      check.time_of_worst = time;
    }
  };

  visit(times(0), positions.row(0).transpose());
  for (int row = 0; row + 1 < times.size(); ++row) {
    // Subdivide any gap coarser than the asked-for resolution, so the
    // answer can be made independent of the sampling.
    const double gap = times(row + 1) - times(row);
    const int steps =
        std::max(1, static_cast<int>(std::ceil(gap / resolution)));
    for (int step = 1; step <= steps; ++step) {
      const double fraction = static_cast<double>(step) / steps;
      visit(times(row) + fraction * gap,
            ((1.0 - fraction) * positions.row(row) +
             fraction * positions.row(row + 1))
                .transpose());
    }
  }
  return check;
}

}  // namespace tat
