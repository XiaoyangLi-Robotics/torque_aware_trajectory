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
#include <limits>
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
                                  const std::vector<BoxObstacle> &obstacles)
    : model_(model) {
  geometry_ = std::make_shared<pinocchio::GeometryModel>();
  pinocchio::urdf::buildGeom(model_.model(), model_.urdfPath(),
                             pinocchio::COLLISION, *geometry_,
                             model_.meshDirectory());

  const std::size_t robot_geometries = geometry_->ngeoms;
  for (std::size_t index = 0; index < obstacles.size(); ++index) {
    const BoxObstacle &box = obstacles[index];
    pinocchio::SE3 placement = pinocchio::SE3::Identity();
    placement.translation() = box.center;
    pinocchio::GeometryObject obstacle(
        "obstacle_" + std::to_string(index), 0, 0, placement,
        std::make_shared<coal::Box>(box.size(0), box.size(1), box.size(2)));
    geometry_->addGeometryObject(obstacle);
  }

  // Only arm-against-obstacle pairs. Self-collision is the planner's
  // business and the prototype's recheck does not look at it either.
  for (std::size_t link = 0; link < robot_geometries; ++link)
    for (std::size_t index = 0; index < obstacles.size(); ++index) {
      geometry_->addCollisionPair(
          pinocchio::CollisionPair(link, robot_geometries + index));
      pair_link_.push_back(pybulletLinkIndex(
          model_.model().frames[geometry_->geometryObjects[link].parentFrame]
              .name));
    }
  geometry_data_ = std::make_shared<pinocchio::GeometryData>(*geometry_);
}

CollisionChecker::~CollisionChecker() = default;

std::map<int, double> CollisionChecker::linkDistances(
    const Eigen::VectorXd &q) const {
  if (q.size() != model_.dof())
    throw std::invalid_argument("a configuration needs one value per joint");
  pinocchio::Data &data = model_.mutableData();
  pinocchio::computeDistances(model_.model(), data, *geometry_,
                              *geometry_data_, q);
  std::map<int, double> nearest;
  for (std::size_t pair = 0; pair < pair_link_.size(); ++pair) {
    const double distance = geometry_data_->distanceResults[pair].min_distance;
    const int link = pair_link_[pair];
    const auto found = nearest.find(link);
    if (found == nearest.end())
      nearest.emplace(link, distance);
    else
      found->second = std::min(found->second, distance);
  }
  return nearest;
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
    double resolution, double margin) const {
  if (positions.rows() != times.size())
    throw std::invalid_argument("one configuration per instant is required");
  if (times.size() == 0)
    throw std::invalid_argument(
        "an empty trajectory cannot be rechecked; nothing checked must not "
        "read as checked and clear");
  if (!(resolution > 0.0))
    throw std::invalid_argument("the recheck resolution must be positive");

  TrajectoryCheck check;
  check.minimum_clearance = std::numeric_limits<double>::infinity();
  const auto visit = [&](double time, const Eigen::VectorXd &q) {
    const double clear = clearance(q);
    ++check.samples_checked;
    if (clear < check.minimum_clearance) {
      check.minimum_clearance = clear;
      check.time_of_worst = time;
    }
    if (!(clear > margin)) check.feasible = false;
  };

  visit(times(0), positions.row(0).transpose());
  for (int row = 0; row + 1 < times.size(); ++row) {
    // Subdivide any gap coarser than the asked-for resolution, so the
    // answer is a property of the trajectory and not of its sampling.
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
