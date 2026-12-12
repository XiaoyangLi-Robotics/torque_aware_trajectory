#ifndef TAT_COLLISION_CHECKER_HPP
#define TAT_COLLISION_CHECKER_HPP

#include <Eigen/Core>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace pinocchio {
struct GeometryModel;
struct GeometryData;
}  // namespace pinocchio

namespace tat {

class RobotModel;

/// An axis-aligned box, given the way the prototype's scenes give one:
/// a centre and the full extents along each axis.
struct BoxObstacle {
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d size = Eigen::Vector3d::Zero();
};

/// Distance from the arm to the obstacles, and the trajectory-level
/// recheck built on it.
///
/// The recheck exists because time parameterization can only slow a
/// path down, never move it: a path that was collision-checked as a
/// polyline is traversed as a spline through those waypoints, and the
/// spline is not the polyline. Checking the timed trajectory closes
/// that gap.
class CollisionChecker {
 public:
  CollisionChecker(const RobotModel &model,
                   const std::vector<BoxObstacle> &obstacles);
  ~CollisionChecker();

  /// The smallest distance from each link to any obstacle, keyed by the
  /// link index the prototype reports: -1 for the base, then 0 for
  /// link 1 and so on. Negative means penetration.
  std::map<int, double> linkDistances(const Eigen::VectorXd &q) const;

  /// The smallest distance over the whole arm.
  double clearance(const Eigen::VectorXd &q) const;

  bool isFree(const Eigen::VectorXd &q, double margin = 0.0) const;

  struct TrajectoryCheck {
    bool feasible = true;
    double minimum_clearance = 0.0;
    double time_of_worst = 0.0;
    int samples_checked = 0;
  };

  /// Recheck a timed trajectory. Consecutive samples further apart in
  /// time than `resolution` are subdivided, so the answer does not
  /// depend on how coarsely the trajectory happened to be sampled.
  TrajectoryCheck checkTrajectory(const Eigen::VectorXd &times,
                                  const Eigen::MatrixXd &positions,
                                  double resolution = 0.02,
                                  double margin = 0.0) const;

 private:
  const RobotModel &model_;
  std::shared_ptr<pinocchio::GeometryModel> geometry_;
  std::shared_ptr<pinocchio::GeometryData> geometry_data_;
  /// One entry per collision pair: which link index it belongs to.
  std::vector<int> pair_link_;
};

}  // namespace tat

#endif  // TAT_COLLISION_CHECKER_HPP
