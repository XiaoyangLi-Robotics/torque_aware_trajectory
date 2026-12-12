#ifndef TAT_COLLISION_CHECKER_HPP
#define TAT_COLLISION_CHECKER_HPP

#include <Eigen/Core>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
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
  /// Links to leave out for this obstacle, in the prototype's numbering
  /// (-1 for the base). The ground is ignored against the base, which
  /// stands on it.
  std::set<int> ignored_links;
};

/// Distance from the arm to the obstacles, and the feasibility rules
/// built on it.
///
/// The trajectory recheck exists because time parameterization can only
/// slow a path down, never move it: a path that was collision-checked
/// as a polyline is traversed as a spline through those waypoints, and
/// the spline is not the polyline. Checking the timed trajectory closes
/// that gap.
class CollisionChecker {
 public:
  /// What counts as feasible. The defaults are the prototype
  /// experiment's; test/golden/scene.json records them so the tests do
  /// not have to repeat them.
  struct Settings {
    /// Pairs further apart than this are not considered at all, so a
    /// configuration with nothing nearby has no clearance number rather
    /// than a large one -- which is what the prototype reports, and the
    /// distinction survives into minimumClearance below.
    double query_distance = 0.5;
    /// Clearance below this is infeasible even without contact.
    double safety_distance = 0.03;
    bool check_self_collision = true;
    /// Non-adjacent link pairs, in the prototype's numbering. Empty
    /// means derive them from the model: every pair that is not
    /// parent and child.
    std::vector<std::pair<int, int>> self_collision_pairs;
    /// Per-joint limits. Empty skips the check.
    Eigen::VectorXd joint_lower, joint_upper;
  };

  /// collision_urdf: where to take the arm's collision geometry from.
  /// Empty means the model's own URDF. The prototype's distances were
  /// measured against the convex hull of each link's mesh, because that
  /// is what PyBullet collides a moving body with, so the golden tests
  /// pass models/kuka_iiwa/model_convex_collision.urdf here. It must
  /// describe the same links and joints as the model's URDF; only the
  /// collision shapes may differ.
  CollisionChecker(const RobotModel &model,
                   const std::vector<BoxObstacle> &obstacles,
                   const std::string &collision_urdf,
                   const Settings &settings);
  /// With the settings above as they stand.
  CollisionChecker(const RobotModel &model,
                   const std::vector<BoxObstacle> &obstacles,
                   const std::string &collision_urdf = {});
  ~CollisionChecker();

  /// Everything one configuration has to answer for.
  struct ConfigurationReport {
    bool feasible = false;
    bool joint_limit = false;
    bool obstacle_collision = false;    ///< a distance at or below zero
    bool below_safety_distance = false; ///< clear, but not clear enough
    bool self_collision = false;
    /// The smallest obstacle distance within the query distance. False
    /// in clearance_known means there was no such pair -- either
    /// nothing is near, or a joint limit stopped the check before the
    /// geometry was looked at.
    double clearance = std::numeric_limits<double>::infinity();
    bool clearance_known = false;
  };

  ConfigurationReport analyze(const Eigen::VectorXd &q) const;

  /// The smallest distance from each link to any obstacle, keyed by the
  /// link index the prototype reports: -1 for the base, then 0 for
  /// link 1 and so on. Negative means penetration. Ignores the query
  /// distance and the ignored-link rules: this is for comparing raw
  /// geometry, not for deciding feasibility.
  std::map<int, double> linkDistances(const Eigen::VectorXd &q) const;

  /// The distance between each pair of links that is checked for
  /// self-collision, keyed by the pair. Negative means penetration.
  /// For comparing geometry, like linkDistances above.
  std::map<std::pair<int, int>, double> selfPairDistances(
      const Eigen::VectorXd &q) const;

  double clearance(const Eigen::VectorXd &q) const;
  bool isFree(const Eigen::VectorXd &q, double margin = 0.0) const;

  struct TrajectoryCheck {
    bool feasible = true;
    /// Smallest clearance over the samples that had one.
    double minimum_clearance = std::numeric_limits<double>::infinity();
    bool clearance_known = false;
    double time_of_worst = 0.0;
    int samples_checked = 0;
    int invalid_samples = 0;
  };

  /// Pass this as the resolution to check exactly the samples given,
  /// which is what the prototype does: the sampling period is the
  /// resolution of its recheck.
  static constexpr double kSamplesOnly =
      std::numeric_limits<double>::infinity();

  /// Recheck a timed trajectory. Consecutive samples further apart in
  /// time than `resolution` are subdivided, so the answer need not
  /// depend on how coarsely the trajectory happened to be sampled.
  TrajectoryCheck checkTrajectory(const Eigen::VectorXd &times,
                                  const Eigen::MatrixXd &positions,
                                  double resolution = kSamplesOnly) const;

  const Settings &settings() const { return settings_; }

 private:
  struct Pair {
    bool self = false;
    int link = 0;        ///< the robot link, in the prototype's numbering
    int other_link = 0;  ///< the second link, for a self pair
    int obstacle = 0;    ///< the obstacle, otherwise
  };

  void computeDistances(const Eigen::VectorXd &q) const;

  const RobotModel &model_;
  Settings settings_;
  std::shared_ptr<pinocchio::GeometryModel> geometry_;
  std::shared_ptr<pinocchio::GeometryData> geometry_data_;
  std::vector<Pair> pairs_;
  std::vector<BoxObstacle> obstacles_;
};

}  // namespace tat

#endif  // TAT_COLLISION_CHECKER_HPP
