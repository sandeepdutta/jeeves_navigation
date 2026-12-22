// Nav2 global planner that wraps another planner (SmacPlanner2D on Jeeves) and repairs its plan so
// the robot's footprint, turned along the path, stays clear of lethal cells (see footprint_repair.hpp).
// The inner planner is configured under the same plugin name, so its parameters stay where they were;
// this planner's own parameters are under <name>.repair.*. The repaired plan is what planner_server
// returns and publishes on /plan, so the controller and its critics all follow the same path.

#ifndef JEEVES_FOOTPRINT_REPAIR_PLANNER__FOOTPRINT_REPAIR_PLANNER_HPP_
#define JEEVES_FOOTPRINT_REPAIR_PLANNER__FOOTPRINT_REPAIR_PLANNER_HPP_

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "jeeves_footprint_repair_planner/footprint_repair.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace jeeves_footprint_repair_planner
{

class FootprintRepairPlanner : public nav2_core::GlobalPlanner
{
public:
  FootprintRepairPlanner() = default;
  ~FootprintRepairPlanner() override;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override;

private:
  /// A plan after the repair: the path to return, its stats, and per pose clearance on it.
  struct Repaired
  {
    nav_msgs::msg::Path path;
    RepairStats stats;
    std::vector<double> clearance;  ///< per pose of path (1e9 = not judged)
    double ms = 0.0;
  };
  /// Repair one inner plan against the planning costmap (cells in blocked_ count with their
  /// original cost, not as the lethal block the reroute put there). Logs like before.
  Repaired repairPlan(
    const nav_msgs::msg::Path & path, const geometry_msgs::msg::PoseStamped & start, const char * tag);
  static double pathLength(const nav_msgs::msg::Path & path);
  /// Inner plan from start, repaired and (if on) rerouted. Throws what the inner planner throws.
  nav_msgs::msg::Path planFrom(
    const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker);
  /// Straight moves (m along the start heading, negative = backwards) that take the robot from a
  /// start inside the planning radius to a free one with the real footprint clear all the way;
  /// shortest first, empty when there is none. See createPlan.
  std::vector<double> escapeMoves(const geometry_msgs::msg::PoseStamped & start);

  std::unique_ptr<pluginlib::ClassLoader<nav2_core::GlobalPlanner>> loader_;
  nav2_core::GlobalPlanner::Ptr inner_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::unique_ptr<FootprintRepair> repair_;
  rclcpp::Logger logger_{rclcpp::get_logger("FootprintRepairPlanner")};
  std::string name_;
  bool enabled_ = true;
  double window_margin_ = 2.0;
  double min_clearance_ = 0.0;
  // Reroute around a pinch (2026-12-20): see createPlan.
  bool reroute_ = true;
  double reroute_overlap_ = 0.02;
  double reroute_block_radius_ = 0.15;
  int reroute_attempts_ = 2;
  double reroute_max_length_ratio_ = 3.0;
  // Way out of a start inside the planning radius (2026-12-22): see createPlan.
  bool escape_start_ = true;
  double escape_max_distance_ = 0.5;
  double escape_margin_ = 0.10;
  std::vector<Point2> body_;    ///< footprint without padding
  std::vector<Point2> padded_;  ///< footprint with padding, as the repair uses
  std::unordered_map<size_t, unsigned char> blocked_;  ///< costmap index -> original cost
};

}  // namespace jeeves_footprint_repair_planner

#endif  // JEEVES_FOOTPRINT_REPAIR_PLANNER__FOOTPRINT_REPAIR_PLANNER_HPP_
