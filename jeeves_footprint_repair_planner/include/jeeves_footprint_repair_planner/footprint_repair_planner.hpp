// Nav2 global planner that wraps another planner (SmacPlanner2D on Jeeves) and repairs its plan so
// the robot's footprint, turned along the path, stays clear of lethal cells (see footprint_repair.hpp).
// The inner planner is configured under the same plugin name, so its parameters stay where they were;
// this planner's own parameters are under <name>.repair.*. The repaired plan is what planner_server
// returns and publishes on /plan, so the controller and its critics all follow the same path.

#ifndef JEEVES_FOOTPRINT_REPAIR_PLANNER__FOOTPRINT_REPAIR_PLANNER_HPP_
#define JEEVES_FOOTPRINT_REPAIR_PLANNER__FOOTPRINT_REPAIR_PLANNER_HPP_

#include <memory>
#include <string>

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
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::GlobalPlanner>> loader_;
  nav2_core::GlobalPlanner::Ptr inner_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::unique_ptr<FootprintRepair> repair_;
  rclcpp::Logger logger_{rclcpp::get_logger("FootprintRepairPlanner")};
  std::string name_;
  bool enabled_ = true;
  double window_margin_ = 2.0;
  double min_clearance_ = 0.0;
};

}  // namespace jeeves_footprint_repair_planner

#endif  // JEEVES_FOOTPRINT_REPAIR_PLANNER__FOOTPRINT_REPAIR_PLANNER_HPP_
