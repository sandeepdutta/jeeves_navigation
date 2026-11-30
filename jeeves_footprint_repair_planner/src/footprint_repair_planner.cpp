#include "jeeves_footprint_repair_planner/footprint_repair_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"

namespace jeeves_footprint_repair_planner
{

FootprintRepairPlanner::~FootprintRepairPlanner()
{
  inner_.reset();  // before the class loader that owns its library
  loader_.reset();
}

void FootprintRepairPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  logger_ = node->get_logger();
  name_ = name;
  costmap_ros_ = costmap_ros;
  using nav2_util::declare_parameter_if_not_declared;
  using rclcpp::ParameterValue;
  const std::string p = name + ".repair.";
  declare_parameter_if_not_declared(node, p + "inner_plugin", ParameterValue(std::string("nav2_smac_planner::SmacPlanner2D")));
  declare_parameter_if_not_declared(node, p + "enabled", ParameterValue(true));
  declare_parameter_if_not_declared(node, p + "footprint", ParameterValue(std::string("")));
  declare_parameter_if_not_declared(node, p + "footprint_padding", ParameterValue(0.01));
  RepairParams rp;
  declare_parameter_if_not_declared(node, p + "min_clearance", ParameterValue(rp.min_clearance));
  declare_parameter_if_not_declared(node, p + "target_clearance", ParameterValue(rp.target_clearance));
  declare_parameter_if_not_declared(node, p + "skip_start", ParameterValue(rp.skip_start));
  declare_parameter_if_not_declared(node, p + "skip_goal", ParameterValue(rp.skip_goal));
  declare_parameter_if_not_declared(node, p + "heading_window", ParameterValue(rp.heading_window));
  declare_parameter_if_not_declared(node, p + "accept_partial", ParameterValue(rp.accept_partial));
  declare_parameter_if_not_declared(node, p + "max_time_ms", ParameterValue(rp.max_time_ms));
  declare_parameter_if_not_declared(node, p + "stop_before_overlap", ParameterValue(rp.stop_before_overlap));
  declare_parameter_if_not_declared(node, p + "stop_window", ParameterValue(rp.stop_window));
  declare_parameter_if_not_declared(node, p + "stop_overlap", ParameterValue(rp.stop_overlap));
  declare_parameter_if_not_declared(node, p + "stop_direction_length", ParameterValue(rp.stop_direction_length));
  declare_parameter_if_not_declared(node, p + "stop_clearance", ParameterValue(rp.stop_clearance));
  declare_parameter_if_not_declared(node, p + "direction", ParameterValue(std::string("auto")));
  declare_parameter_if_not_declared(node, p + "window_margin", ParameterValue(2.0));

  std::string inner_plugin, footprint_str, direction;
  double padding;
  node->get_parameter(p + "inner_plugin", inner_plugin);
  node->get_parameter(p + "enabled", enabled_);
  node->get_parameter(p + "footprint", footprint_str);
  node->get_parameter(p + "footprint_padding", padding);
  node->get_parameter(p + "min_clearance", rp.min_clearance);
  node->get_parameter(p + "target_clearance", rp.target_clearance);
  node->get_parameter(p + "skip_start", rp.skip_start);
  node->get_parameter(p + "skip_goal", rp.skip_goal);
  node->get_parameter(p + "heading_window", rp.heading_window);
  node->get_parameter(p + "accept_partial", rp.accept_partial);
  node->get_parameter(p + "max_time_ms", rp.max_time_ms);
  node->get_parameter(p + "stop_before_overlap", rp.stop_before_overlap);
  node->get_parameter(p + "stop_window", rp.stop_window);
  node->get_parameter(p + "stop_overlap", rp.stop_overlap);
  node->get_parameter(p + "stop_direction_length", rp.stop_direction_length);
  node->get_parameter(p + "stop_clearance", rp.stop_clearance);
  node->get_parameter(p + "direction", direction);
  node->get_parameter(p + "window_margin", window_margin_);
  min_clearance_ = rp.min_clearance;
  rp.direction = direction == "forward" ? Direction::kForward :
    direction == "reverse" ? Direction::kReverse : Direction::kAuto;

  // The footprint the controller checks (the local costmap's); the global costmap is often a circle.
  std::vector<geometry_msgs::msg::Point> fp;
  if (footprint_str.empty() || !nav2_costmap_2d::makeFootprintFromString(footprint_str, fp)) {
    fp = costmap_ros->getRobotFootprint();
    RCLCPP_WARN(
      logger_, "%s: no usable %sfootprint, using the planning costmap's (%zu points)", name.c_str(),
      p.c_str(), fp.size());
  } else {
    nav2_costmap_2d::padFootprint(fp, padding);
  }
  std::vector<Point2> poly;
  for (const auto & pt : fp) {poly.push_back({pt.x, pt.y});}
  repair_ = std::make_unique<FootprintRepair>(rp, poly);
  if (poly.size() < 3) {
    RCLCPP_WARN(logger_, "%s: footprint is not a polygon, footprint repair off", name.c_str());
    enabled_ = false;
  }

  loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::GlobalPlanner>>(
    "nav2_core", "nav2_core::GlobalPlanner");
  inner_ = loader_->createSharedInstance(inner_plugin);
  inner_->configure(parent, name, tf, costmap_ros);

  std::ostringstream os;
  for (const auto & q : poly) {os << " (" << q.x << ", " << q.y << ")";}
  RCLCPP_INFO(
    logger_, "%s: footprint repair %s around %s; footprint%s; min clearance %.3f, target %.3f m",
    name.c_str(), enabled_ ? "on" : "off", inner_plugin.c_str(), os.str().c_str(), rp.min_clearance,
    rp.target_clearance);
}

void FootprintRepairPlanner::cleanup() {inner_->cleanup();}
void FootprintRepairPlanner::activate() {inner_->activate();}
void FootprintRepairPlanner::deactivate() {inner_->deactivate();}

nav_msgs::msg::Path FootprintRepairPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  nav_msgs::msg::Path path = inner_->createPlan(start, goal, cancel_checker);
  if (!enabled_ || path.poses.size() < 3) {return path;}
  if (path.header.frame_id != costmap_ros_->getGlobalFrameID()) {
    RCLCPP_WARN_ONCE(
      logger_, "%s: plan in %s, costmap in %s; not repaired", name_.c_str(),
      path.header.frame_id.c_str(), costmap_ros_->getGlobalFrameID().c_str());
    return path;
  }
  const auto t0 = std::chrono::steady_clock::now();

  // Lethal cells of the planning costmap around the plan.
  Grid grid;
  {
    nav2_costmap_2d::Costmap2D * cm = costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cm->getMutex()));
    double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    for (const auto & ps : path.poses) {
      x0 = std::min(x0, ps.pose.position.x); x1 = std::max(x1, ps.pose.position.x);
      y0 = std::min(y0, ps.pose.position.y); y1 = std::max(y1, ps.pose.position.y);
    }
    const double res = cm->getResolution();
    const int sx = static_cast<int>(cm->getSizeInCellsX()), sy = static_cast<int>(cm->getSizeInCellsY());
    const int i0 = std::clamp(static_cast<int>(std::floor((x0 - window_margin_ - cm->getOriginX()) / res)), 0, sx - 1);
    const int i1 = std::clamp(static_cast<int>(std::floor((x1 + window_margin_ - cm->getOriginX()) / res)), 0, sx - 1);
    const int j0 = std::clamp(static_cast<int>(std::floor((y0 - window_margin_ - cm->getOriginY()) / res)), 0, sy - 1);
    const int j1 = std::clamp(static_cast<int>(std::floor((y1 + window_margin_ - cm->getOriginY()) / res)), 0, sy - 1);
    grid.width = i1 - i0 + 1;
    grid.height = j1 - j0 + 1;
    grid.resolution = res;
    grid.origin_x = cm->getOriginX() + i0 * res;
    grid.origin_y = cm->getOriginY() + j0 * res;
    grid.lethal.resize(static_cast<size_t>(grid.width) * grid.height);
    const unsigned char * data = cm->getCharMap();
    for (int j = 0; j < grid.height; ++j) {
      for (int i = 0; i < grid.width; ++i) {
        grid.lethal[static_cast<size_t>(j) * grid.width + i] =
          data[static_cast<size_t>(j + j0) * sx + (i + i0)] == nav2_costmap_2d::LETHAL_OBSTACLE;
      }
    }
  }

  std::vector<PathPose> in;
  in.reserve(path.poses.size());
  for (const auto & ps : path.poses) {
    in.push_back({ps.pose.position.x, ps.pose.position.y, tf2::getYaw(ps.pose.orientation), false});
  }
  RepairStats st;
  const std::vector<PathPose> out = repair_->repair(grid, in, tf2::getYaw(start.pose.orientation), &st);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  const bool stopped = st.stopped_short > 0.0;
  if (st.bad_stretches == 0 && !stopped && st.log.empty()) {
    RCLCPP_DEBUG(logger_, "%s: footprint clear along the plan (%.3f m), %.1f ms", name_.c_str(), st.worst_before, ms);
    return path;
  }
  RCLCPP_INFO(
    logger_, "%s: footprint repair (%s): %d stretch(es) below %.3f m, %d repaired, %d kept as planned%s; "
    "worst clearance %s -> %s; %.1f ms%s\n%s", name_.c_str(), st.reverse ? "reversing" : "forwards",
    st.bad_stretches, min_clearance_, st.repaired + st.improved, st.kept,
    stopped ? ", stopped short of a blocked goal" : "", clearanceText(st.worst_before).c_str(),
    clearanceText(st.worst_after).c_str(), ms, st.out_of_time ? " (out of time)" : "", st.log.c_str());
  if (st.repaired + st.improved == 0 && !stopped) {return path;}

  nav_msgs::msg::Path result;
  result.header = path.header;
  result.poses.reserve(out.size());
  for (const auto & q : out) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = q.x;
    ps.pose.position.y = q.y;
    ps.pose.orientation.z = std::sin(q.yaw / 2.0);
    ps.pose.orientation.w = std::cos(q.yaw / 2.0);
    result.poses.push_back(ps);
  }
  // The goal pose keeps its exact orientation from the inner planner, unless the plan now ends
  // short of a blocked goal (then it is the path's heading there).
  if (!stopped) {result.poses.back().pose.orientation = path.poses.back().pose.orientation;}
  return result;
}

}  // namespace jeeves_footprint_repair_planner

PLUGINLIB_EXPORT_CLASS(jeeves_footprint_repair_planner::FootprintRepairPlanner, nav2_core::GlobalPlanner)
