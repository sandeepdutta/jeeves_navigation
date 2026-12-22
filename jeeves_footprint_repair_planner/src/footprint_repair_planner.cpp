#include "jeeves_footprint_repair_planner/footprint_repair_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>

#include "nav2_core/planner_exceptions.hpp"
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
  declare_parameter_if_not_declared(node, p + "reroute", ParameterValue(reroute_));
  declare_parameter_if_not_declared(node, p + "reroute_overlap", ParameterValue(reroute_overlap_));
  declare_parameter_if_not_declared(node, p + "reroute_block_radius", ParameterValue(reroute_block_radius_));
  declare_parameter_if_not_declared(node, p + "reroute_attempts", ParameterValue(reroute_attempts_));
  declare_parameter_if_not_declared(node, p + "reroute_max_length_ratio", ParameterValue(reroute_max_length_ratio_));
  declare_parameter_if_not_declared(node, p + "escape_start", ParameterValue(escape_start_));
  declare_parameter_if_not_declared(node, p + "escape_max_distance", ParameterValue(escape_max_distance_));
  declare_parameter_if_not_declared(node, p + "escape_margin", ParameterValue(escape_margin_));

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
  node->get_parameter(p + "reroute", reroute_);
  node->get_parameter(p + "reroute_overlap", reroute_overlap_);
  node->get_parameter(p + "reroute_block_radius", reroute_block_radius_);
  node->get_parameter(p + "reroute_attempts", reroute_attempts_);
  node->get_parameter(p + "reroute_max_length_ratio", reroute_max_length_ratio_);
  node->get_parameter(p + "escape_start", escape_start_);
  node->get_parameter(p + "escape_max_distance", escape_max_distance_);
  node->get_parameter(p + "escape_margin", escape_margin_);
  min_clearance_ = rp.min_clearance;
  rp.direction = direction == "forward" ? Direction::kForward :
    direction == "reverse" ? Direction::kReverse : Direction::kAuto;

  // The footprint the controller checks (the local costmap's); the global costmap is often a circle.
  std::vector<geometry_msgs::msg::Point> fp;
  body_.clear();
  if (footprint_str.empty() || !nav2_costmap_2d::makeFootprintFromString(footprint_str, fp)) {
    fp = costmap_ros->getRobotFootprint();
    RCLCPP_WARN(
      logger_, "%s: no usable %sfootprint, using the planning costmap's (%zu points)", name.c_str(),
      p.c_str(), fp.size());
  } else {
    for (const auto & pt : fp) {body_.push_back({pt.x, pt.y});}
    nav2_costmap_2d::padFootprint(fp, padding);
  }
  std::vector<Point2> poly;
  for (const auto & pt : fp) {poly.push_back({pt.x, pt.y});}
  padded_ = poly;
  if (body_.empty()) {body_ = poly;}
  repair_ = std::make_unique<FootprintRepair>(rp, poly);
  if (poly.size() < 3) {
    RCLCPP_WARN(logger_, "%s: footprint is not a polygon, footprint repair off", name.c_str());
    enabled_ = false;
    escape_start_ = false;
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

double FootprintRepairPlanner::pathLength(const nav_msgs::msg::Path & path)
{
  double len = 0.0;
  for (size_t k = 1; k < path.poses.size(); ++k) {
    len += std::hypot(
      path.poses[k].pose.position.x - path.poses[k - 1].pose.position.x,
      path.poses[k].pose.position.y - path.poses[k - 1].pose.position.y);
  }
  return len;
}

FootprintRepairPlanner::Repaired FootprintRepairPlanner::repairPlan(
  const nav_msgs::msg::Path & path, const geometry_msgs::msg::PoseStamped & start, const char * tag)
{
  Repaired r;
  r.path = path;
  r.clearance.assign(path.poses.size(), 1e9);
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
        const size_t idx = static_cast<size_t>(j + j0) * sx + (i + i0);
        unsigned char v = data[idx];
        if (!blocked_.empty()) {
          const auto b = blocked_.find(idx);
          if (b != blocked_.end()) {v = b->second;}
        }
        grid.lethal[static_cast<size_t>(j) * grid.width + i] = v == nav2_costmap_2d::LETHAL_OBSTACLE;
      }
    }
  }

  std::vector<PathPose> in;
  in.reserve(path.poses.size());
  for (const auto & ps : path.poses) {
    in.push_back({ps.pose.position.x, ps.pose.position.y, tf2::getYaw(ps.pose.orientation), false});
  }
  RepairStats & st = r.stats;
  const std::vector<PathPose> out = repair_->repair(grid, in, tf2::getYaw(start.pose.orientation), &st);
  r.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  const bool stopped = st.stopped_short > 0.0;
  if (st.bad_stretches == 0 && !stopped && st.log.empty()) {
    RCLCPP_DEBUG(logger_, "%s: footprint clear along the plan (%.3f m), %.1f ms", name_.c_str(), st.worst_before, r.ms);
  } else {
    RCLCPP_INFO(
      logger_, "%s: footprint repair%s (%s): %d stretch(es) below %.3f m, %d repaired, %d kept as planned%s; "
      "worst clearance %s -> %s; %.1f ms%s\n%s", name_.c_str(), tag, st.reverse ? "reversing" : "forwards",
      st.bad_stretches, min_clearance_, st.repaired + st.improved, st.kept,
      stopped ? ", stopped short of a blocked goal" : "", clearanceText(st.worst_before).c_str(),
      clearanceText(st.worst_after).c_str(), r.ms, st.out_of_time ? " (out of time)" : "", st.log.c_str());
  }
  if (st.repaired + st.improved > 0 || stopped) {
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
    r.path = result;
  }
  // Clearance per pose of the returned path (repair() prepared the distance field above).
  std::vector<Point2> pts;
  pts.reserve(r.path.poses.size());
  for (const auto & ps : r.path.poses) {pts.push_back({ps.pose.position.x, ps.pose.position.y});}
  r.clearance = repair_->clearances(pts, st.reverse);
  return r;
}

std::vector<double> FootprintRepairPlanner::escapeMoves(const geometry_msgs::msg::PoseStamped & start)
{
  using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  using nav2_costmap_2d::LETHAL_OBSTACLE;
  nav2_costmap_2d::Costmap2D * cm = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cm->getMutex()));
  const double res = cm->getResolution(), step = res / 2.0;
  const double x0 = start.pose.position.x, y0 = start.pose.position.y;
  const double yaw = tf2::getYaw(start.pose.orientation), c = std::cos(yaw), s = std::sin(yaw);
  auto free = [&](double d) {  // may the inner planner start here?
      unsigned int mx, my;
      if (!cm->worldToMap(x0 + d * c, y0 + d * s, mx, my)) {return false;}
      const unsigned char v = cm->getCost(mx, my);
      return v != LETHAL_OBSTACLE && v != INSCRIBED_INFLATED_OBSTACLE;
    };
  if (free(0.0)) {return {};}  // refused for another reason

  // Lethal cells in reach, in the start pose's frame (cell centres).
  double reach = 0.0;
  for (const auto & q : padded_) {reach = std::max(reach, std::hypot(q.x, q.y));}
  reach += escape_max_distance_ + escape_margin_ + res;
  std::vector<Point2> cells;
  int i0, j0, i1, j1;
  cm->worldToMapEnforceBounds(x0 - reach, y0 - reach, i0, j0);
  cm->worldToMapEnforceBounds(x0 + reach, y0 + reach, i1, j1);
  for (int j = j0; j <= j1; ++j) {
    for (int i = i0; i <= i1; ++i) {
      if (cm->getCost(i, j) != LETHAL_OBSTACLE) {continue;}
      double wx, wy;
      cm->mapToWorld(i, j, wx, wy);
      cells.push_back({(wx - x0) * c + (wy - y0) * s, -(wx - x0) * s + (wy - y0) * c});
    }
  }
  auto inside = [&](const std::vector<Point2> & poly, double d) {  // lethal cells in the footprint
      int n = 0;
      for (const auto & q : cells) {
        const double px = q.x - d;
        bool in = false;
        for (size_t a = 0, b = poly.size() - 1; a < poly.size(); b = a++) {
          if ((poly[a].y > q.y) != (poly[b].y > q.y) &&
            px < (poly[b].x - poly[a].x) * (q.y - poly[a].y) / (poly[b].y - poly[a].y) + poly[a].x) {in = !in;}
        }
        n += in;
      }
      return n;
    };
  if (inside(body_, 0.0) > 0) {return {};}  // the robot itself overlaps an obstacle: not judged here

  std::vector<std::pair<double, double>> found;  // distance to the first free start, move
  for (const double dir : {-1.0, 1.0}) {
    // An obstacle already within the padding may be left, not approached: its cells never increase.
    int pad = inside(padded_, 0.0);
    double first = -1.0, last = 0.0;
    for (double d = step; d <= escape_max_distance_ + escape_margin_ + 1e-9; d += step) {
      const int now = inside(padded_, dir * d);
      if (inside(body_, dir * d) > 0 || now > pad) {break;}
      pad = now;
      if (!free(dir * d)) {
        if (first >= 0.0) {break;}
        continue;
      }
      if (first < 0.0) {
        if (d > escape_max_distance_) {break;}
        first = d;
      }
      last = d;
      if (d >= first + escape_margin_) {break;}  // clear of the edge, so noise does not trap it again
    }
    if (first >= 0.0) {found.push_back({first, dir * last});}
  }
  std::sort(found.begin(), found.end());
  std::vector<double> moves;
  for (const auto & f : found) {moves.push_back(f.second);}
  return moves;
}

// Way out of a start inside the planning radius (2026-12-22). The inner planner plans for a circle
// (global costmap robot_radius, 0.21 m) and refuses a start with an obstacle inside it ("Start
// occupied"), but base_link sits 0.10 m from the front, so the robot can stand clear of an obstacle
// that is inside the circle; stop_before_overlap parks it by the real footprint, too. On 12-22 it
// stopped short of the dog bowl with cells 0.17 m from its centre and refused every goal after that,
// "move back" included. Now the plan starts with the shortest straight move, back or forth, along
// which the real footprint stays clear and that ends outside the circle; the rest is planned from there.
nav_msgs::msg::Path FootprintRepairPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  try {
    return planFrom(start, goal, cancel_checker);
  } catch (const nav2_core::StartOccupied &) {
    if (!escape_start_) {throw;}
    const double yaw = tf2::getYaw(start.pose.orientation);
    const double step = costmap_ros_->getCostmap()->getResolution();
    for (const double move : escapeMoves(start)) {
      geometry_msgs::msg::PoseStamped from = start;
      from.pose.position.x += move * std::cos(yaw);
      from.pose.position.y += move * std::sin(yaw);
      nav_msgs::msg::Path rest;
      try {
        rest = planFrom(from, goal, cancel_checker);
      } catch (const nav2_core::PlannerCancelled &) {
        throw;
      } catch (const nav2_core::PlannerException & e) {
        RCLCPP_INFO(
          logger_, "%s: start occupied, no plan after moving %.2f m: %s", name_.c_str(), move, e.what());
        continue;
      }
      if (rest.poses.empty()) {continue;}
      nav_msgs::msg::Path path;
      path.header = rest.header;
      const double heading = move < 0.0 ? yaw + M_PI : yaw;  // path tangent, as the inner planner's poses
      const int n = std::max(1, static_cast<int>(std::ceil(std::abs(move) / step)));
      for (int k = 0; k < n; ++k) {
        geometry_msgs::msg::PoseStamped ps = start;
        ps.header = rest.header;
        ps.pose.position.x += move * k / n * std::cos(yaw);
        ps.pose.position.y += move * k / n * std::sin(yaw);
        ps.pose.orientation.x = ps.pose.orientation.y = 0.0;
        ps.pose.orientation.z = std::sin(heading / 2.0);
        ps.pose.orientation.w = std::cos(heading / 2.0);
        path.poses.push_back(ps);
      }
      path.poses.insert(path.poses.end(), rest.poses.begin(), rest.poses.end());
      RCLCPP_INFO(
        logger_, "%s: start occupied for the planning radius, footprint clear: %.2f m straight %s first",
        name_.c_str(), std::abs(move), move < 0.0 ? "back" : "ahead");
      return path;
    }
    throw;
  }
}

nav_msgs::msg::Path FootprintRepairPlanner::planFrom(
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
  blocked_.clear();
  Repaired first = repairPlan(path, start, "");
  if (!reroute_ || first.stats.worst_after >= -reroute_overlap_) {return first.path;}

  // Reroute around a pinch (2026-12-20). The inner planner plans for a circle (robot_radius), so it
  // takes gaps the rectangular footprint cannot pass; where the repair cannot clear such a stretch,
  // the plan used to be kept overlapping. The controller then could not follow it, the BT replanned,
  // and the plans flip-flopped between that squeeze, failures and other routes; on the 12-20 drive
  // home past the oven (a 0.45 m gap, -0.07 m) the robot reversed 22 times in a minute. Now the
  // overlapping poses are blocked in the planning costmap (lethal discs, start and goal kept free)
  // and the inner planner runs again; the costmap lock is held throughout (recursive, the inner
  // planner takes it too), so no costmap update sees or undoes the block, and every cell is
  // restored before returning. A new route is taken when its footprint overlaps less than
  // reroute_overlap and it is at most reroute_max_length_ratio times as long; otherwise the first
  // plan is returned as before.
  nav2_costmap_2d::Costmap2D * cm = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cm->getMutex()));
  const double res = cm->getResolution();
  const double base_len = pathLength(first.path);
  const double keep_free = reroute_block_radius_ + 2.0 * res;
  unsigned char * data = cm->getCharMap();
  const unsigned int sx = cm->getSizeInCellsX(), sy = cm->getSizeInCellsY();
  auto blockAround = [&](const Repaired & r) {
      int discs = 0;
      const int rc = static_cast<int>(std::ceil(reroute_block_radius_ / res));
      for (size_t k = 0; k < r.path.poses.size(); ++k) {
        if (r.clearance[k] >= -reroute_overlap_) {continue;}
        const double x = r.path.poses[k].pose.position.x, y = r.path.poses[k].pose.position.y;
        if (std::hypot(x - start.pose.position.x, y - start.pose.position.y) < keep_free ||
          std::hypot(x - goal.pose.position.x, y - goal.pose.position.y) < keep_free) {continue;}
        unsigned int mx, my;
        if (!cm->worldToMap(x, y, mx, my)) {continue;}
        ++discs;
        for (int dj = -rc; dj <= rc; ++dj) {
          for (int di = -rc; di <= rc; ++di) {
            if (std::hypot(di, dj) * res > reroute_block_radius_) {continue;}
            const int i = static_cast<int>(mx) + di, j = static_cast<int>(my) + dj;
            if (i < 0 || j < 0 || i >= static_cast<int>(sx) || j >= static_cast<int>(sy)) {continue;}
            const size_t idx = static_cast<size_t>(j) * sx + i;
            if (blocked_.emplace(idx, data[idx]).second) {data[idx] = nav2_costmap_2d::LETHAL_OBSTACLE;}
          }
        }
      }
      return discs;
    };
  auto restore = [&]() {
      for (const auto & b : blocked_) {data[b.first] = b.second;}
      blocked_.clear();
    };

  Repaired cur = first;
  const Repaired * taken = nullptr;
  Repaired alt_r;
  std::string why = "no other route";
  for (int attempt = 0; attempt < reroute_attempts_; ++attempt) {
    if (blockAround(cur) == 0) {why = "overlap at the start or goal"; break;}
    nav_msgs::msg::Path alt;
    try {
      alt = inner_->createPlan(start, goal, cancel_checker);
    } catch (const std::exception & e) {
      why = std::string("no other route (") + e.what() + ")";
      break;
    }
    if (alt.poses.size() < 3) {break;}
    const double len = pathLength(alt);
    if (len > reroute_max_length_ratio_ * base_len) {
      char b[96];
      std::snprintf(b, sizeof(b), "other route too long (%.1f m against %.1f m)", len, base_len);
      why = b;
      break;
    }
    alt_r = repairPlan(alt, start, " of the reroute");
    if (alt_r.stats.worst_after >= -reroute_overlap_) {taken = &alt_r; break;}
    cur = alt_r;
    why = "other routes overlap too";
  }
  restore();
  if (taken) {
    RCLCPP_INFO(
      logger_, "%s: rerouted around a pinch (worst clearance %s): new route %.2f m (was %.2f m), worst "
      "clearance %s", name_.c_str(), clearanceText(first.stats.worst_after).c_str(), pathLength(taken->path),
      base_len, clearanceText(taken->stats.worst_after).c_str());
    return taken->path;
  }
  RCLCPP_INFO(
    logger_, "%s: pinch (worst clearance %s) kept: %s", name_.c_str(),
    clearanceText(first.stats.worst_after).c_str(), why.c_str());
  return first.path;
}

}  // namespace jeeves_footprint_repair_planner

PLUGINLIB_EXPORT_CLASS(jeeves_footprint_repair_planner::FootprintRepairPlanner, nav2_core::GlobalPlanner)
