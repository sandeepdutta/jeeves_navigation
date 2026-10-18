// Copyright (c) 2018 Intel Corporation
// Copyright (c) 2018 Simbe Robotics
// Copyright (c) 2019 Samsung Research America
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Navigation Strategy based on:
// Brock, O. and Oussama K. (1999). High-Speed Navigation Using
// the Global Dynamic Window Approach. IEEE.
// https://cs.stanford.edu/group/manips/publications/pdfs/Brock_1999_ICRA.pdf

// #define BENCHMARK_TESTING

#include "jeeves_navfn_planner/navfn_planner.hpp"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/duration.hpp"
#include "jeeves_navfn_planner/navfn.hpp"
#include "nav2_util/costmap.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

using namespace std::chrono_literals;
using namespace std::chrono;  // NOLINT
using nav2_util::declare_parameter_if_not_declared;
using rcl_interfaces::msg::ParameterType;
using std::placeholders::_1;

namespace jeeves_navfn_planner
{

NavfnPlanner::NavfnPlanner()
: tf_(nullptr), costmap_(nullptr)
{
}

NavfnPlanner::~NavfnPlanner()
{
	RCLCPP_INFO(
		logger_, "Destroying plugin %s of type NavfnPlanner",
		name_.c_str());
}

void
NavfnPlanner::configure(
	const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
	std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
	std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  tf_ = tf;
  name_ = name;
  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();

  node_ = parent;
  auto node = parent.lock();
  clock_ = node->get_clock();
  logger_ = node->get_logger();

  RCLCPP_INFO(
    logger_, "Configuring plugin %s of type NavfnPlanner",
    name_.c_str());

  // Initialize parameters
  // Declare this plugin's parameters
  declare_parameter_if_not_declared(node, name + ".tolerance", rclcpp::ParameterValue(0.5));
  node->get_parameter(name + ".tolerance", tolerance_);
  declare_parameter_if_not_declared(node, name + ".use_astar", rclcpp::ParameterValue(false));
  node->get_parameter(name + ".use_astar", use_astar_);
  declare_parameter_if_not_declared(node, name + ".allow_unknown", rclcpp::ParameterValue(true));
  node->get_parameter(name + ".allow_unknown", allow_unknown_);
  declare_parameter_if_not_declared(
    node, name + ".use_final_approach_orientation", rclcpp::ParameterValue(false));
  node->get_parameter(name + ".use_final_approach_orientation", use_final_approach_orientation_);
  declare_parameter_if_not_declared(node, name + ".robot_radius", rclcpp::ParameterValue(0.25));
  node->get_parameter(name + ".robot_radius", robot_radius_);
  declare_parameter_if_not_declared(
    node, name + ".robot_radius_factor", rclcpp::ParameterValue(1.25));
  node->get_parameter(name + ".robot_radius_factor", robot_radius_factor_);
  declare_parameter_if_not_declared(node, name + ".use_path_cache", rclcpp::ParameterValue(true));
  node->get_parameter(name + ".use_path_cache", use_path_cache_);
  declare_parameter_if_not_declared(node, name + ".recompute_radius", rclcpp::ParameterValue(0.5));
  node->get_parameter(name + ".recompute_radius", recompute_radius_);

  // Create a planner based on the new costmap size
  planner_ = std::make_unique<NavFn>(
    costmap_->getSizeInCellsX(),
    costmap_->getSizeInCellsY());
}

void
NavfnPlanner::activate()
{
  // Compute clearing distance and cells
  clearing_distance_ = robot_radius_ * robot_radius_factor_;
  double resolution = costmap_->getResolution();
  clear_cells_ = std::max(1u, static_cast<unsigned int>(
    std::ceil(clearing_distance_ / resolution)));

  RCLCPP_INFO(
    logger_, "Activating plugin %s of type NavfnPlanner. "
    "Robot radius: %.3f m, factor: %.2f, clearing distance: %.3f m (%u cells)",
    name_.c_str(), robot_radius_, robot_radius_factor_, clearing_distance_, clear_cells_);
  // Add callback for dynamic parameters
  auto node = node_.lock();
  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(&NavfnPlanner::dynamicParametersCallback, this, _1));
}

void
NavfnPlanner::deactivate()
{
  RCLCPP_INFO(
    logger_, "Deactivating plugin %s of type NavfnPlanner",
    name_.c_str());
  dyn_params_handler_.reset();
}

void
NavfnPlanner::cleanup()
{
  RCLCPP_INFO(
    logger_, "Cleaning up plugin %s of type NavfnPlanner",
    name_.c_str());
  planner_.reset();
}

nav_msgs::msg::Path NavfnPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
#ifdef BENCHMARK_TESTING
	steady_clock::time_point a = steady_clock::now();
#endif

	// Update planner based on the new costmap size
	if (isPlannerOutOfDate()) {
    	planner_->setNavArr(
      		costmap_->getSizeInCellsX(),
      		costmap_->getSizeInCellsY());
	}

	nav_msgs::msg::Path path;

	// Corner case of the start(x,y) = goal(x,y)
	if (start.pose.position.x == goal.pose.position.x &&
    	start.pose.position.y == goal.pose.position.y) {

    	unsigned int mx, my;
    	costmap_->worldToMap(start.pose.position.x, start.pose.position.y, mx, my);
    	if (costmap_->getCost(mx, my) == nav2_costmap_2d::LETHAL_OBSTACLE) {
      		RCLCPP_WARN(logger_, "Failed to create a unique pose path because of obstacles");
      	return path;
    	}

    	path.header.stamp = clock_->now();
    	path.header.frame_id = global_frame_;
    	geometry_msgs::msg::PoseStamped pose;
    	pose.header = path.header;
    	pose.pose.position.z = 0.0;

    	pose.pose = start.pose;
    	// if we have a different start and goal orientation, set the unique path pose to the goal
    	// orientation, unless use_final_approach_orientation=true where we need it to be the start
    	// orientation to avoid movement from the local planner
    	if (start.pose.orientation != goal.pose.orientation && !use_final_approach_orientation_) {
    	  pose.pose.orientation = goal.pose.orientation;
    	}
    	path.poses.push_back(pose);
    	return path;
	}

	// Try to reuse cached path if goal is the same and path is still valid
	if (use_path_cache_ && last_plan_ && isGoalSame(goal.pose, last_plan_->cached_goal)) {
		RCLCPP_DEBUG(logger_, "Goal is the same as cached goal (%.2f, %.2f). Checking if cached path is valid.",
			goal.pose.position.x, goal.pose.position.y);

		if (isPathStillValid(last_plan_->cached_path)) {
			RCLCPP_DEBUG(logger_, "Cached path is valid. Reusing it.");
			// Truncate cached path to find recomputation point
			path = last_plan_->cached_path;
			geometry_msgs::msg::Pose recompute_goal;
			bool needs_recomputation = truncatePathToCurrentPosition(start.pose, path, recompute_goal);

			if (needs_recomputation) {
				// Compute fresh plan from current position to recomputation point
				nav_msgs::msg::Path local_plan;
				if (makePlan(start.pose, recompute_goal, tolerance_, cancel_checker, local_plan)) {
					RCLCPP_DEBUG(logger_, "Combining local plan with cached path: "
						"Local: %zu waypoints, Cached: %zu waypoints",
						local_plan.poses.size(), path.poses.size());

					// Join local plan with remaining cached path
					// Skip the last waypoint of local plan if it's the same as first cached waypoint
					size_t start_idx = 0;
					if (!local_plan.poses.empty() && !path.poses.empty()) {
						double dx = local_plan.poses.back().pose.position.x - path.poses[0].pose.position.x;
						double dy = local_plan.poses.back().pose.position.y - path.poses[0].pose.position.y;
						if (std::sqrt(dx*dx + dy*dy) < 0.05) {
							start_idx = 1;  // Skip duplicate waypoint
						}
					}

					// Combine paths
					local_plan.poses.insert(local_plan.poses.end(),
						path.poses.begin() + start_idx, path.poses.end());
					path = local_plan;
				} else {
					// Local plan failed - recompute full path to goal as fallback
					RCLCPP_WARN(logger_, "Failed to compute local plan to recomputation point, "
						"falling back to full path recomputation");
					if (makePlan(start.pose, goal.pose, tolerance_, cancel_checker, path)) {
						RCLCPP_INFO(logger_, "Full path recomputation succeeded: %zu waypoints",
							path.poses.size());
					} else {
						RCLCPP_WARN(logger_, "Full path recomputation also failed");
					}
				}
			}

			// Update cache with processed path for future reuse
			last_plan_->cached_path = path;
			return path;
		} else {
			RCLCPP_DEBUG(logger_, "Cached path is blocked. Replanning.");
		}
	}

	if (!makePlan(start.pose, goal.pose, tolerance_, cancel_checker, path)) {
    	RCLCPP_WARN(
      		logger_, "%s: failed to create plan with "
      		"tolerance %.2f.", name_.c_str(), tolerance_);
	}


	if (use_path_cache_ && !path.poses.empty()) {
		// Cache successful plan for potential reuse
		RCLCPP_DEBUG(logger_, "New plan generated with %zu waypoints. Caching for future reuse.", path.poses.size());
		last_plan_ = CachedPlan{goal.pose, path};
	}


#ifdef BENCHMARK_TESTING
	steady_clock::time_point b = steady_clock::now();
	duration<double> time_span = duration_cast<duration<double>>(b - a);
	std::cout << "It took " << time_span.count() * 1000 << std::endl;
#endif

	return path;
}

bool
NavfnPlanner::isPlannerOutOfDate()
{
  if (!planner_.get() ||
    planner_->nx != static_cast<int>(costmap_->getSizeInCellsX()) ||
    planner_->ny != static_cast<int>(costmap_->getSizeInCellsY()))
  {
    return true;
  }
  return false;
}

bool
NavfnPlanner::makePlan(
	const geometry_msgs::msg::Pose & start,
	const geometry_msgs::msg::Pose & goal, double tolerance,
	std::function<bool()> cancel_checker,
	nav_msgs::msg::Path & plan)
{
	// clear the plan, just in case
	plan.poses.clear();

	plan.header.stamp = clock_->now();
	plan.header.frame_id = global_frame_;

	double wx = start.position.x;
	double wy = start.position.y;

	RCLCPP_DEBUG(
		logger_, "Making plan from (%.2f,%.2f) to (%.2f,%.2f)",
		start.position.x, start.position.y, goal.position.x, goal.position.y);

	unsigned int mx, my;
	if (!worldToMap(wx, wy, mx, my)) {
		RCLCPP_WARN(
				logger_,
				"Cannot create a plan: the robot's start position is off the global"
				" costmap. Planning will always fail, are you sure"
				" the robot has been properly localized?");
		return false;
	}

	// clear the starting cell within the costmap because we know it can't be an obstacle
	clearRobotCell(mx, my);

	std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));

	// make sure to resize the underlying array that Navfn uses
	planner_->setNavArr(
    	costmap_->getSizeInCellsX(),
    	costmap_->getSizeInCellsY());

	planner_->setCostmap(costmap_->getCharMap(), true, allow_unknown_);

	lock.unlock();

	int map_start[2];
	map_start[0] = mx;
	map_start[1] = my;

	wx = goal.position.x;
	wy = goal.position.y;

	if (!worldToMap(wx, wy, mx, my)) {
    	RCLCPP_WARN(
      		logger_,
      		"The goal sent to the planner is off the global costmap."
      		" Planning will always fail to this goal.");
    	return false;
	}

	int map_goal[2];
	map_goal[0] = mx;
	map_goal[1] = my;

	planner_->setStart(map_goal);
	planner_->setGoal(map_start);
	if (use_astar_) {
    	planner_->calcNavFnAstar(cancel_checker);
	} else {
    	planner_->calcNavFnDijkstra(cancel_checker, true);
	}

	double resolution = costmap_->getResolution();
	geometry_msgs::msg::Pose p, best_pose;

	bool found_legal = false;

	p = goal;
	double potential = getPointPotential(p.position);
	if (potential < POT_HIGH) {
    	// Goal is reachable by itself
    	best_pose = p;
    	found_legal = true;
	} else {
    	// Goal is not reachable. Trying to find nearest to the goal
    	// reachable point within its tolerance region
    	double best_sdist = std::numeric_limits<double>::max();

    	p.position.y = goal.position.y - tolerance;
    	while (p.position.y <= goal.position.y + tolerance) {
    	  	p.position.x = goal.position.x - tolerance;
    	  	while (p.position.x <= goal.position.x + tolerance) {
    	  	  	potential = getPointPotential(p.position);
    	  	  	double sdist = squared_distance(p, goal);
    	  	  	if (potential < POT_HIGH && sdist < best_sdist) {
    	  	    	best_sdist = sdist;
    	  	    	best_pose = p;
    	  	    	found_legal = true;
    	  	  	}
    	  	  	p.position.x += resolution;
    	  	}
    	  	p.position.y += resolution;
    	}
	}

	if (found_legal) {
    	// extract the plan
    	if (getPlanFromPotential(best_pose, plan)) {
      		smoothApproachToGoal(best_pose, plan);

      		// If use_final_approach_orientation=true, interpolate the last pose orientation from the
      		// previous pose to set the orientation to the 'final approach' orientation of the robot so
      		// it does not rotate.
      		// And deal with corner case of plan of length 1
      		if (use_final_approach_orientation_) {
      		  	size_t plan_size = plan.poses.size();
      		  	if (plan_size == 1) {
      		    	plan.poses.back().pose.orientation = start.orientation;
      		  	} else if (plan_size > 1) {
      		    	double dx, dy, theta;
      		    	auto last_pose = plan.poses.back().pose.position;
      		    	auto approach_pose = plan.poses[plan_size - 2].pose.position;
      		    	// Deal with the case of NavFn producing a path with two equal last poses
      		    	if (std::abs(last_pose.x - approach_pose.x) < 0.0001 &&
      		    	  std::abs(last_pose.y - approach_pose.y) < 0.0001 && plan_size > 2)
      		    	{
      		    	  approach_pose = plan.poses[plan_size - 3].pose.position;
      		    	}
      		    	dx = last_pose.x - approach_pose.x;
      		    	dy = last_pose.y - approach_pose.y;
      		    	theta = atan2(dy, dx);
      		    	plan.poses.back().pose.orientation =
      		    	  nav2_util::geometry_utils::orientationAroundZAxis(theta);
      		  	}
      		}
    	} else {
      		RCLCPP_ERROR(
        		logger_,
        		"Failed to create a plan from potential when a legal"
        		" potential was found. This shouldn't happen.");
    	}
	}

	return !plan.poses.empty();
}

void
NavfnPlanner::smoothApproachToGoal(
  const geometry_msgs::msg::Pose & goal,
  nav_msgs::msg::Path & plan)
{
	// Replace the last pose of the computed path if it's actually further away
	// to the second to last pose than the goal pose.
	if (plan.poses.size() >= 2) {
		auto second_to_last_pose = plan.poses.end()[-2];
		auto last_pose = plan.poses.back();
		if (
				squared_distance(last_pose.pose, second_to_last_pose.pose) >
				squared_distance(goal, second_to_last_pose.pose))
		{
				plan.poses.back().pose = goal;
				return;
		}
	}
	geometry_msgs::msg::PoseStamped goal_copy;
	goal_copy.pose = goal;
	goal_copy.header = plan.header;
	plan.poses.push_back(goal_copy);
}

bool
NavfnPlanner::getPlanFromPotential(
	const geometry_msgs::msg::Pose & goal,
	nav_msgs::msg::Path & plan)
{
	// clear the plan, just in case
	plan.poses.clear();

	// Goal should be in global frame
	double wx = goal.position.x;
	double wy = goal.position.y;

	// the potential has already been computed, so we won't update our copy of the costmap
	unsigned int mx, my;
	if (!worldToMap(wx, wy, mx, my)) {
		RCLCPP_WARN(
			logger_,
			"The goal sent to the navfn planner is off the global costmap."
			" Planning will always fail to this goal.");
		return false;
	}

	int map_goal[2];
	map_goal[0] = mx;
	map_goal[1] = my;

	planner_->setStart(map_goal);

	const int & max_cycles = (costmap_->getSizeInCellsX() >= costmap_->getSizeInCellsY()) ?
		(costmap_->getSizeInCellsX() * 4) : (costmap_->getSizeInCellsY() * 4);

	int path_len = planner_->calcPath(max_cycles);
	if (path_len == 0) {
		return false;
	}

	auto cost = planner_->getLastPathCost();
	RCLCPP_DEBUG(
		logger_,
		"Path found, %d steps, %f cost\n", path_len, cost);

	// extract the plan
	float * x = planner_->getPathX();
	float * y = planner_->getPathY();
	int len = planner_->getPathLen();

	for (int i = len - 1; i >= 0; --i) {
		// convert the plan to world coordinates
		double world_x, world_y;
		mapToWorld(x[i], y[i], world_x, world_y);

		geometry_msgs::msg::PoseStamped pose;
		pose.header = plan.header;
		pose.pose.position.x = world_x;
		pose.pose.position.y = world_y;
		pose.pose.position.z = 0.0;
		pose.pose.orientation.x = 0.0;
		pose.pose.orientation.y = 0.0;
		pose.pose.orientation.z = 0.0;
		pose.pose.orientation.w = 1.0;
		plan.poses.push_back(pose);
	}

	return !plan.poses.empty();
}

double
NavfnPlanner::getPointPotential(const geometry_msgs::msg::Point & world_point)
{
	unsigned int mx, my;
	if (!worldToMap(world_point.x, world_point.y, mx, my)) {
    	return std::numeric_limits<double>::max();
	}

	unsigned int index = my * planner_->nx + mx;
	return planner_->potarr[index];
}

bool
NavfnPlanner::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my)
{
	if (wx < costmap_->getOriginX() || wy < costmap_->getOriginY()) {
    	return false;
	}

	mx = static_cast<int>(
    	std::round((wx - costmap_->getOriginX()) / costmap_->getResolution()));
	my = static_cast<int>(
    	std::round((wy - costmap_->getOriginY()) / costmap_->getResolution()));

	if (mx < costmap_->getSizeInCellsX() && my < costmap_->getSizeInCellsY()) {
    	return true;
	}

	RCLCPP_ERROR(
    	logger_,
    	"worldToMap failed: mx,my: %d,%d, size_x,size_y: %d,%d", mx, my,
    	costmap_->getSizeInCellsX(), costmap_->getSizeInCellsY());

	return false;
}

void
NavfnPlanner::mapToWorld(double mx, double my, double & wx, double & wy)
{
	wx = costmap_->getOriginX() + mx * costmap_->getResolution();
	wy = costmap_->getOriginY() + my * costmap_->getResolution();
}

void
NavfnPlanner::clearRobotCell(unsigned int mx, unsigned int my)
{
	// Clear cells within pre-computed clearing distance from current location
	double resolution = costmap_->getResolution();

	// Iterate through all cells within the clearing radius
	for (unsigned int i = (mx > clear_cells_) ? (mx - clear_cells_) : 0;
		i <= std::min(mx + clear_cells_, costmap_->getSizeInCellsX() - 1); ++i) {
		for (unsigned int j = (my > clear_cells_) ? (my - clear_cells_) : 0;
				j <= std::min(my + clear_cells_, costmap_->getSizeInCellsY() - 1); ++j) {
				// Calculate distance from robot center
				double dx = static_cast<int>(i) - static_cast<int>(mx);
				double dy = static_cast<int>(j) - static_cast<int>(my);
				double distance = std::sqrt(dx * dx + dy * dy) * resolution;
				if (distance <= clearing_distance_) {
					costmap_->setCost(i, j, nav2_costmap_2d::FREE_SPACE);
				}
		}
	}
}

rcl_interfaces::msg::SetParametersResult
NavfnPlanner::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters)
{
	rcl_interfaces::msg::SetParametersResult result;
	bool clearing_distance_updated = false;

	for (auto parameter : parameters) {
		const auto & type = parameter.get_type();
		const auto & name = parameter.get_name();

		if (type == ParameterType::PARAMETER_DOUBLE) {
				if (name == name_ + ".tolerance") {
					tolerance_ = parameter.as_double();
				} else if (name == name_ + ".robot_radius") {
						robot_radius_ = parameter.as_double();
						clearing_distance_updated = true;
				} else if (name == name_ + ".robot_radius_factor") {
						robot_radius_factor_ = parameter.as_double();
						clearing_distance_updated = true;
				} else if (name == name_ + ".recompute_radius") {
						recompute_radius_ = parameter.as_double();
						RCLCPP_INFO(logger_, "Recompute radius updated to %.3f m", recompute_radius_);
				}
		} else if (type == ParameterType::PARAMETER_BOOL) {
				if (name == name_ + ".use_astar") {
						use_astar_ = parameter.as_bool();
				} else if (name == name_ + ".allow_unknown") {
						allow_unknown_ = parameter.as_bool();
				} else if (name == name_ + ".use_final_approach_orientation") {
						use_final_approach_orientation_ = parameter.as_bool();
				} else if (name == name_ + ".use_path_cache") {
						use_path_cache_ = parameter.as_bool();
						RCLCPP_INFO(logger_, "Path cache %s", use_path_cache_ ? "enabled" : "disabled");
				}
		}
	}

	if (clearing_distance_updated) {
		clearing_distance_ = robot_radius_ * robot_radius_factor_;
		double resolution = costmap_->getResolution();
		clear_cells_ = std::max(1u, static_cast<unsigned int>(
				std::ceil(clearing_distance_ / resolution)));
		RCLCPP_INFO(
				logger_, "Updated clearing distance to %.3f m (%u cells) "
				"(radius: %.3f m, factor: %.2f)",
				clearing_distance_, clear_cells_, robot_radius_, robot_radius_factor_);
	}

	result.successful = true;
	return result;
}

bool
NavfnPlanner::isGoalSame(
	const geometry_msgs::msg::Pose & goal1,
	const geometry_msgs::msg::Pose & goal2)
{
	double dx = goal1.position.x - goal2.position.x;
	double dy = goal1.position.y - goal2.position.y;
	double distance_sq = dx * dx + dy * dy;
	double tolerance_sq = GOAL_TOLERANCE * GOAL_TOLERANCE;

	return distance_sq < tolerance_sq;
}

bool
NavfnPlanner::isPathStillValid(const nav_msgs::msg::Path & path)
{
	for (const auto & pose : path.poses) {
		unsigned int mx, my;
		if (!worldToMap(pose.pose.position.x, pose.pose.position.y, mx, my)) {
			RCLCPP_DEBUG(
				logger_, "Path validation failed: waypoint (%.2f, %.2f) is off the costmap",
				pose.pose.position.x, pose.pose.position.y);
			return false;
		}

		unsigned char cost = costmap_->getCost(mx, my);
		if (cost >= nav2_costmap_2d::LETHAL_OBSTACLE) {
			RCLCPP_DEBUG(
				logger_, "Path validation failed: waypoint (%.2f, %.2f) has cost %d (obstacle)",
				pose.pose.position.x, pose.pose.position.y, cost);
			return false;
		}
	}

	return true;
}

bool
NavfnPlanner::truncatePathToCurrentPosition(
	const geometry_msgs::msg::Pose & current_pose,
	nav_msgs::msg::Path & path,
	geometry_msgs::msg::Pose & truncation_pose)
{
	if (path.poses.empty()) {
		return false;
	}

	// Start from goal and work backwards to find the first waypoint beyond recompute_radius
	// that is still collision-free. Returns the truncation point for recomputation.
	int truncate_idx = -1;
	int recompute_point_idx = -1;

	for (int i = static_cast<int>(path.poses.size()) - 1; i >= 0; --i) {

		// Check distance to current position
		double dx = path.poses[i].pose.position.x - current_pose.position.x;
		double dy = path.poses[i].pose.position.y - current_pose.position.y;
		double dist = std::sqrt(dx * dx + dy * dy);

		if (dist <= recompute_radius_) {
			// Found a valid waypoint within recompute radius
			truncate_idx = i;
			RCLCPP_DEBUG(
				logger_, "Truncating path: found valid waypoint at index %d "
				"within recompute radius (%.2f m) at (%.2f, %.2f). Robot at (%.2f, %.2f)",
				truncate_idx, dist,
				path.poses[i].pose.position.x, path.poses[i].pose.position.y,
				current_pose.position.x, current_pose.position.y);
			break;
		} else if (recompute_point_idx < 0) {
			// First waypoint beyond recompute radius - this is the recomputation target
			recompute_point_idx = i;
		}
	}

	// If no waypoint beyond recompute radius, entire path is within radius - no recomputation needed
	if (recompute_point_idx < 0) {
		RCLCPP_DEBUG(logger_, "Entire cached path is within recompute radius, using cached path as-is");
		return false;
	}

	// Set the truncation pose - this is where we'll recompute to
	truncation_pose = path.poses[truncate_idx].pose;

	// Remove all waypoints up to the recomputation point (keep the rest)
	if (truncate_idx > 0) {
		path.poses.erase(path.poses.begin(), path.poses.begin() + truncate_idx);
		RCLCPP_DEBUG(
			logger_, "Removed %d waypoints first waypoint %d before recomputation point at (%.2f, %.2f)",
			truncate_idx, recompute_point_idx,
			truncation_pose.position.x, truncation_pose.position.y);
	}

	return true;
}

}  // namespace jeeves_navfn_planner

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(jeeves_navfn_planner::NavfnPlanner, nav2_core::GlobalPlanner)
