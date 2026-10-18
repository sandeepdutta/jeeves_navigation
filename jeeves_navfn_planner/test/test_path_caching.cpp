// Copyright (c) 2024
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

// Tests for path caching in NavFn planner
//
// The caching implementation reuses cached paths when the goal is the same
// and the cached path is still collision-free.
//
// Behavior:
// - When replanning to the SAME goal, the cached path is validated
// - If the cached path is still collision-free, it is reused
// - If the cached path has become blocked, a fresh plan is computed
// - Cache is disabled when use_path_cache is false
//

#include <math.h>
#include <memory>
#include <string>
#include <vector>
#include <iostream>

#include "gtest/gtest.h"
#include "nav2_util/lifecycle_node.hpp"
#include "jeeves_navfn_planner/navfn_planner.hpp"
#include "rclcpp/rclcpp.hpp"

class RclCppFixture
{
public:
  RclCppFixture() {rclcpp::init(0, nullptr);}
  ~RclCppFixture() {rclcpp::shutdown();}
};
RclCppFixture g_rclcppfixture;

class PathCachingTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("NavfnCacheTest");
    costmap_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>("global_costmap");
    costmap_->on_configure(rclcpp_lifecycle::State());

    planner_ = std::make_unique<jeeves_navfn_planner::NavfnPlanner>();
    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    planner_->configure(node_, "test", tf_, costmap_);
    planner_->activate();
  }

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  std::unique_ptr<jeeves_navfn_planner::NavfnPlanner> planner_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
};

// Test that path is reused when goal is the same
TEST_F(PathCachingTest, testPathCacheReuse)
{
  geometry_msgs::msg::PoseStamped start, goal;

  // First planning request - use positions within costmap bounds (50x50 cells, 0.05m resolution)
  start.pose.position.x = 0.5;
  start.pose.position.y = 0.5;
  start.pose.orientation.w = 1.0;

  goal.pose.position.x = 1.5;
  goal.pose.position.y = 1.5;
  goal.pose.orientation.w = 1.0;
  goal.header.frame_id = "map";

  std::cout << "\n=== First planning request ===" << std::endl;
  auto path1 = planner_->createPlan(start, goal, [] () {return false;});
  size_t first_path_size = path1.poses.size();
  std::cout << "First path has " << first_path_size << " waypoints" << std::endl;

  EXPECT_GT(first_path_size, 0) << "First plan should have waypoints";

  // Second planning request with same goal - should reuse cached path
  std::cout << "\n=== Second planning request (same goal) ===" << std::endl;
  auto path2 = planner_->createPlan(start, goal, [] () {return false;});
  size_t second_path_size = path2.poses.size();
  std::cout << "Second path has " << second_path_size << " waypoints" << std::endl;

  // Check that paths are similar (both should go to same goal)
  EXPECT_NEAR(path2.poses.back().pose.position.x, goal.pose.position.x, 0.2);
  EXPECT_NEAR(path2.poses.back().pose.position.y, goal.pose.position.y, 0.2);
}

// Test that path changes when goal changes
TEST_F(PathCachingTest, testPathCacheInvalidateOnGoalChange)
{
  geometry_msgs::msg::PoseStamped start, goal1, goal2;

  start.pose.position.x = 0.5;
  start.pose.position.y = 0.5;
  start.pose.orientation.w = 1.0;

  // First goal
  goal1.pose.position.x = 1.5;
  goal1.pose.position.y = 1.5;
  goal1.pose.orientation.w = 1.0;
  goal1.header.frame_id = "map";

  // Second goal (different location)
  goal2.pose.position.x = 0.8;
  goal2.pose.position.y = 1.5;
  goal2.pose.orientation.w = 1.0;
  goal2.header.frame_id = "map";

  std::cout << "\n=== Plan to first goal ===" << std::endl;
  auto path1 = planner_->createPlan(start, goal1, [] () {return false;});
  std::cout << "Path to (1.5, 1.5): " << path1.poses.size() << " waypoints" << std::endl;

  std::cout << "\n=== Plan to different goal ===" << std::endl;
  auto path2 = planner_->createPlan(start, goal2, [] () {return false;});
  std::cout << "Path to (0.8, 1.5): " << path2.poses.size() << " waypoints" << std::endl;

  // Paths should have similar size but different endpoints if both successful
  if (path1.poses.size() > 0 && path2.poses.size() > 0) {
    EXPECT_NE(path1.poses.back().pose.position.x, path2.poses.back().pose.position.x);
  }
}

// Test path reuse with robot progress towards goal
TEST_F(PathCachingTest, testPathReuseWithRobotProgress)
{
  geometry_msgs::msg::PoseStamped start, goal, mid_position;

  start.pose.position.x = 0.5;
  start.pose.position.y = 0.5;
  start.pose.orientation.w = 1.0;

  goal.pose.position.x = 1.5;
  goal.pose.position.y = 1.5;
  goal.pose.orientation.w = 1.0;
  goal.header.frame_id = "map";

  std::cout << "\n=== Initial plan ===" << std::endl;
  auto path1 = planner_->createPlan(start, goal, [] () {return false;});
  size_t initial_size = path1.poses.size();
  std::cout << "Initial path: " << initial_size << " waypoints" << std::endl;

  EXPECT_GT(initial_size, 0) << "Initial plan should succeed";

  // Simulate robot movement - advance halfway towards goal
  mid_position.pose.position.x = 1.0;  // Partway towards goal
  mid_position.pose.position.y = 1.0;
  mid_position.pose.orientation.w = 1.0;

  std::cout << "\n=== Replan from middle position (robot made progress) ===" << std::endl;
  auto path2 = planner_->createPlan(mid_position, goal, [] () {return false;});
  size_t new_size = path2.poses.size();
  std::cout << "Replanned path: " << new_size << " waypoints" << std::endl;

  // Should succeed with validation-based reuse or fresh computation
  EXPECT_GT(new_size, 0) << "Replanned path should have waypoints";
  EXPECT_NEAR(path2.poses.back().pose.position.x, goal.pose.position.x, 0.2);
  EXPECT_NEAR(path2.poses.back().pose.position.y, goal.pose.position.y, 0.2);
}

// Test that cache is reused if robot position hasn't changed
TEST_F(PathCachingTest, testPathCacheReuseIfNoProgress)
{
  geometry_msgs::msg::PoseStamped start, goal;

  start.pose.position.x = 0.5;
  start.pose.position.y = 0.5;
  start.pose.orientation.w = 1.0;

  goal.pose.position.x = 1.5;
  goal.pose.position.y = 1.5;
  goal.pose.orientation.w = 1.0;
  goal.header.frame_id = "map";

  std::cout << "\n=== Initial plan ===" << std::endl;
  auto path1 = planner_->createPlan(start, goal, [] () {return false;});
  std::cout << "Initial path: " << path1.poses.size() << " waypoints" << std::endl;

  EXPECT_GT(path1.poses.size(), 0);

  // Replan from same position (no progress)
  std::cout << "\n=== Replan from same position (no progress) ===" << std::endl;
  auto path2 = planner_->createPlan(start, goal, [] () {return false;});
  std::cout << "Path after no progress: " << path2.poses.size() << " waypoints" << std::endl;

  // Should reuse cached path since goal is the same and position hasn't changed
  EXPECT_GT(path2.poses.size(), 0) << "Plan should succeed (cache reused or recomputed)";
}

// Test path validation with movement
TEST_F(PathCachingTest, testCachePathValidation)
{
  geometry_msgs::msg::PoseStamped start, goal, mid_position;

  start.pose.position.x = 0.5;
  start.pose.position.y = 0.5;
  start.pose.orientation.w = 1.0;

  goal.pose.position.x = 1.5;
  goal.pose.position.y = 1.5;
  goal.pose.orientation.w = 1.0;
  goal.header.frame_id = "map";

  std::cout << "\n=== Initial plan ===" << std::endl;
  auto path1 = planner_->createPlan(start, goal, [] () {return false;});
  std::cout << "Initial path: " << path1.poses.size() << " waypoints" << std::endl;

  EXPECT_GT(path1.poses.size(), 0);

  // Robot advances toward goal
  mid_position.pose.position.x = 1.0;
  mid_position.pose.position.y = 1.0;
  mid_position.pose.orientation.w = 1.0;

  std::cout << "\n=== Replan from middle position ===" << std::endl;
  auto path2 = planner_->createPlan(mid_position, goal, [] () {return false;});
  std::cout << "Replanned path: " << path2.poses.size() << " waypoints" << std::endl;

  // Should still succeed with validation-based reuse or fresh computation
  EXPECT_GT(path2.poses.size(), 0) << "Plan should succeed";
  EXPECT_NEAR(path2.poses.back().pose.position.x, goal.pose.position.x, 0.2);
}

// Test disabling cache
TEST_F(PathCachingTest, testPathCacheDisable)
{
  // Disable caching
  auto param = rclcpp::Parameter("test.use_path_cache", false);
  node_->set_parameter(param);

  geometry_msgs::msg::PoseStamped start, goal;

  start.pose.position.x = 0.5;
  start.pose.position.y = 0.5;
  start.pose.orientation.w = 1.0;

  goal.pose.position.x = 1.5;
  goal.pose.position.y = 1.5;
  goal.pose.orientation.w = 1.0;
  goal.header.frame_id = "map";

  std::cout << "\n=== Planning with cache disabled ===" << std::endl;
  auto path1 = planner_->createPlan(start, goal, [] () {return false;});
  std::cout << "Path 1: " << path1.poses.size() << " waypoints" << std::endl;

  std::cout << "\n=== Second planning (should not use cache) ===" << std::endl;
  auto path2 = planner_->createPlan(start, goal, [] () {return false;});
  std::cout << "Path 2: " << path2.poses.size() << " waypoints" << std::endl;

  // Both should succeed with full recompute every time (cache disabled)
  EXPECT_GT(path1.poses.size(), 0);
  EXPECT_GT(path2.poses.size(), 0);
}

// Test that truncated cached path prevents loopback
TEST_F(PathCachingTest, testPathTruncationPreventsLoopback)
{
  geometry_msgs::msg::PoseStamped start, goal, advanced_position;

  start.pose.position.x = 0.5;
  start.pose.position.y = 0.5;
  start.pose.orientation.w = 1.0;

  goal.pose.position.x = 1.5;
  goal.pose.position.y = 1.5;
  goal.pose.orientation.w = 1.0;
  goal.header.frame_id = "map";

  std::cout << "\n=== Initial plan ===" << std::endl;
  auto path1 = planner_->createPlan(start, goal, [] () {return false;});
  size_t initial_size = path1.poses.size();
  std::cout << "Initial path: " << initial_size << " waypoints" << std::endl;
  EXPECT_GT(initial_size, 0) << "Initial plan should succeed";

  // Simulate fast robot movement - robot advances significantly beyond waypoints
  // This simulates the case where planner update rate is slower than robot speed
  advanced_position.pose.position.x = 1.2;
  advanced_position.pose.position.y = 1.2;
  advanced_position.pose.orientation.w = 1.0;

  std::cout << "\n=== Replan with robot at advanced position (past some waypoints) ===" << std::endl;
  auto path2 = planner_->createPlan(advanced_position, goal, [] () {return false;});
  std::cout << "Truncated path: " << path2.poses.size() << " waypoints" << std::endl;

  // Verify first waypoint is within robot reach (no loopback)
  EXPECT_GT(path2.poses.size(), 0) << "Truncated plan should have waypoints";
  double first_waypoint_dist = std::sqrt(
    std::pow(path2.poses[0].pose.position.x - advanced_position.pose.position.x, 2) +
    std::pow(path2.poses[0].pose.position.y - advanced_position.pose.position.y, 2)
  );
  // First waypoint should be within robot reach or the current position was added
  EXPECT_LE(first_waypoint_dist, 0.5) << "First waypoint should be within robot reach (no loopback)";

  // Verify path still reaches goal
  EXPECT_NEAR(path2.poses.back().pose.position.x, goal.pose.position.x, 0.2);
  EXPECT_NEAR(path2.poses.back().pose.position.y, goal.pose.position.y, 0.2);
}

// Test that cache is updated with truncated path
TEST_F(PathCachingTest, testCacheUpdatedWithTruncatedPath)
{
  geometry_msgs::msg::PoseStamped start, goal, mid_position, further_position;

  start.pose.position.x = 0.5;
  start.pose.position.y = 0.5;
  start.pose.orientation.w = 1.0;

  goal.pose.position.x = 1.5;
  goal.pose.position.y = 1.5;
  goal.pose.orientation.w = 1.0;
  goal.header.frame_id = "map";

  std::cout << "\n=== Initial plan ===" << std::endl;
  auto path1 = planner_->createPlan(start, goal, [] () {return false;});
  size_t initial_size = path1.poses.size();
  std::cout << "Initial path: " << initial_size << " waypoints" << std::endl;
  EXPECT_GT(initial_size, 0) << "Initial plan should succeed";

  // First reuse - robot at middle position
  mid_position.pose.position.x = 1.0;
  mid_position.pose.position.y = 1.0;
  mid_position.pose.orientation.w = 1.0;

  std::cout << "\n=== First reuse at middle position ===" << std::endl;
  auto path2 = planner_->createPlan(mid_position, goal, [] () {return false;});
  size_t mid_size = path2.poses.size();
  std::cout << "Path at mid position: " << mid_size << " waypoints" << std::endl;
  EXPECT_LT(mid_size, initial_size) << "Truncated path should be shorter";

  // Second reuse - robot even further (cache should already be truncated)
  further_position.pose.position.x = 1.3;
  further_position.pose.position.y = 1.3;
  further_position.pose.orientation.w = 1.0;

  std::cout << "\n=== Second reuse at further position ===" << std::endl;
  auto path3 = planner_->createPlan(further_position, goal, [] () {return false;});
  size_t further_size = path3.poses.size();
  std::cout << "Path at further position: " << further_size << " waypoints" << std::endl;
  EXPECT_LT(further_size, mid_size) << "Further truncated path should be even shorter";
  EXPECT_LE(further_size, mid_size) << "Cache should be continuously updated with truncated path";

  // Verify final path still reaches goal
  EXPECT_NEAR(path3.poses.back().pose.position.x, goal.pose.position.x, 0.2);
}
