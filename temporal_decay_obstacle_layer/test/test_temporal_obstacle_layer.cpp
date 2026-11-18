// Behaviour tests for TemporalObstacleLayer in a rolling-window LayeredCostmap (as the local
// costmap uses it). The 2026-11-16 regression: marks made while the robot moved never decayed,
// because birth times were keyed by cell index and the window scrolls.

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_costmap_2d/observation.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_ros/buffer.h"
#include "temporal_decay_obstacle_layer/temporal_obstacle_layer.hpp"

using temporal_decay_obstacle_layer::TemporalObstacleLayer;
using nav2_costmap_2d::LETHAL_OBSTACLE;

namespace
{
constexpr double kAge = 0.3;   // max_obstacle_age for the tests (s)
// Test points sit at cell centres (5 cm cells, origins on the 5 cm grid): a point on a cell edge
// can look up the neighbouring cell after the window shifts (2.9 / 0.05 = 57.999...).

struct RclCpp
{
  RclCpp() {rclcpp::init(0, nullptr);}
  ~RclCpp() {rclcpp::shutdown();}
};
RclCpp g_rclcpp;

void sleepFor(double s) {std::this_thread::sleep_for(std::chrono::duration<double>(s));}

class Fixture : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<nav2_util::LifecycleNode>("temporal_layer_test");
    node_->declare_parameter("obstacles.max_obstacle_age", rclcpp::ParameterValue(kAge));
    tf_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    layers_ = std::make_unique<nav2_costmap_2d::LayeredCostmap>("odom", true, false);
    layers_->resizeMap(80, 80, 0.05, -2.0, -2.0);   // 4 x 4 m, 5 cm cells, like the local costmap
    layer_ = std::make_shared<TemporalObstacleLayer>();
    layer_->initialize(layers_.get(), "obstacles", tf_.get(), node_, nullptr);
    layers_->addPlugin(layer_);
  }

  // One marking-only point observation from the robot position (clearing off, so only the
  // decay can remove the mark), kept for one update and then dropped.
  void markOnce(double x, double y, double rx, double ry)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(1);
    sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x"), iy(cloud, "y"), iz(cloud, "z");
    *ix = x; *iy = y; *iz = 0.5;
    geometry_msgs::msg::Point o;
    o.x = rx; o.y = ry; o.z = 0.5;
    nav2_costmap_2d::Observation obs(o, cloud, 100.0, 0.0, 100.0, 0.0);
    layer_->addStaticObservation(obs, true, false);
    layers_->updateMap(rx, ry, 0.0);
    layer_->clearStaticObservations(true, false);
  }

  bool layerLethalAt(double wx, double wy)
  {
    unsigned int mx, my;
    if (!layer_->worldToMap(wx, wy, mx, my)) {return false;}
    return layer_->getCost(mx, my) == LETHAL_OBSTACLE;
  }

  bool lethalAt(double wx, double wy)
  {
    unsigned int mx, my;
    auto * cm = layers_->getCostmap();
    if (!cm->worldToMap(wx, wy, mx, my)) {return false;}
    return cm->getCost(mx, my) == LETHAL_OBSTACLE;
  }

  nav2_util::LifecycleNode::SharedPtr node_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<nav2_costmap_2d::LayeredCostmap> layers_;
  std::shared_ptr<TemporalObstacleLayer> layer_;
};
}  // namespace

TEST_F(Fixture, UnobservedMarkDecays)
{
  markOnce(1.025, 1.025, 0.0, 0.0);
  EXPECT_TRUE(lethalAt(1.025, 1.025));
  sleepFor(kAge / 2);
  layers_->updateMap(0.0, 0.0, 0.0);
  EXPECT_TRUE(lethalAt(1.025, 1.025)) << "cleared before max_obstacle_age";
  sleepFor(kAge);
  layers_->updateMap(0.0, 0.0, 0.0);
  EXPECT_FALSE(lethalAt(1.025, 1.025)) << "not cleared after max_obstacle_age";
}

TEST_F(Fixture, ContinuouslyObservedMarkStays)
{
  for (int i = 0; i < 8; ++i) {   // 8 x 0.1 s > kAge, re-observed every update
    markOnce(1.025, 1.025, 0.0, 0.0);
    sleepFor(0.1);
  }
  layers_->updateMap(0.0, 0.0, 0.0);
  EXPECT_TRUE(lethalAt(1.025, 1.025));
}

// The 11-16 bug: mark, then drive (the window scrolls by whole cells), and the mark must still
// expire at its world position, while a newer mark elsewhere survives.
TEST_F(Fixture, MarkDecaysAfterWindowScrolls)
{
  markOnce(1.025, 1.025, 0.0, 0.0);
  for (int i = 1; i <= 6; ++i) {   // robot drives 0.6 m in x, 0.3 m in y
    layers_->updateMap(0.1 * i, 0.05 * i, 0.0);
  }
  EXPECT_TRUE(lethalAt(1.025, 1.025)) << "the scroll lost the mark";
  sleepFor(kAge / 2);
  markOnce(-0.475, 0.825, 0.6, 0.3);   // a newer obstacle
  sleepFor(kAge / 2 + 0.05);       // first mark older than kAge, second one younger
  layers_->updateMap(0.6, 0.3, 0.0);
  EXPECT_FALSE(lethalAt(1.025, 1.025)) << "stale mark survived the window scroll";
  EXPECT_TRUE(lethalAt(-0.475, 0.825)) << "a younger mark was cleared";
  sleepFor(kAge);
  layers_->updateMap(0.6, 0.3, 0.0);
  EXPECT_FALSE(lethalAt(-0.475, 0.825));
}

TEST_F(Fixture, ResetForgetsMarks)
{
  markOnce(1.025, 1.025, 0.0, 0.0);
  layer_->reset();
  layers_->updateMap(0.0, 0.0, 0.0);
  EXPECT_FALSE(layerLethalAt(1.025, 1.025));   // the master is only refreshed inside the update bounds
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
