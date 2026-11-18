/*
 * Temporal Obstacle Layer
 *
 * 2026-11-16 rewrite of the decay. The first version kept birth times by cell index, but a
 * rolling-window costmap shifts its cells whenever the robot moves (updateOrigin), so a mark kept
 * its LETHAL value at a new index with no birth time and never decayed, while the stale birth time
 * cleared whatever had moved into the old index. It also marked cells itself in updateCosts after
 * the parent had already marked them (without birth times) in updateBounds, and widened its update
 * bounds with cell indices in world-coordinate variables that were then dropped. A false top-ToF
 * blob marked once (18:30:27) was still lethal 48 s later and failed a goal (bag
 * bags_keep/stuck_false_obstacle_2026_11_16-1831).
 *
 * Now: birth times are keyed by world-anchored cell; after the parent's updateBounds (scroll,
 * raytrace, mark) every cell marked this cycle gets a fresh birth time, every other lethal cell
 * without one starts its clock now, and lethal cells older than max_obstacle_age are cleared, with
 * the update bounds widened in world coordinates so the master costmap sees the change.
 */

#include "temporal_decay_obstacle_layer/temporal_obstacle_layer.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "nav2_costmap_2d/costmap_math.hpp"

PLUGINLIB_EXPORT_CLASS(
  temporal_decay_obstacle_layer::TemporalObstacleLayer,
  nav2_costmap_2d::Layer)

using nav2_costmap_2d::LETHAL_OBSTACLE;

namespace temporal_decay_obstacle_layer {

TemporalObstacleLayer::TemporalObstacleLayer() {}

TemporalObstacleLayer::~TemporalObstacleLayer() {}

void TemporalObstacleLayer::onInitialize() {
  ObstacleLayer::onInitialize();

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }
  clock_ = node->get_clock();

  declareParameter("max_obstacle_age", rclcpp::ParameterValue(2.0));
  node->get_parameter(name_ + "." + "max_obstacle_age", max_obstacle_age_seconds_);

  RCLCPP_INFO(
    logger_, "TemporalObstacleLayer %s: max_obstacle_age=%.2f s (world-anchored decay)",
    name_.c_str(), max_obstacle_age_seconds_);
}

void TemporalObstacleLayer::reset() {
  ObstacleLayer::reset();
  obstacle_birth_time_.clear();
}

int64_t TemporalObstacleLayer::cellKey(unsigned int mx, unsigned int my) const {
  // updateOrigin moves the origin by whole cells, so origin / resolution keeps its fraction and
  // its rounding is a stable offset between map cells and world-anchored cells.
  const int64_t gx = static_cast<int64_t>(mx) + std::llround(origin_x_ / resolution_);
  const int64_t gy = static_cast<int64_t>(my) + std::llround(origin_y_ / resolution_);
  return (gx << 32) ^ (gy & 0xffffffffLL);
}

bool TemporalObstacleLayer::keyToMap(int64_t key, unsigned int & mx, unsigned int & my) const {
  const int64_t gx = key >> 32;
  const int64_t gy = static_cast<int32_t>(key & 0xffffffffLL);
  const int64_t x = gx - std::llround(origin_x_ / resolution_);
  const int64_t y = gy - std::llround(origin_y_ / resolution_);
  if (x < 0 || y < 0 || x >= static_cast<int64_t>(size_x_) || y >= static_cast<int64_t>(size_y_)) {
    return false;
  }
  mx = static_cast<unsigned int>(x);
  my = static_cast<unsigned int>(y);
  return true;
}

void TemporalObstacleLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  // Parent: scroll the window, raytrace the clearing observations, mark the marking observations.
  ObstacleLayer::updateBounds(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
  if (!enabled_ || max_obstacle_age_seconds_ <= 0.0) {
    return;
  }
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  const rclcpp::Time now = clock_->now();

  // 1. Fresh birth time for every cell the parent marked this cycle (same filters as
  //    ObstacleLayer::updateBounds, so a continuously seen obstacle never expires).
  std::vector<nav2_costmap_2d::Observation> observations;
  getMarkingObservations(observations);
  for (const auto & obs : observations) {
    unsigned int x0, y0;
    if (!worldToMap(obs.origin_.x, obs.origin_.y, x0, y0)) {
      continue;
    }
    const unsigned int max_range_cells = cellDistance(obs.obstacle_max_range_);
    const unsigned int min_range_cells = cellDistance(obs.obstacle_min_range_);
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*obs.cloud_, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*obs.cloud_, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*obs.cloud_, "z");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      const double px = *iter_x, py = *iter_y, pz = *iter_z;
      if (pz < min_obstacle_height_ || pz > max_obstacle_height_) {
        continue;
      }
      unsigned int mx, my;
      if (!worldToMap(px, py, mx, my)) {
        continue;
      }
      const double wdx = px - obs.origin_.x, wdy = py - obs.origin_.y;
      const double world_dist_sq = wdx * wdx + wdy * wdy;
      if (world_dist_sq > obs.obstacle_max_range_ * obs.obstacle_max_range_ ||
        world_dist_sq < obs.obstacle_min_range_ * obs.obstacle_min_range_)
      {
        continue;
      }
      const int dx = static_cast<int>(mx) - static_cast<int>(x0);
      const int dy = static_cast<int>(my) - static_cast<int>(y0);
      const unsigned int dist = static_cast<unsigned int>(
        std::hypot(static_cast<double>(dx), static_cast<double>(dy)));
      if (dist > max_range_cells || dist < min_range_cells) {
        continue;
      }
      obstacle_birth_time_[cellKey(mx, my)] = now;
    }
  }

  // 2. Drop entries that left the window or whose cell is no longer lethal (raytraced free).
  for (auto it = obstacle_birth_time_.begin(); it != obstacle_birth_time_.end(); ) {
    unsigned int mx, my;
    if (!keyToMap(it->first, mx, my) || costmap_[getIndex(mx, my)] != LETHAL_OBSTACLE) {
      it = obstacle_birth_time_.erase(it);
    } else {
      ++it;
    }
  }

  // 3. Every lethal cell has a birth time (a mark without one starts its clock now); clear the
  //    ones older than max_obstacle_age and widen the bounds so the master costmap is updated.
  size_t cleared = 0;
  for (unsigned int my = 0; my < size_y_; ++my) {
    for (unsigned int mx = 0; mx < size_x_; ++mx) {
      const unsigned int index = getIndex(mx, my);
      if (costmap_[index] != LETHAL_OBSTACLE) {
        continue;
      }
      auto ins = obstacle_birth_time_.emplace(cellKey(mx, my), now);
      if ((now - ins.first->second).seconds() > max_obstacle_age_seconds_) {
        costmap_[index] = default_value_;
        obstacle_birth_time_.erase(ins.first);
        double wx, wy;
        mapToWorld(mx, my, wx, wy);
        touch(wx, wy, min_x, min_y, max_x, max_y);
        ++cleared;
      }
    }
  }
  if (cleared) {
    RCLCPP_DEBUG(logger_, "%s: decayed %zu cells older than %.2f s", name_.c_str(), cleared,
      max_obstacle_age_seconds_);
  }
}

}  // namespace temporal_decay_obstacle_layer
