/*
 * Temporal Obstacle Layer
 *
 * Extends the standard ObstacleLayer with temporal decay of obstacle markings: a lethal cell that
 * no observation has re-marked for max_obstacle_age seconds is cleared.
 */

#ifndef TEMPORAL_DECAY_OBSTACLE_LAYER__TEMPORAL_OBSTACLE_LAYER_HPP_
#define TEMPORAL_DECAY_OBSTACLE_LAYER__TEMPORAL_OBSTACLE_LAYER_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "rclcpp/time.hpp"

namespace temporal_decay_obstacle_layer {

/**
 * @class TemporalObstacleLayer
 * @brief ObstacleLayer whose lethal cells expire max_obstacle_age seconds after the last
 *        observation that marked them. Useful for sensors that cannot clear what they no longer
 *        see (multi-zone ToF zones without a return, cameras with a limited FOV).
 *
 * Birth times are keyed by world-anchored cell (map cell + the window's origin in cells), so they
 * stay attached to the right cell when a rolling-window costmap scrolls with the robot.
 */
class TemporalObstacleLayer : public nav2_costmap_2d::ObstacleLayer {
public:
  TemporalObstacleLayer();
  virtual ~TemporalObstacleLayer();

  virtual void onInitialize();

  /**
   * @brief Parent update (scroll, raytrace clearing, marking), then refresh the birth time of
   *        every cell marked this cycle and clear cells older than max_obstacle_age.
   */
  virtual void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y);

  virtual void reset();

protected:
  /// World-anchored key of map cell (mx, my) for the current origin.
  int64_t cellKey(unsigned int mx, unsigned int my) const;
  /// Inverse of cellKey for the current origin; false when the cell is outside the window.
  bool keyToMap(int64_t key, unsigned int & mx, unsigned int & my) const;

  /// Birth time (last marking) per world-anchored cell.
  std::unordered_map<int64_t, rclcpp::Time> obstacle_birth_time_;

  double max_obstacle_age_seconds_{2.0};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("temporal_obstacle_layer")};
};

}  // namespace temporal_decay_obstacle_layer

#endif  // TEMPORAL_DECAY_OBSTACLE_LAYER__TEMPORAL_OBSTACLE_LAYER_HPP_
