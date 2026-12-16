#pragma once

#include <mutex>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "dynamic_obstacle_interfaces/msg/tracked_obstacles.hpp"

namespace dynamic_obstacle_costmap_plugin
{

class DynamicObstacleLayer : public nav2_costmap_2d::Layer
{
public:
  DynamicObstacleLayer();

  void onInitialize() override;

  void updateBounds(
      double robot_x, double robot_y, double robot_yaw,
      double* min_x, double* min_y, double* max_x, double* max_y) override;

  void updateCosts(
      nav2_costmap_2d::Costmap2D& master_grid,
      int min_i, int min_j, int max_i, int max_j) override;

  void reset() override { onInitialize(); }

  // footprint 변동에 직접 의존하지 않으므로 빈 구현 유지
  void onFootprintChanged() override {}

  bool isClearable() override { return false; }

private:
  void trackedObstaclesCallback(
      const dynamic_obstacle_interfaces::msg::TrackedObstacles::SharedPtr msg);

  rclcpp::Subscription<
      dynamic_obstacle_interfaces::msg::TrackedObstacles>::SharedPtr obstacles_sub_;

  dynamic_obstacle_interfaces::msg::TrackedObstacles::SharedPtr last_obstacles_msg_;
  std::mutex msg_mutex_;

  // Parameters
  double max_obstacle_speed_;
  double base_sigma_x_, base_sigma_y_;
};

}  // namespace dynamic_obstacle_costmap_plugin
