#ifndef DYNAMIC_OBSTACLE_TRACKER__TRACKER_NODE_HPP_
#define DYNAMIC_OBSTACLE_TRACKER__TRACKER_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "dynamic_obstacle_interfaces/msg/detected_obstacles.hpp"
#include "dynamic_obstacle_interfaces/msg/tracked_obstacles.hpp"
#include "dynamic_obstacle_tracker/kalman_filter.hpp"
#include <vector>
#include <dlib/optimization/max_cost_assignment.h>
#include <dlib/matrix.h>
#include <Eigen/Dense>

struct Track
{
  uint32_t id;
  KalmanFilter kf;
  int age;
  int coasting_age;

  Track(uint32_t id_, const Eigen::VectorXd& initial_state,
        double process_noise, double measurement_noise)
  : id(id_), kf(initial_state, process_noise, measurement_noise),
    age(0), coasting_age(0) {}

  void predict(double dt) { kf.predict(dt); }
  void update(const Eigen::VectorXd& z) { kf.update(z); }
};

class TrackerNode : public rclcpp::Node
{
public:
  TrackerNode();

private:
  void detectionCallback(dynamic_obstacle_interfaces::msg::DetectedObstacles::SharedPtr msg);

  rclcpp::Subscription<dynamic_obstacle_interfaces::msg::DetectedObstacles>::SharedPtr detection_sub_;
  rclcpp::Publisher<dynamic_obstacle_interfaces::msg::TrackedObstacles>::SharedPtr tracks_pub_;

  std::vector<Track> tracks_;
  uint32_t next_track_id_ = 0;
  rclcpp::Time last_update_time_;
  bool is_initialized_ = false;

  // ROS parameters
  double max_matching_distance_;
  int max_coasting_age_;
  int min_confirmation_age_;
  double process_noise_;
  double measurement_noise_;
};

#endif // DYNAMIC_OBSTACLE_TRACKER__TRACKER_NODE_HPP_
