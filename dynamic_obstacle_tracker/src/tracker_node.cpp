#include "dynamic_obstacle_tracker/tracker_node.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

using dynamic_obstacle_interfaces::msg::DetectedObstacles;
using dynamic_obstacle_interfaces::msg::TrackedObstacle;
using dynamic_obstacle_interfaces::msg::TrackedObstacles;

TrackerNode::TrackerNode() : Node("tracker_node")
{
  // Parameters
  this->declare_parameter<std::string>("detection_topic", "/detections");
  this->declare_parameter<std::string>("tracking_topic",  "/tracking");
  this->declare_parameter<double>("max_matching_distance", 0.5);
  this->declare_parameter<int>("max_coasting_age", 5);
  this->declare_parameter<int>("min_confirmation_age", 3);
  this->declare_parameter<double>("process_noise", 1.0);
  this->declare_parameter<double>("measurement_noise", 0.5);

  std::string detection_topic, tracking_topic;
  this->get_parameter("detection_topic", detection_topic);
  this->get_parameter("tracking_topic",  tracking_topic);
  this->get_parameter("max_matching_distance", max_matching_distance_);
  this->get_parameter("max_coasting_age", max_coasting_age_);
  this->get_parameter("min_confirmation_age", min_confirmation_age_);
  this->get_parameter("process_noise", process_noise_);
  this->get_parameter("measurement_noise", measurement_noise_);

  detection_sub_ = this->create_subscription<DetectedObstacles>(
      detection_topic, rclcpp::QoS(10),
      std::bind(&TrackerNode::detectionCallback, this, std::placeholders::_1));

//   tracks_pub_ = this->create_publisher<TrackedObstacles>("/tracking", rclcpp::QoS(10));
  tracks_pub_ = this->create_publisher<TrackedObstacles>(tracking_topic, rclcpp::QoS(10));
}

void TrackerNode::detectionCallback(DetectedObstacles::SharedPtr msg)
{
  rclcpp::Time stamp(msg->header.stamp);
  double dt = 0.0;
  if (!is_initialized_) {
    last_update_time_ = stamp;
    is_initialized_ = true;
    dt = 0.1; // small bootstrap dt
  } else {
    dt = (stamp - last_update_time_).seconds();
    if (dt <= 0.0) dt = 1e-2;
    last_update_time_ = stamp;
  }

  // Predict all tracks
  for (auto &t : tracks_) {
    t.predict(dt);
    t.age++;
    t.coasting_age++; // will be reset to 0 for matched ones
  }

  // Gather detections
  struct Det { double x,y; };
  std::vector<Det> dets;
  dets.reserve(msg->obstacles.size());
  for (const auto &d : msg->obstacles) {
    dets.push_back({d.centroid.x, d.centroid.y});
  }

  const long T = static_cast<long>(tracks_.size());
  const long D = static_cast<long>(dets.size());

  if (T == 0 && D == 0) {
    // nothing to do
    return;
  }

  // Profit matrix for dlib (must be integer and square)
  const long N = std::max(T, D);
  dlib::matrix<long> profit(N, N);
  profit = 0;

  const long SCALE = 1000; // scale for integer profit

  // Fill profits for valid pairs
  for (long i = 0; i < T; ++i) {
    for (long j = 0; j < D; ++j) {
      const double dx = tracks_[i].kf.x_(0) - dets[j].x;
      const double dy = tracks_[i].kf.x_(1) - dets[j].y;
      const double dist = std::hypot(dx, dy);

      if (dist > max_matching_distance_) {
        profit(i,j) = 0; // gated
      } else {
        const double p = (max_matching_distance_ - dist) / std::max(1e-6, max_matching_distance_);
        long ip = static_cast<long>(std::round(p * SCALE));
        if (ip < 0) ip = 0;
        profit(i,j) = ip; // closer -> larger profit
      }
    }
  }

  // Solve assignment
  std::vector<long> assignment = dlib::max_cost_assignment(profit);

  // Apply matches
  std::vector<bool> det_assigned(D, false);

  for (long i = 0; i < T; ++i) {
    long j = assignment[i];
    if (j < D && profit(i,j) > 0) {
      Eigen::VectorXd z(2);
      z << dets[j].x, dets[j].y;
      tracks_[i].update(z);
      tracks_[i].coasting_age = 0;
      det_assigned[j] = true;
    }
  }

  // New tracks for unmatched detections
  for (long j = 0; j < D; ++j) {
    if (!det_assigned[j]) {
      Eigen::VectorXd x0(4);
      x0 << dets[j].x, dets[j].y, 0.0, 0.0;
      tracks_.emplace_back(next_track_id_++, x0, process_noise_, measurement_noise_);
    }
  }

  // Remove stale tracks
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
    [&](const Track& t){ return t.coasting_age > max_coasting_age_; }),
    tracks_.end());

  // Publish confirmed tracks
  auto out = std::make_unique<TrackedObstacles>();
  out->header = msg->header;

  for (const auto &t : tracks_) {
    if (t.age < min_confirmation_age_) continue;

    TrackedObstacle to;
    to.id = t.id;
    to.pose.position.x = t.kf.x_(0);
    to.pose.position.y = t.kf.x_(1);
    to.pose.position.z = 0.0;
    to.velocity.linear.x = t.kf.x_(2);
    to.velocity.linear.y = t.kf.x_(3);
    out->obstacles.push_back(to);
  }

  tracks_pub_->publish(std::move(out));
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrackerNode>());
  rclcpp::shutdown();
  return 0;
}
