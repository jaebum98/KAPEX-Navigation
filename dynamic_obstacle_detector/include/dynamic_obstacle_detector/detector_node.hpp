// #pragma once

// #include <string>
// #include "rclcpp/rclcpp.hpp"
// #include "nav_msgs/msg/occupancy_grid.hpp"
// #include "dynamic_obstacle_interfaces/msg/detected_obstacles.hpp"
// #include "cv_bridge/cv_bridge.h"
// #include "opencv2/opencv.hpp"

// class DetectorNode : public rclcpp::Node
// {
// public:
//   DetectorNode();

// private:
//   void costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
//   cv::Mat convertToCvMat(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

//   rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
//   rclcpp::Publisher<dynamic_obstacle_interfaces::msg::DetectedObstacles>::SharedPtr obstacles_pub_;

//   cv::Mat p_f_;
//   cv::Mat p_s_;
//   bool is_initialized_ = false;

//   cv::Ptr<cv::SimpleBlobDetector> detector_;

//   // ROS Parameters
//   double alpha_f_, alpha_s_, beta_, c1_, c2_;
//   double min_blob_area_, max_blob_area_;

//   // Topics (parameterized)
//   std::string costmap_topic_;
//   std::string detections_topic_;
// };


#ifndef DYNAMIC_OBSTACLE_DETECTOR__DETECTOR_NODE_HPP_
#define DYNAMIC_OBSTACLE_DETECTOR__DETECTOR_NODE_HPP_

#include <string>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_msgs/msg/costmap.hpp"  // raw costmap 지원

#include "dynamic_obstacle_interfaces/msg/detected_obstacle.hpp"
#include "dynamic_obstacle_interfaces/msg/detected_obstacles.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/features2d.hpp>

class DetectorNode : public rclcpp::Node
{
public:
  DetectorNode();

private:
  // Params
  double alpha_f_{0.2};
  double alpha_s_{0.05};
  double beta_{0.9};
  double c1_{50.0};
  double c2_{10.0};
  double min_blob_area_{10.0};
  double max_blob_area_{500.0};

  std::string costmap_topic_{"/local_costmap/costmap"};
  std::string detections_topic_{"/detections"};
  // "occupancy_grid" | "nav2_costmap"
  std::string costmap_msg_type_{"occupancy_grid"};

  // State
  bool is_initialized_{false};
  cv::Mat p_f_;  // CV_32F
  cv::Mat p_s_;  // CV_32F

  // IO
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr      costmap_sub_raw_;
  rclcpp::Publisher<dynamic_obstacle_interfaces::msg::DetectedObstacles>::SharedPtr obstacles_pub_;

  // Blob detector
  cv::Ptr<cv::SimpleBlobDetector> detector_;

  // Callbacks
  void costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void rawCostmapCallback(const nav2_msgs::msg::Costmap::SharedPtr msg); // raw용

  // Converters
  cv::Mat convertToCvMat(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  cv::Mat convertFromNav2Costmap(const nav2_msgs::msg::Costmap::SharedPtr msg);
};

#endif  // DYNAMIC_OBSTACLE_DETECTOR__DETECTOR_NODE_HPP_
