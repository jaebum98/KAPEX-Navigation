// #include "dynamic_obstacle_detector/detector_node.hpp"

// DetectorNode::DetectorNode() : Node("detector_node")
// {
//   // Parameters
//   this->declare_parameter<double>("alpha_f", 0.2);
//   this->declare_parameter<double>("alpha_s", 0.05);
//   this->declare_parameter<double>("beta",    0.9);
//   this->declare_parameter<double>("c1",      50.0);
//   this->declare_parameter<double>("c2",      10.0);
//   this->declare_parameter<double>("min_blob_area", 10.0);
//   this->declare_parameter<double>("max_blob_area", 500.0);

//   // Topic parameters
//   this->declare_parameter<std::string>("costmap_topic",    "/local_costmap/costmap");
//   this->declare_parameter<std::string>("detections_topic", "/detections");

//   this->get_parameter("alpha_f", alpha_f_);
//   this->get_parameter("alpha_s", alpha_s_);
//   this->get_parameter("beta",    beta_);
//   this->get_parameter("c1",      c1_);
//   this->get_parameter("c2",      c2_);
//   this->get_parameter("min_blob_area", min_blob_area_);
//   this->get_parameter("max_blob_area", max_blob_area_);
//   this->get_parameter("costmap_topic",    costmap_topic_);
//   this->get_parameter("detections_topic", detections_topic_);

//   RCLCPP_INFO(this->get_logger(),
//               "[Detector] a_f=%.3f a_s=%.3f beta=%.3f c1=%.1f c2=%.1f area=[%.1f, %.1f], topics: costmap=%s, out=%s",
//               alpha_f_, alpha_s_, beta_, c1_, c2_, min_blob_area_, max_blob_area_,
//               costmap_topic_.c_str(), detections_topic_.c_str());

//   costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
//       costmap_topic_, rclcpp::QoS(10),
//       std::bind(&DetectorNode::costmapCallback, this, std::placeholders::_1));

//   obstacles_pub_ = this->create_publisher<dynamic_obstacle_interfaces::msg::DetectedObstacles>(
//       detections_topic_, rclcpp::QoS(10));

//   cv::SimpleBlobDetector::Params params;
//   params.filterByArea = true;
//   params.minArea = static_cast<float>(min_blob_area_);
//   params.maxArea = static_cast<float>(max_blob_area_);
//   params.filterByColor = true;
//   params.blobColor = 255;
//   detector_ = cv::SimpleBlobDetector::create(params);
// }

// cv::Mat DetectorNode::convertToCvMat(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
// {
//   const int width  = static_cast<int>(msg->info.width);
//   const int height = static_cast<int>(msg->info.height);
//   cv::Mat mat(height, width, CV_8UC1);

//   for (int i = 0; i < height; ++i) {
//     for (int j = 0; j < width; ++j) {
//       int8_t cost = msg->data[i * width + j];
//       unsigned char value;
//       if (cost == -1) {
//         value = 127;
//       } else {
//         value = static_cast<unsigned char>((std::max<int>(0, cost) / 100.0) * 255.0);
//       }
//       mat.at<unsigned char>(i, j) = value;
//     }
//   }
//   return mat;
// }

// void DetectorNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
// {
// //   cv::Mat current = convertToCvMat(msg);
// cv::Mat current_u8 = convertToCvMat(msg);
// cv::Mat current;
// current_u8.convertTo(current, CV_32F); // EMA를 float로

//   if (!is_initialized_) {
//     p_f_ = current.clone();
//     p_s_ = current.clone();
//     is_initialized_ = true;
//     return;
//   }

//   cv::Mat p_f_blurred, p_s_blurred;
//   cv::blur(p_f_, p_f_blurred, cv::Size(3, 3));
//   cv::blur(p_s_, p_s_blurred, cv::Size(5, 5));

//   cv::Mat p_f_next, p_s_next;
//   p_f_next = beta_ * ((1.0 - alpha_f_) * p_f_ + alpha_f_ * current) + (1.0 - beta_) * p_f_blurred;
//   p_s_next = beta_ * ((1.0 - alpha_s_) * p_s_ + alpha_s_ * current) + (1.0 - beta_) * p_s_blurred;

// //   cv::Mat diff, foreground_mask = cv::Mat::zeros(current.size(), CV_8UC1);
// //   cv::absdiff(p_f_next, p_s_next, diff);
// //   diff.convertTo(diff, CV_8U);
//   cv::Mat diff;
//   cv::absdiff(p_f_next, p_s_next, diff); // CV_32F
//   cv::Mat foreground_mask = cv::Mat::zeros(current.size(), CV_8UC1);

//   for (int i = 0; i < current.rows; ++i) {
//     for (int j = 0; j < current.cols; ++j) {
//     //   if (p_f_next.at<uchar>(i, j) > c1_ && diff.at<uchar>(i, j) > c2_) {
//       if (p_f_next.at<float>(i, j) > static_cast<float>(c1_) && diff.at<float>(i, j)    > static_cast<float>(c2_)) {
//         foreground_mask.at<uchar>(i, j) = 255;
//       }
//     }
//   }

//   // 소규모 노이즈 제거
//   cv::morphologyEx(foreground_mask, foreground_mask, cv::MORPH_OPEN, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3,3)));

//   p_f_ = p_f_next;
//   p_s_ = p_s_next;

// //   std::vector<cv::KeyPoint> keypoints;
// //   cv::Mat inverted_mask;
// //   cv::bitwise_not(foreground_mask, inverted_mask);
// //   detector_->detect(inverted_mask, keypoints);
//   std::vector<cv::KeyPoint> keypoints;
//   // 밝은(255) blob 직접 검출
//   detector_->detect(foreground_mask, keypoints);

//   auto obstacles_msg = std::make_unique<dynamic_obstacle_interfaces::msg::DetectedObstacles>();
//   obstacles_msg->header = msg->header;

//   for (const auto& kp : keypoints) {
//     dynamic_obstacle_interfaces::msg::DetectedObstacle ob;

//     // const double wx = kp.pt.x * msg->info.resolution + msg->info.origin.position.x;
//     // const double wy = (msg->info.height - kp.pt.y) * msg->info.resolution + msg->info.origin.position.y;
//     // 셀 중심(+0.5) & 상하반전 제거
//     const double wx = msg->info.origin.position.x + (kp.pt.x + 0.5) * msg->info.resolution;
//     const double wy = msg->info.origin.position.y + (kp.pt.y + 0.5) * msg->info.resolution;

//     ob.centroid.x = wx;
//     ob.centroid.y = wy;
//     ob.centroid.z = 0.0;

//     obstacles_msg->obstacles.push_back(ob);
//   }

//   obstacles_pub_->publish(std::move(obstacles_msg));
// }

// int main(int argc, char** argv)
// {
//   rclcpp::init(argc, argv);
//   rclcpp::spin(std::make_shared<DetectorNode>());
//   rclcpp::shutdown();
//   return 0;
// }


#include "dynamic_obstacle_detector/detector_node.hpp"

DetectorNode::DetectorNode() : Node("detector_node")
{
  // Parameters
  this->declare_parameter<double>("alpha_f", 0.2);
  this->declare_parameter<double>("alpha_s", 0.05);
  this->declare_parameter<double>("beta",    0.9);
  this->declare_parameter<double>("c1",      50.0);
  this->declare_parameter<double>("c2",      10.0);
  this->declare_parameter<double>("min_blob_area", 10.0);
  this->declare_parameter<double>("max_blob_area", 500.0);

  // Topic parameters
  this->declare_parameter<std::string>("costmap_topic",    "/local_costmap/costmap");
  this->declare_parameter<std::string>("costmap_msg_type", "occupancy_grid");  // "nav2_costmap" 지원
  this->declare_parameter<std::string>("detections_topic", "/detections");

  this->get_parameter("alpha_f", alpha_f_);
  this->get_parameter("alpha_s", alpha_s_);
  this->get_parameter("beta",    beta_);
  this->get_parameter("c1",      c1_);
  this->get_parameter("c2",      c2_);
  this->get_parameter("min_blob_area", min_blob_area_);
  this->get_parameter("max_blob_area", max_blob_area_);

  this->get_parameter("costmap_topic",    costmap_topic_);
  this->get_parameter("costmap_msg_type", costmap_msg_type_);
  this->get_parameter("detections_topic", detections_topic_);

  RCLCPP_INFO(this->get_logger(),
    "[Detector] a_f=%.3f a_s=%.3f beta=%.3f c1=%.1f c2=%.1f area=[%.1f, %.1f], topics: costmap=%s(type=%s), out=%s",
    alpha_f_, alpha_s_, beta_, c1_, c2_, min_blob_area_, max_blob_area_,
    costmap_topic_.c_str(), costmap_msg_type_.c_str(), detections_topic_.c_str());

  // Subscriber: 메시지 타입 선택
  if (costmap_msg_type_ == "nav2_costmap") {
    costmap_sub_raw_ = this->create_subscription<nav2_msgs::msg::Costmap>(
      costmap_topic_, rclcpp::QoS(10),
      std::bind(&DetectorNode::rawCostmapCallback, this, std::placeholders::_1));
  } else {
    costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic_, rclcpp::QoS(10),
      std::bind(&DetectorNode::costmapCallback, this, std::placeholders::_1));
  }

  obstacles_pub_ = this->create_publisher<dynamic_obstacle_interfaces::msg::DetectedObstacles>(
      detections_topic_, rclcpp::QoS(10));

  // Blob detector (밝은 blob만)
  cv::SimpleBlobDetector::Params params;
  params.filterByArea  = true;
  params.minArea = static_cast<float>(min_blob_area_);
  params.maxArea = static_cast<float>(max_blob_area_);
  params.filterByColor = true;
  params.blobColor     = 255;
  detector_ = cv::SimpleBlobDetector::create(params);
}

cv::Mat DetectorNode::convertToCvMat(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  const int width  = static_cast<int>(msg->info.width);
  const int height = static_cast<int>(msg->info.height);
  cv::Mat mat(height, width, CV_8UC1);

  for (int i = 0; i < height; ++i) {
    for (int j = 0; j < width; ++j) {
      const int8_t cost = msg->data[i * width + j];
      uint8_t value;
      if (cost == -1) {           // unknown
        value = 127;              // 중간값 매핑
      } else {
        const int clipped = std::max<int>(0, cost);  // 0..100
        value = static_cast<uint8_t>((clipped / 100.0) * 255.0);
      }
      mat.at<uint8_t>(i, j) = value;
    }
  }
  return mat;
}

cv::Mat DetectorNode::convertFromNav2Costmap(const nav2_msgs::msg::Costmap::SharedPtr msg)
{
  const int width  = static_cast<int>(msg->metadata.size_x);
  const int height = static_cast<int>(msg->metadata.size_y);
  cv::Mat mat(height, width, CV_8UC1);
  // data: 0..255 (255 = unknown). unknown은 127로 낮춰 foreground 폭주 방지
  for (int i = 0; i < height; ++i) {
    for (int j = 0; j < width; ++j) {
      const uint8_t v = msg->data[i * width + j];
      mat.at<uint8_t>(i, j) = (v == 255u) ? 127u : v;
    }
  }
  return mat;
}

void DetectorNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  // OccupancyGrid → CV_8U → CV_32F
  cv::Mat current_u8 = convertToCvMat(msg);
  cv::Mat current;
  current_u8.convertTo(current, CV_32F); // EMA는 float로

  if (!is_initialized_) {
    p_f_ = current.clone();
    p_s_ = current.clone();
    is_initialized_ = true;
    return;
  }

  cv::Mat p_f_blurred, p_s_blurred;
  cv::blur(p_f_, p_f_blurred, cv::Size(3, 3));
  cv::blur(p_s_, p_s_blurred, cv::Size(5, 5));

  cv::Mat p_f_next = beta_ * ((1.0 - alpha_f_) * p_f_ + alpha_f_ * current) + (1.0 - beta_) * p_f_blurred;
  cv::Mat p_s_next = beta_ * ((1.0 - alpha_s_) * p_s_ + alpha_s_ * current) + (1.0 - beta_) * p_s_blurred;

  cv::Mat diff; 
  cv::absdiff(p_f_next, p_s_next, diff); // CV_32F
  cv::Mat foreground_mask = cv::Mat::zeros(current.size(), CV_8UC1);

  for (int i = 0; i < current.rows; ++i) {
    for (int j = 0; j < current.cols; ++j) {
      if (p_f_next.at<float>(i, j) > static_cast<float>(c1_) &&
          diff.at<float>(i, j)     > static_cast<float>(c2_)) {
        foreground_mask.at<uint8_t>(i, j) = 255;
      }
    }
  }

  // 소규모 노이즈 제거
  cv::morphologyEx(
    foreground_mask, foreground_mask, cv::MORPH_OPEN,
    cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3,3))
  );

  p_f_ = p_f_next;
  p_s_ = p_s_next;

  // 밝은(255) blob 검출
  std::vector<cv::KeyPoint> keypoints;
  detector_->detect(foreground_mask, keypoints);

  // 월드 좌표 변환(셀 중심 +0.5, 상하반전 없음)
  auto obstacles_msg = std::make_unique<dynamic_obstacle_interfaces::msg::DetectedObstacles>();
  obstacles_msg->header = msg->header;

  const double res = msg->info.resolution;
  const auto &org  = msg->info.origin.position;

  for (const auto& kp : keypoints) {
    dynamic_obstacle_interfaces::msg::DetectedObstacle ob;
    ob.centroid.x = org.x + (kp.pt.x + 0.5) * res;  // column
    ob.centroid.y = org.y + (kp.pt.y + 0.5) * res;  // row
    ob.centroid.z = 0.0;
    obstacles_msg->obstacles.push_back(ob);
  }

  obstacles_pub_->publish(std::move(obstacles_msg));
}

void DetectorNode::rawCostmapCallback(const nav2_msgs::msg::Costmap::SharedPtr msg)
{
  // nav2_msgs/Costmap → CV_8U → CV_32F
  cv::Mat current_u8 = convertFromNav2Costmap(msg);
  cv::Mat current;
  current_u8.convertTo(current, CV_32F);

  if (!is_initialized_) {
    p_f_ = current.clone();
    p_s_ = current.clone();
    is_initialized_ = true;
    return;
  }

  cv::Mat p_f_blurred, p_s_blurred;
  cv::blur(p_f_, p_f_blurred, cv::Size(3, 3));
  cv::blur(p_s_, p_s_blurred, cv::Size(5, 5));

  cv::Mat p_f_next = beta_ * ((1.0 - alpha_f_) * p_f_ + alpha_f_ * current) + (1.0 - beta_) * p_f_blurred;
  cv::Mat p_s_next = beta_ * ((1.0 - alpha_s_) * p_s_ + alpha_s_ * current) + (1.0 - beta_) * p_s_blurred;

  cv::Mat diff; 
  cv::absdiff(p_f_next, p_s_next, diff);
  cv::Mat foreground_mask = cv::Mat::zeros(current.size(), CV_8UC1);

  for (int i = 0; i < current.rows; ++i) {
    for (int j = 0; j < current.cols; ++j) {
      if (p_f_next.at<float>(i, j) > static_cast<float>(c1_) &&
          diff.at<float>(i, j)     > static_cast<float>(c2_)) {
        foreground_mask.at<uint8_t>(i, j) = 255;
      }
    }
  }

  cv::morphologyEx(
    foreground_mask, foreground_mask, cv::MORPH_OPEN,
    cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3,3))
  );

  p_f_ = p_f_next;
  p_s_ = p_s_next;

  std::vector<cv::KeyPoint> keypoints;
  detector_->detect(foreground_mask, keypoints);

  auto obstacles_msg = std::make_unique<dynamic_obstacle_interfaces::msg::DetectedObstacles>();
  obstacles_msg->header = msg->header;

  const double res = msg->metadata.resolution;
  const auto &org  = msg->metadata.origin.position;

  for (const auto& kp : keypoints) {
    dynamic_obstacle_interfaces::msg::DetectedObstacle ob;
    ob.centroid.x = org.x + (kp.pt.x + 0.5) * res;
    ob.centroid.y = org.y + (kp.pt.y + 0.5) * res;
    ob.centroid.z = 0.0;
    obstacles_msg->obstacles.push_back(ob);
  }

  obstacles_pub_->publish(std::move(obstacles_msg));
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectorNode>());
  rclcpp::shutdown();
  return 0;
}
