// #include <cmath>
// #include <algorithm>

// #include "dynamic_obstacle_costmap_plugin/dynamic_obstacle_layer.hpp"
// #include "nav2_costmap_2d/costmap_math.hpp"
// #include "pluginlib/class_list_macros.hpp"

// namespace dynamic_obstacle_costmap_plugin
// {

// DynamicObstacleLayer::DynamicObstacleLayer() {}

// void DynamicObstacleLayer::onInitialize()
// {
//   auto node = node_.lock();
//   if (!node) {
//     throw std::runtime_error("Could not lock node in DynamicObstacleLayer");
//   }

//   enabled_ = true;

//   // declare
//   declareParameter("max_obstacle_speed", rclcpp::ParameterValue(1.5));
//   declareParameter("base_sigma_x", rclcpp::ParameterValue(0.5));
//   declareParameter("base_sigma_y", rclcpp::ParameterValue(0.25));
//   declareParameter("tracked_obstacles_topic", rclcpp::ParameterValue(std::string("/tracking")));

//   // get (Layer에는 getParameters가 없을 수 있으니 node->get_parameter로 개별 취득)
//   node->get_parameter("max_obstacle_speed", max_obstacle_speed_);
//   node->get_parameter("base_sigma_x",       base_sigma_x_);
//   node->get_parameter("base_sigma_y",       base_sigma_y_);
//   std::string tracked_topic;
//   node->get_parameter("tracked_obstacles_topic", tracked_topic);

//   RCLCPP_INFO(node->get_logger(),
//               "[DynamicObstacleLayer] params: max_speed=%.3f, base_sigma=(%.3f, %.3f)",
//               max_obstacle_speed_, base_sigma_x_, base_sigma_y_);

//   // 추적 토픽 구독
//   obstacles_sub_ = node->create_subscription<dynamic_obstacle_interfaces::msg::TrackedObstacles>(
//       tracked_topic, rclcpp::QoS(10),
//       std::bind(&DynamicObstacleLayer::trackedObstaclesCallback, this, std::placeholders::_1));
// }

// void DynamicObstacleLayer::trackedObstaclesCallback(
//     const dynamic_obstacle_interfaces::msg::TrackedObstacles::SharedPtr msg)
// {
//   std::lock_guard<std::mutex> lk(msg_mutex_);
//   last_obstacles_msg_ = msg;
// }

// void DynamicObstacleLayer::updateBounds(
//     double robot_x, double robot_y, double robot_yaw,
//     double* min_x, double* min_y, double* max_x, double* max_y)
// {
//   (void)robot_x; (void)robot_y; (void)robot_yaw;

//   std::lock_guard<std::mutex> lk(msg_mutex_);
//   if (!enabled_ || !last_obstacles_msg_) {
//     return;
//   }

//   for (const auto& obs : last_obstacles_msg_->obstacles) {
//     const double vel = std::hypot(obs.velocity.linear.x, obs.velocity.linear.y);
//     const double r = std::min(1.0, vel / std::max(1e-6, max_obstacle_speed_));

//     // 3-sigma 근사 범위
//     const double spread_x = 3.0 * base_sigma_x_ * (1.0 + r);
//     const double spread_y = 3.0 * base_sigma_y_;

//     *min_x = std::min(*min_x, obs.pose.position.x - spread_x);
//     *min_y = std::min(*min_y, obs.pose.position.y - spread_y);
//     *max_x = std::max(*max_x, obs.pose.position.x + spread_x);
//     *max_y = std::max(*max_y, obs.pose.position.y + spread_y);
//   }
// }

// void DynamicObstacleLayer::updateCosts(
//     nav2_costmap_2d::Costmap2D& master_grid,
//     int min_i, int min_j, int max_i, int max_j)
// {
//   std::lock_guard<std::mutex> lk(msg_mutex_);
//   if (!enabled_ || !last_obstacles_msg_) {
//     return;
//   }

//   unsigned char* master_array = master_grid.getCharMap();

//   for (const auto& obs : last_obstacles_msg_->obstacles) {
//     const double ox = obs.pose.position.x;
//     const double oy = obs.pose.position.y;
//     const double vx = obs.velocity.linear.x;
//     const double vy = obs.velocity.linear.y;
//     const double speed = std::hypot(vx, vy);
//     const double r = std::min(1.0, speed / std::max(1e-6, max_obstacle_speed_));

//     const double sigma_x_front = base_sigma_x_ * (1.0 + r);
//     const double sigma_y_front = base_sigma_y_;
//     const double sigma_x_back  = base_sigma_x_ * std::max(0.4, 1.0 - 0.5 * r);
//     const double sigma_y_back  = base_sigma_y_;

//     // worldToMapEnforceBounds는 (int&, int&)를 요구 → int로 선언
//     int min_ci, min_cj, max_ci, max_cj;
//     master_grid.worldToMapEnforceBounds(ox - 3.0 * sigma_x_front, oy - 3.0 * sigma_y_front, min_ci, min_cj);
//     master_grid.worldToMapEnforceBounds(ox + 3.0 * sigma_x_front, oy + 3.0 * sigma_y_front, max_ci, max_cj);

//     const double yaw = std::atan2(vy, vx);
//     const double c = std::cos(yaw);
//     const double s = std::sin(yaw);

//     for (int j = std::max(min_j, min_cj); j < std::min(max_j, max_cj); ++j) {
//       for (int i = std::max(min_i, min_ci); i < std::min(max_i, max_ci); ++i) {

//         double wx, wy;
//         master_grid.mapToWorld(i, j, wx, wy);

//         const double dx = wx - ox;
//         const double dy = wy - oy;
//         const double dx_local =  c * dx + s * dy;  // 속도 축
//         const double dy_local = -s * dx + c * dy;  // 속도 수직

//         double sigma_x = (dx_local >= 0.0) ? sigma_x_front : sigma_x_back;
//         double sigma_y = (dx_local >= 0.0) ? sigma_y_front : sigma_y_back;

//         if (sigma_x <= 0.0 || sigma_y <= 0.0) {
//           continue;
//         }

//         const double exponent =
//             -0.5 * ((dx_local * dx_local) / (sigma_x * sigma_x) +
//                     (dy_local * dy_local) / (sigma_y * sigma_y));
//         // const double cost = nav2_costmap_2d::LETHAL_OBSTACLE * std::exp(exponent);
//         // 속도 r에 비례한 피크 A (논문: 속도-피크 연계)
//         const double A = nav2_costmap_2d::LETHAL_OBSTACLE * r;
//         const double cost = A * std::exp(exponent);

//         const int index = master_grid.getIndex(i, j);
//         if (master_array[index] < cost) {
//           master_array[index] = static_cast<unsigned char>(cost);
//         }
//       }
//     }
//   }
// }

// }  // namespace dynamic_obstacle_costmap_plugin

// PLUGINLIB_EXPORT_CLASS(
//   dynamic_obstacle_costmap_plugin::DynamicObstacleLayer,
//   nav2_costmap_2d::Layer)


#include <cmath>
#include <algorithm>
#include <stdexcept>

#include "dynamic_obstacle_costmap_plugin/dynamic_obstacle_layer.hpp"
#include "nav2_costmap_2d/costmap_math.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace dynamic_obstacle_costmap_plugin
{

DynamicObstacleLayer::DynamicObstacleLayer() {}

void DynamicObstacleLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Could not lock node in DynamicObstacleLayer");
  }

  // 항상 최종 costmap을 업데이트한다고 가정
  enabled_ = true;
  current_ = true;

  // 1) declare: plugin 네임스페이스(<plugin_name>.)로 선언됨
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("max_obstacle_speed", rclcpp::ParameterValue(1.5));
  declareParameter("base_sigma_x", rclcpp::ParameterValue(0.5));
  declareParameter("base_sigma_y", rclcpp::ParameterValue(0.25));
  // 기본값은 네가 쓰는 토픽으로 설정해 둠
  declareParameter("tracked_obstacles_topic", rclcpp::ParameterValue(std::string("/local_costmap/tracking")));

  // 2) get: 반드시 "<plugin_name>.<key>" 로 조회해야 선언값/외부 YAML이 읽힌다
  //    name_ 은 Layer 기본 클래스가 onInitialize에서 설정해둔 플러그인 이름
  (void)node->get_parameter(name_ + std::string(".enabled"), enabled_);

  // max_obstacle_speed (폴백: "max_speed"도 허용)
  if (!node->get_parameter(name_ + std::string(".max_obstacle_speed"), max_obstacle_speed_)) {
    (void)node->get_parameter(name_ + std::string(".max_speed"), max_obstacle_speed_);
  }
  (void)node->get_parameter(name_ + std::string(".base_sigma_x"), base_sigma_x_);
  (void)node->get_parameter(name_ + std::string(".base_sigma_y"), base_sigma_y_);

  std::string tracked_topic;
  if (!node->get_parameter(name_ + std::string(".tracked_obstacles_topic"), tracked_topic)) {
    tracked_topic = "/local_costmap/tracking";  // declare 기본값과 동일한 안전 폴백
  }

  // 3) 유효성 검사 & 보정
  if (tracked_topic.empty()) {
    RCLCPP_ERROR(node->get_logger(),
      "[DynamicObstacleLayer] 'tracked_obstacles_topic' is EMPTY. "
      "Set local_costmap.local_costmap.%s.tracked_obstacles_topic in YAML.", name_.c_str());
    throw std::runtime_error("DynamicObstacleLayer: tracked_obstacles_topic empty");
  }
  max_obstacle_speed_ = std::max(0.01, max_obstacle_speed_);
  base_sigma_x_       = std::max(1e-3, base_sigma_x_);
  base_sigma_y_       = std::max(1e-3, base_sigma_y_);

  RCLCPP_INFO(node->get_logger(),
    "[DynamicObstacleLayer] params: enabled=%s, topic=%s, max_obstacle_speed=%.3f, base_sigma=(%.3f, %.3f)",
    enabled_ ? "true" : "false", tracked_topic.c_str(), max_obstacle_speed_, base_sigma_x_, base_sigma_y_);

  // 4) 구독 시작
  obstacles_sub_ = node->create_subscription<dynamic_obstacle_interfaces::msg::TrackedObstacles>(
      tracked_topic, rclcpp::QoS(10),
      std::bind(&DynamicObstacleLayer::trackedObstaclesCallback, this, std::placeholders::_1));
}

void DynamicObstacleLayer::trackedObstaclesCallback(
    const dynamic_obstacle_interfaces::msg::TrackedObstacles::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(msg_mutex_);
  last_obstacles_msg_ = msg;
}

void DynamicObstacleLayer::updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double* min_x, double* min_y, double* max_x, double* max_y)
{
  (void)robot_x; (void)robot_y; (void)robot_yaw;

  std::lock_guard<std::mutex> lk(msg_mutex_);
  if (!enabled_ || !last_obstacles_msg_) {
    return;
  }

  for (const auto& obs : last_obstacles_msg_->obstacles) {
    const double vel = std::hypot(obs.velocity.linear.x, obs.velocity.linear.y);
    const double r = std::min(1.0, vel / std::max(1e-6, max_obstacle_speed_));

    // 3-sigma 근사 범위
    const double spread_x = 3.0 * base_sigma_x_ * (1.0 + r);
    const double spread_y = 3.0 * base_sigma_y_;

    *min_x = std::min(*min_x, obs.pose.position.x - spread_x);
    *min_y = std::min(*min_y, obs.pose.position.y - spread_y);
    *max_x = std::max(*max_x, obs.pose.position.x + spread_x);
    *max_y = std::max(*max_y, obs.pose.position.y + spread_y);
  }
}

void DynamicObstacleLayer::updateCosts(
    nav2_costmap_2d::Costmap2D& master_grid,
    int min_i, int min_j, int max_i, int max_j)
{
  std::lock_guard<std::mutex> lk(msg_mutex_);
  if (!enabled_ || !last_obstacles_msg_) {
    return;
  }

  unsigned char* master_array = master_grid.getCharMap();

  for (const auto& obs : last_obstacles_msg_->obstacles) {
    const double ox = obs.pose.position.x;
    const double oy = obs.pose.position.y;
    const double vx = obs.velocity.linear.x;
    const double vy = obs.velocity.linear.y;
    const double speed = std::hypot(vx, vy);
    const double r = std::min(1.0, speed / std::max(1e-6, max_obstacle_speed_));

    // 전/후 비대칭 가우시안 폭
    const double sigma_x_front = base_sigma_x_ * (1.0 + r);
    const double sigma_y_front = base_sigma_y_;
    const double sigma_x_back  = base_sigma_x_ * std::max(0.4, 1.0 - 0.5 * r);
    const double sigma_y_back  = base_sigma_y_;

    // 가우시안 적용 영역 (3-sigma 바운딩 박스), 인덱스는 int&
    int min_ci, min_cj, max_ci, max_cj;
    master_grid.worldToMapEnforceBounds(ox - 3.0 * sigma_x_front, oy - 3.0 * sigma_y_front, min_ci, min_cj);
    master_grid.worldToMapEnforceBounds(ox + 3.0 * sigma_x_front, oy + 3.0 * sigma_y_front, max_ci, max_cj);

    const double yaw = std::atan2(vy, vx);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);

    for (int j = std::max(min_j, min_cj); j < std::min(max_j, max_cj); ++j) {
      for (int i = std::max(min_i, min_ci); i < std::min(max_i, max_ci); ++i) {

        double wx, wy;
        master_grid.mapToWorld(i, j, wx, wy);

        const double dx = wx - ox;
        const double dy = wy - oy;
        const double dx_local =  c * dx + s * dy;  // 속도 축
        const double dy_local = -s * dx + c * dy;  // 수직 축

        const double sigma_x = (dx_local >= 0.0) ? sigma_x_front : sigma_x_back;
        const double sigma_y = (dx_local >= 0.0) ? sigma_y_front : sigma_y_back;

        if (sigma_x <= 0.0 || sigma_y <= 0.0) {
          continue;
        }

        const double exponent =
          -0.5 * ((dx_local * dx_local) / (sigma_x * sigma_x) +
                  (dy_local * dy_local) / (sigma_y * sigma_y));

        // 속도-피크 연계 (r: 0..1)
        const double A = nav2_costmap_2d::LETHAL_OBSTACLE * r;  // 0..254
        const double val = A * std::exp(exponent);
        const unsigned char cost = static_cast<unsigned char>(std::min(254.0, std::max(0.0, val)));

        const int index = master_grid.getIndex(i, j);
        if (master_array[index] < cost) {
          master_array[index] = cost;  // max-merge
        }
      }
    }
  }
}

}  // namespace dynamic_obstacle_costmap_plugin

PLUGINLIB_EXPORT_CLASS(
  dynamic_obstacle_costmap_plugin::DynamicObstacleLayer,
  nav2_costmap_2d::Layer)
