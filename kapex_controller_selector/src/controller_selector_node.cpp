#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "nav2_msgs/action/follow_path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

class KapexControllerSelector : public rclcpp::Node
{
public:
  using FollowPathFeedback = nav2_msgs::action::FollowPath_FeedbackMessage;

  KapexControllerSelector()
  : Node("kapex_controller_selector"),
    last_switch_time_(std::chrono::steady_clock::now())
  {
    feedback_topic_ = declare_parameter<std::string>(
      "feedback_topic", "follow_path/_action/feedback");
    selector_topic_ = declare_parameter<std::string>(
      "selector_topic", "controller_selector");
    far_controller_ = declare_parameter<std::string>(
      "far_controller", "MPPI");
    near_controller_ = declare_parameter<std::string>(
      "near_controller", "Graceful");
    switch_to_near_distance_ = declare_parameter<double>(
      "switch_to_near_distance", 0.5);
    switch_to_far_distance_ = declare_parameter<double>(
      "switch_to_far_distance", 0.7);
    min_switch_interval_ = declare_parameter<double>(
      "min_switch_interval", 0.5);

    validateParameters();
    current_controller_ = far_controller_;

    // ControllerSelector uses transient-local/reliable QoS, so match it here.
    auto selector_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    selector_qos.transient_local().reliable();
    selector_pub_ = create_publisher<std_msgs::msg::String>(selector_topic_, selector_qos);

    // ROS 2 action feedback uses volatile/best-effort QoS by default.
    auto feedback_qos = rclcpp::QoS(rclcpp::KeepLast(10));
    feedback_qos.best_effort().durability_volatile();
    feedback_sub_ = create_subscription<FollowPathFeedback>(
      feedback_topic_, feedback_qos,
      std::bind(&KapexControllerSelector::feedbackCallback, this, std::placeholders::_1));

    // The transient-local publisher retains this initial selection for the BT subscriber.
    publishSelection("initial selection");

    RCLCPP_INFO(
      get_logger(),
      "Controller selector ready: %s above %.2f m, %s below %.2f m "
      "(minimum switch interval %.2f s)",
      far_controller_.c_str(), switch_to_far_distance_,
      near_controller_.c_str(), switch_to_near_distance_, min_switch_interval_);
  }

private:
  void validateParameters() const
  {
    if (far_controller_.empty() || near_controller_.empty()) {
      throw std::invalid_argument("Controller IDs must not be empty");
    }
    // if (far_controller_ == near_controller_) {
    //   throw std::invalid_argument("far_controller and near_controller must be different");
    // }
    if (switch_to_near_distance_ < 0.0) {
      throw std::invalid_argument("switch_to_near_distance must be non-negative");
    }
    if (switch_to_far_distance_ <= switch_to_near_distance_) {
      throw std::invalid_argument(
              "switch_to_far_distance must be greater than switch_to_near_distance");
    }
    if (min_switch_interval_ < 0.0) {
      throw std::invalid_argument("min_switch_interval must be non-negative");
    }
  }

  void feedbackCallback(const FollowPathFeedback::SharedPtr msg)
  {
    const double remaining_distance = msg->feedback.distance_to_goal;
    if (!std::isfinite(remaining_distance) || remaining_distance < 0.0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Ignoring invalid distance_to_goal value: %.3f", remaining_distance);
      return;
    }

    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - last_switch_time_).count();
    if (elapsed < min_switch_interval_) {
      return;
    }

    if (
      current_controller_ == far_controller_ &&
      remaining_distance < switch_to_near_distance_)
    {
      current_controller_ = near_controller_;
      last_switch_time_ = now;
      publishSelection("entered near-goal region", remaining_distance);
    } else if (
      current_controller_ == near_controller_ &&
      remaining_distance > switch_to_far_distance_)
    {
      current_controller_ = far_controller_;
      last_switch_time_ = now;
      publishSelection("entered far-goal region", remaining_distance);
    }
  }

  void publishSelection(const std::string & reason, double remaining_distance = -1.0)
  {
    std_msgs::msg::String selection;
    selection.data = current_controller_;
    selector_pub_->publish(selection);

    if (remaining_distance >= 0.0) {
      RCLCPP_INFO(
        get_logger(), "Selected %s: %s (remaining distance %.3f m)",
        current_controller_.c_str(), reason.c_str(), remaining_distance);
    } else {
      RCLCPP_INFO(
        get_logger(), "Selected %s: %s",
        current_controller_.c_str(), reason.c_str());
    }
  }

  std::string feedback_topic_;
  std::string selector_topic_;
  std::string far_controller_;
  std::string near_controller_;
  std::string current_controller_;
  double switch_to_near_distance_;
  double switch_to_far_distance_;
  double min_switch_interval_;
  std::chrono::steady_clock::time_point last_switch_time_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr selector_pub_;
  rclcpp::Subscription<FollowPathFeedback>::SharedPtr feedback_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(std::make_shared<KapexControllerSelector>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(
      rclcpp::get_logger("kapex_controller_selector"),
      "Failed to start controller selector: %s", exception.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
