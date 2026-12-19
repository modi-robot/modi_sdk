/**
 * @file example_base_velocity.cpp
 * @brief 通过 ROS 2 订阅底盘实际线速度和角速度。
 */

#include <memory>

#include "modi_system_msgs/msg/base_velocity.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("modi_base_velocity_example");
  const auto subscription =
      node->create_subscription<modi_system_msgs::msg::BaseVelocity>(
          "Chassis/State/BaseVelocity", rclcpp::SensorDataQoS().keep_last(1),
          [logger = node->get_logger(), clock = node->get_clock()](
              const modi_system_msgs::msg::BaseVelocity& message) {
            RCLCPP_INFO_THROTTLE(
                logger, *clock, 1000,
                "底盘速度 vx=%.3f m/s vy=%.3f m/s wz=%.3f rad/s",
                message.linear_x, message.linear_y, message.angular_z);
          });

  RCLCPP_INFO(node->get_logger(), "等待底盘速度话题 %s",
              subscription->get_topic_name());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
