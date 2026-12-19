/**
 * @file example_battery_state.cpp
 * @brief 通过 ROS 2 话题读取底盘电池剩余电量。
 */

#include <memory>
#include <sstream>

#include "modi_system_msgs/msg/battery_soc.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("modi_chassis_battery_example");
  const auto subscription =
      node->create_subscription<modi_system_msgs::msg::BatterySoc>(
          "Chassis/State/BatterySoc", rclcpp::SensorDataQoS().keep_last(1),
          [logger = node->get_logger(), clock = node->get_clock()](
              const modi_system_msgs::msg::BatterySoc& message) {
            std::ostringstream percentages;
            for (const auto& percentage : message.battery_soc) {
              percentages << ' ' << percentage;
            }
            RCLCPP_INFO_THROTTLE(
                logger, *clock, 1000, "电池剩余电量（%%）[%zu 项]：%s",
                message.battery_soc.size(), percentages.str().c_str());
          });

  RCLCPP_INFO(node->get_logger(), "等待底盘电量话题 %s",
              subscription->get_topic_name());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
