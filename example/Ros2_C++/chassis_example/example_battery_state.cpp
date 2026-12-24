/**
 * @file example_battery_state.cpp
 * @brief 通过 ROS 2 话题读取底盘电池剩余电量。
 */

#include <charconv>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>

#include "modi_system_msgs/msg/battery_soc.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
  const bool help = argc > 1 && (std::string_view(argv[1]) == "--help" ||
                                 std::string_view(argv[1]) == "-h");
  if (argc != 3 || help) {
    (help ? std::cout : std::cerr)
        << "用法 " << argv[0] << " <chassis_id> <domain_id>\n";
    return help ? 0 : 2;
  }
  const std::string device_id(argv[1]);
  const std::string_view domain(argv[2]);
  int domain_id = 0;
  const auto end = domain.data() + domain.size();
  const auto parsed = std::from_chars(domain.data(), end, domain_id);
  if (device_id.empty() || device_id.size() > 64 ||
      device_id.find_first_not_of(
          "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") !=
          std::string::npos ||
      parsed.ec != std::errc{} || parsed.ptr != end || domain_id < 0 ||
      domain_id > 232) {
    std::cerr
        << "设备 ID 应为 1～64 个字母、数字或下划线，域号应为 0～232 的整数\n";
    return 2;
  }
  rclcpp::InitOptions options;
  options.set_domain_id(domain_id);
  rclcpp::init(0, nullptr, options);
  auto node = std::make_shared<rclcpp::Node>("modi_chassis_battery_example",
                                             "/" + device_id);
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
