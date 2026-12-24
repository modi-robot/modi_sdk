/**
 * @file example_tool_gripper.cpp
 * @brief 通过 ROS 2 订阅各臂夹爪反馈，分别显示读取错误和设备故障。
 */

#include <charconv>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>

#include "modi_system_msgs/msg/tool_gripper_state_array.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
  using GripperState = modi_system_msgs::msg::ToolGripperStateArray;
  const bool help = argc > 1 && (std::string_view(argv[1]) == "--help" ||
                                 std::string_view(argv[1]) == "-h");
  if (argc != 3 || help) {
    (help ? std::cout : std::cerr)
        << "用法 " << argv[0] << " <robot_id> <domain_id>\n";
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
  auto node = std::make_shared<rclcpp::Node>("modi_tool_gripper_example",
                                             "/" + device_id);
  const auto subscription = node->create_subscription<GripperState>(
      "Robot/Eef/ToolGripperState", rclcpp::SensorDataQoS().keep_last(1),
      [logger = node->get_logger(),
       clock = node->get_clock()](const GripperState& message) {
        const auto count = message.arm_names.size();
        if (message.openings.size() != count ||
            message.temperatures_c.size() != count ||
            message.fault_codes.size() != count ||
            message.statuses.size() != count ||
            message.error_codes.size() != count) {
          RCLCPP_WARN_THROTTLE(logger, *clock, 1000,
                               "夹爪反馈数组长度不一致，忽略该帧");
          return;
        }

        std::ostringstream feedback;
        for (std::size_t i = 0; i < count; ++i) {
          feedback << " [" << message.arm_names[i] << "] ";
          if (message.error_codes[i] != 0) {
            feedback << "读取失败，错误码=" << message.error_codes[i];
            continue;
          }
          feedback << "开度=" << message.openings[i] / 10.0 << "%"
                   << " 温度=" << message.temperatures_c[i] << "℃"
                   << " 状态=" << message.statuses[i] << " 故障码=0x"
                   << std::hex << std::uppercase << std::setfill('0')
                   << std::setw(4) << message.fault_codes[i] << std::dec;
        }
        RCLCPP_INFO_THROTTLE(logger, *clock, 1000, "夹爪反馈[%zu 项]：%s",
                             count, feedback.str().c_str());
      });

  RCLCPP_INFO(node->get_logger(), "等待夹爪话题 %s",
              subscription->get_topic_name());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
