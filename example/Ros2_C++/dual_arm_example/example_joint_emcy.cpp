/**
 * @file example_joint_emcy.cpp
 * @brief 通过 ROS 2 按反馈数组顺序显示关节紧急报文码。
 */

#include <charconv>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>

#include "modi_system_msgs/msg/joint_emcy_code_array.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
  using JointEmcy = modi_system_msgs::msg::JointEmcyCodeArray;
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
  auto node = std::make_shared<rclcpp::Node>("modi_joint_emcy_example",
                                             "/" + device_id);
  const auto subscription = node->create_subscription<JointEmcy>(
      "Robot/State/JointEmcyCode", rclcpp::SensorDataQoS().keep_last(1),
      [logger = node->get_logger(),
       clock = node->get_clock()](const JointEmcy& message) {
        std::ostringstream codes;
        codes << std::uppercase << std::hex << std::setfill('0');
        for (const auto code : message.values) {
          codes << " 0x" << std::setw(4) << code;
        }
        RCLCPP_INFO_THROTTLE(logger, *clock, 1000, "关节紧急报文[%zu 项]：%s",
                             message.values.size(), codes.str().c_str());
      });

  RCLCPP_INFO(node->get_logger(), "等待紧急报文话题 %s",
              subscription->get_topic_name());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
