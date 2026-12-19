/**
 * @file example_tool_gripper.cpp
 * @brief 通过 ROS 2 订阅各臂夹爪反馈，分别显示读取错误和设备故障。
 */

#include <iomanip>
#include <memory>
#include <sstream>

#include "modi_system_msgs/msg/tool_gripper_state_array.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
  using GripperState = modi_system_msgs::msg::ToolGripperStateArray;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("modi_tool_gripper_example");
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
