/**
 * @file example_joint_emcy.cpp
 * @brief 通过 ROS 2 按反馈数组顺序显示关节紧急报文码。
 */

#include <iomanip>
#include <memory>
#include <sstream>

#include "modi_system_msgs/msg/joint_emcy_code_array.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
  using JointEmcy = modi_system_msgs::msg::JointEmcyCodeArray;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("modi_joint_emcy_example");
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
