/**
 * @file example_robot_state.cpp
 * @brief 默认订阅关节位置，带 --full 时每轮查询双臂关节、末端和规划状态。
 */

#include <charconv>
#include <chrono>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#include "modi_system_msgs/msg/joint_positions.hpp"
#include "rclcpp/rclcpp.hpp"

#ifdef MODI_ROS2_FULL_STATE
#include "dual_arm_client.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_positions.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_torques_data.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_velocities.hpp"
#include "modi_system_msgs/srv/get_arm_names.hpp"
#include "modi_system_msgs/srv/get_control_mode.hpp"
#include "modi_system_msgs/srv/get_end_effector_poses.hpp"
#include "modi_system_msgs/srv/get_end_effector_wrenches_data.hpp"
#include "modi_system_msgs/srv/get_planner_status.hpp"
#endif

int main(int argc, char** argv) {
  try {
    if (argc <= 3) {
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
          device_id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMN"
                                      "OPQRSTUVWXYZ0123456789_") !=
              std::string::npos ||
          parsed.ec != std::errc{} || parsed.ptr != end || domain_id < 0 ||
          domain_id > 232) {
        std::cerr << "设备 ID 应为 1～64 个字母、数字或下划线，域号应为 0～232 "
                     "的整数\n";
        return 2;
      }
      rclcpp::InitOptions options;
      options.set_domain_id(domain_id);
      rclcpp::init(0, nullptr, options);
      auto node = std::make_shared<rclcpp::Node>("modi_dual_arm_state_example",
                                                 "/" + device_id);
      const auto subscription =
          node->create_subscription<modi_system_msgs::msg::JointPositions>(
              "Robot/State/JointPositions",
              rclcpp::SensorDataQoS().keep_last(1),
              [logger = node->get_logger(), clock = node->get_clock()](
                  const modi_system_msgs::msg::JointPositions& message) {
                std::ostringstream positions;
                for (const auto& position_rad : message.joint_positions) {
                  positions << ' ' << position_rad;
                }
                RCLCPP_INFO_THROTTLE(
                    logger, *clock, 1000, "关节位置（rad）[%zu 项]：%s",
                    message.joint_positions.size(), positions.str().c_str());
              });
      RCLCPP_INFO(node->get_logger(), "等待关节位置话题 %s",
                  subscription->get_topic_name());
      rclcpp::spin(node);
      rclcpp::shutdown();
      return 0;
    }
#ifdef MODI_ROS2_FULL_STATE
    DualArmClient client(argc, argv, "modi_dual_arm_state_example");
    if (client.args().size() != 1 || client.args().front() != "--full") {
      throw std::invalid_argument("仅支持 --full 查询完整状态");
    }

    const auto arms = client.Call<srv::GetArmNames>("Model/GetArmNames");
    while (client.Running()) {
      const auto modes =
          client.Call<srv::GetControlMode>("State/GetControlMode");
      if (modes->modes.size() != arms->names.size())
        throw std::runtime_error("控制模式和机械臂数量不一致");
      for (std::size_t i = 0; i < arms->names.size(); ++i) {
        std::cout << arms->names[i] << " 控制模式 " << modes->modes[i] << '\n';
      }
      const auto positions = client.Call<srv::GetActuatorJointPositions>(
          "State/GetActuatorJointPositions");
      const auto velocities = client.Call<srv::GetActuatorJointVelocities>(
          "State/GetActuatorJointVelocities");
      const auto torques = client.Call<srv::GetActuatorJointTorquesData>(
          "State/GetActuatorJointTorquesData");
      std::cout << "关节位置(rad)";
      for (const auto& value : positions->values) std::cout << ' ' << value;
      std::cout << "\n关节速度(rad/s)";
      for (const auto& value : velocities->values) std::cout << ' ' << value;
      std::cout << "\n关节力矩(N·m)";
      for (const auto& value : torques->values) std::cout << ' ' << value;
      std::cout << '\n';

      const auto poses =
          client.Call<srv::GetEndEffectorPoses>("State/GetEndEffectorPoses");
      const auto wrenches = client.Call<srv::GetEndEffectorWrenchesData>(
          "State/GetEndEffectorWrenchesData");
      for (std::size_t i = 0; i < poses->poses.size(); ++i) {
        std::cout << "世界系 TCP[" << i << "] xyzRPY (m, rad)";
        for (const auto& value : poses->poses[i].data)
          std::cout << ' ' << value;
        std::cout << '\n';
      }
      for (std::size_t i = 0; i < wrenches->wrenches.size(); ++i) {
        std::cout << "末端[" << i << "] 力与力矩(N, N·m)";
        for (const auto& value : wrenches->wrenches[i].data)
          std::cout << ' ' << value;
        std::cout << '\n';
      }
      const auto planner =
          client.Call<srv::GetPlannerStatus>("Motion/GetPlannerStatus");
      std::cout << "规划状态 " << planner->status << "\n---" << std::endl;
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    return 0;
#else
    throw std::runtime_error("完整状态查询需要重新编译配套的 modi_system_msgs");
#endif
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
