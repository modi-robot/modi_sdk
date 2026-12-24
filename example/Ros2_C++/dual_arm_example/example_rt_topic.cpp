/**
 * @file example_rt_topic.cpp
 * @brief 订阅七路反馈，默认在原位和双臂首轴反向偏移之间切换。
 * @warning 默认会驱动双臂。使用 --read-only 或 --once 只读取反馈。
 */
#include <algorithm>
#include <array>
#include <chrono>
#include <iostream>
#include <thread>

#include "dual_arm_client.hpp"
#include "modi_system_msgs/msg/control_mode_array.hpp"
#include "modi_system_msgs/msg/joint_positions.hpp"
#include "modi_system_msgs/msg/joint_torques.hpp"
#include "modi_system_msgs/msg/joint_velocities.hpp"
#include "modi_system_msgs/msg/planner_status.hpp"
#include "modi_system_msgs/msg/pose_array.hpp"
#include "modi_system_msgs/msg/wrench_array.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_positions.hpp"
#include "modi_system_msgs/srv/move_joint.hpp"

int main(int argc, char** argv) {
  using Clock = std::chrono::steady_clock;
  using namespace std::chrono_literals;
  try {
    DualArmClient client(argc, argv, "modi_dual_arm_rt_topic");
    bool once = false;
    bool read_only = false;
    for (const auto& arg : client.args()) {
      if (arg == "--once") {
        once = true;
        read_only = true;
      } else if (arg == "--read-only") {
        read_only = true;
      } else {
        throw std::invalid_argument("仅支持 --once 和 --read-only");
      }
    }
    auto node = client.node();
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    msg::ControlModeArray modes;
    msg::JointPositions positions;
    msg::JointVelocities velocities;
    msg::JointTorques torques;
    msg::PoseArray poses;
    msg::WrenchArray wrenches;
    msg::PlannerStatus planner;
    std::array<bool, 7> received{};
    const auto control = node->create_subscription<msg::ControlModeArray>(
        "Robot/State/ControlMode", qos,
        [&](const msg::ControlModeArray& value) {
          modes = value;
          received[0] = true;
        });
    const auto position = node->create_subscription<msg::JointPositions>(
        "Robot/State/JointPositions", qos,
        [&](const msg::JointPositions& value) {
          positions = value;
          received[1] = true;
        });
    const auto velocity = node->create_subscription<msg::JointVelocities>(
        "Robot/State/JointVelocities", qos,
        [&](const msg::JointVelocities& value) {
          velocities = value;
          received[2] = true;
        });
    const auto torque = node->create_subscription<msg::JointTorques>(
        "Robot/State/JointTorques", qos, [&](const msg::JointTorques& value) {
          torques = value;
          received[3] = true;
        });
    const auto pose = node->create_subscription<msg::PoseArray>(
        "Robot/State/EndEffectorPoses", qos, [&](const msg::PoseArray& value) {
          poses = value;
          received[4] = true;
        });
    const auto wrench = node->create_subscription<msg::WrenchArray>(
        "Robot/State/EndEffectorWrenches", qos,
        [&](const msg::WrenchArray& value) {
          wrenches = value;
          received[5] = true;
        });
    const auto planning = node->create_subscription<msg::PlannerStatus>(
        "Robot/Motion/PlannerStatus", qos,
        [&](const msg::PlannerStatus& value) {
          planner = value;
          received[6] = true;
        });
    std::vector<double> seed;
    if (!read_only) {
      client.RequireReady();
      seed = client
                 .Call<srv::GetActuatorJointPositions>(
                     "State/GetActuatorJointPositions")
                 ->values;
      if (seed.size() != 14) throw std::runtime_error("需要 14 个关节位置");
    }
    bool offset = false;
    auto last = Clock::now();
    while (client.Running()) {
      rclcpp::spin_some(node);
      const auto elapsed = Clock::now() - last;
      if (elapsed > 5s) throw std::runtime_error("未在 5 秒内收到全部七路状态");
      if (elapsed < 500ms || std::find(received.begin(), received.end(),
                                       false) != received.end()) {
        std::this_thread::sleep_for(5ms);
        continue;
      }
      last = Clock::now();
      received.fill(false);
      std::cout << msg::to_yaml(modes, true) << '\n'
                << msg::to_yaml(positions, true) << '\n'
                << msg::to_yaml(velocities, true) << '\n'
                << msg::to_yaml(torques, true) << '\n'
                << "世界系 TCP (m, rad) " << msg::to_yaml(poses, true) << '\n'
                << msg::to_yaml(wrenches, true) << "\n规划状态 "
                << msg::to_yaml(planner, true) << std::endl;
      if (!read_only) {
        if (planner.status < 0 || planner.error_code != 0)
          throw std::runtime_error("规划异常，停止切换目标");
        if (planner.status == 0 || planner.status == 2) {
          srv::MoveJoint::Request request;
          request.joint_positions = seed;
          if (offset) {
            request.joint_positions[0] += 0.25;
            request.joint_positions[7] -= 0.25;
          }
          request.velocity = 0.01;
          request.acceleration = 0.1;
          client.Call<srv::MoveJoint>("Motion/MoveJoint", request);
          offset = !offset;
        }
      }
      if (once) break;
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
