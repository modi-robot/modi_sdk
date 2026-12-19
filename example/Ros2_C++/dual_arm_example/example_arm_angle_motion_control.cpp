/**
 * @file example_arm_angle_motion_control.cpp
 * @brief 固定两个末端，令左右臂的臂角以各自的实测值为中心反向往返 30°。
 */

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "dual_arm_client.hpp"
#include "modi_system_msgs/srv/get_current_arm_angles.hpp"
#include "modi_system_msgs/srv/get_end_effector_poses.hpp"
#include "modi_system_msgs/srv/move_line.hpp"

int main(int argc, char** argv) {
  try {
    DualArmClient client(argc, argv, "modi_dual_arm_angle_motion", true);
    const bool once =
        client.args().size() == 1 && client.args().front() == "--once";
    if (!client.args().empty() && !once) {
      throw std::invalid_argument("可选参数为 --once，指定后只执行一轮");
    }
    client.RequireReady();
    constexpr double kAngle = 3.14159265358979323846 / 6.0;
    const std::vector<double> preset{
        0., -kAngle, 0., -3 * kAngle, 0., kAngle,  0.,
        0., kAngle,  0., 3 * kAngle,  0., -kAngle, 0.};

    // 第一次读取用于确认 System 支持双臂臂角，第二次读取预备姿态的中心值。
    std::vector<double> center;
    for (int step = 0; step < 2; ++step) {
      center =
          client.Call<srv::GetCurrentArmAngles>("State/GetCurrentArmAngles")
              ->arm_angles;
      if (center.size() != 2 || !std::isfinite(center[0]) ||
          !std::isfinite(center[1])) {
        throw std::runtime_error(
            "未读到双臂的两个有效臂角，请确认 System 支持双臂臂角控制");
      }
      if (step == 0) client.MoveJoint(preset, 0.15, 0.2);
    }

    srv::MoveLine::Request line;
    line.target_poses =
        client.Call<srv::GetEndEffectorPoses>("State/GetEndEffectorPoses")
            ->poses;
    if (line.target_poses.size() != 2)
      throw std::runtime_error("需要两个末端位姿");
    for (const auto& pose : line.target_poses) {
      if (pose.data.size() != 6 ||
          !std::all_of(
              pose.data.begin(), pose.data.end(),
              [](const double& value) { return std::isfinite(value); })) {
        throw std::runtime_error("每个末端位姿须包含六个有限数值");
      }
    }
    line.velocity = 0.02;
    line.acceleration = 0.05;
    line.has_arm_angles = true;
    line.arm_angle_directions = {0, 0};  // 两臂均沿最短路径改变臂角。
    line.arm_angle_velocities = {0.2, 0.2};
    line.arm_angle_accelerations = {0.4, 0.4};
    while (client.Running()) {
      for (const double offset : {kAngle, -kAngle}) {
        if (!client.Running()) break;
        line.arm_angles = {center[0] + offset, center[1] - offset};
        std::cout << "保持末端不动，目标臂角（rad）" << line.arm_angles[0]
                  << "、" << line.arm_angles[1] << '\n';
        client.Call<srv::MoveLine>("Motion/MoveLine", line);
        client.WaitIdle();
      }
      if (once) break;
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
