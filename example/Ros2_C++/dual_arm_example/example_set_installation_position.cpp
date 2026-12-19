/**
 * @file example_set_installation_position.cpp
 * @brief 修改双臂安装高度和横滚角，再沿 Z 轴向下移动 0.1 m 并返回。
 * @warning 会修改 System 的安装位姿。运行前须确认该位姿与实际安装相符。
 */

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "dual_arm_client.hpp"
#include "modi_system_msgs/srv/get_end_effector_poses.hpp"
#include "modi_system_msgs/srv/get_fbase_position.hpp"
#include "modi_system_msgs/srv/move_line.hpp"
#include "modi_system_msgs/srv/set_installation_position.hpp"

int main(int argc, char** argv) {
  try {
    DualArmClient client(argc, argv, "modi_dual_arm_installation_position",
                         true);
    const bool once =
        client.args().size() == 1 && client.args().front() == "--once";
    if (!client.args().empty() && !once) {
      throw std::invalid_argument("可选参数为 --once，指定后只执行一轮");
    }
    client.RequireReady();
    srv::SetInstallationPosition::Request installation;
    installation.poses =
        client.Call<srv::GetFbasePosition>("State/GetFbasePosition")
            ->result_poses;
    if (installation.poses.size() != 2)
      throw std::runtime_error("需要两个安装位姿");
    for (auto& pose : installation.poses) {
      if (pose.data.size() != 6 ||
          !std::all_of(
              pose.data.begin(), pose.data.end(),
              [](const double& value) { return std::isfinite(value); })) {
        throw std::runtime_error("每个安装位姿须包含六个有限数值");
      }
      pose.data[2] = 0.5;
      pose.data[3] = 1.5707963267948966;
    }
    // 后端等待配置任务最长 30 秒，额外留出传输时间。
    client.Call<srv::SetInstallationPosition>("Model/SetInstallationPosition",
                                              installation, 35000);
    std::cout
        << "已将双臂安装高度设为 0.5 m、横滚角设为 90°，退出时不会恢复原值\n";

    while (client.Running()) {
      const auto start =
          client.Call<srv::GetEndEffectorPoses>("State/GetEndEffectorPoses")
              ->poses;
      if (start.size() != 2) throw std::runtime_error("需要两个末端位姿");
      for (const auto& pose : start) {
        if (pose.data.size() != 6 ||
            !std::all_of(
                pose.data.begin(), pose.data.end(),
                [](const double& value) { return std::isfinite(value); })) {
          throw std::runtime_error("每个末端位姿须包含六个有限数值");
        }
      }
      for (const double dz : {-0.1, 0.0}) {
        if (!client.Running()) break;
        srv::MoveLine::Request line;
        line.target_poses = start;
        for (auto& pose : line.target_poses) pose.data[2] += dz;
        line.velocity = 0.1;
        line.acceleration = 0.1;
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
