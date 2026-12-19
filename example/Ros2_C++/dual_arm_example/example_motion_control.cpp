/**
 * @file example_motion_control.cpp
 * @brief 用原生服务让双臂依次到达预备姿态、沿 Y 轴镜像往返并在 YZ 平面画圆。
 */

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "dual_arm_client.hpp"
#include "modi_system_msgs/srv/get_end_effector_poses.hpp"
#include "modi_system_msgs/srv/move_circle.hpp"
#include "modi_system_msgs/srv/move_line.hpp"

int main(int argc, char** argv) {
  try {
    DualArmClient client(argc, argv, "modi_dual_arm_motion_control", true);
    const bool once =
        client.args().size() == 1 && client.args().front() == "--once";
    if (!client.args().empty() && !once) {
      throw std::invalid_argument("可选参数为 --once，指定后只执行一轮");
    }
    client.RequireReady();
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kAngle = kPi / 6.0;
    const std::vector<double> preset{
        0., -kAngle, 0., -3 * kAngle, 0., kAngle,  0.,
        0., kAngle,  0., 3 * kAngle,  0., -kAngle, 0.};

    while (client.Running()) {
      std::cout << "双臂移动到预备姿态\n";
      client.MoveJoint(preset, 0.2, 0.2);
      double start_y[2]{};
      // 每段都从最新反馈构造目标，返程只恢复 Y 坐标。
      for (int step = 0; step < 3 && client.Running(); ++step) {
        auto poses =
            client.Call<srv::GetEndEffectorPoses>("State/GetEndEffectorPoses")
                ->poses;
        if (poses.size() != 2) {
          throw std::runtime_error("需要两个末端位姿");
        }
        for (const auto& pose : poses) {
          if (pose.data.size() != 6 ||
              !std::all_of(
                  pose.data.begin(), pose.data.end(),
                  [](const double& value) { return std::isfinite(value); })) {
            throw std::runtime_error("每个末端位姿须包含六个有限数值");
          }
        }
        if (step < 2) {
          srv::MoveLine::Request line;
          for (std::size_t arm = 0; arm < 2; ++arm) {
            if (step == 0) {
              start_y[arm] = poses[arm].data[1];
              poses[arm].data[1] += arm == 0 ? 0.1 : -0.1;
            } else {
              poses[arm].data[1] = start_y[arm];
            }
          }
          std::cout << (step == 0 ? "双臂沿 Y 轴镜像移动 0.1 m\n"
                                  : "双臂返回原 Y 坐标\n");
          line.target_poses = poses;
          line.velocity = 0.05;
          line.acceleration = 0.1;
          client.Call<srv::MoveLine>("Motion/MoveLine", line);
        } else {
          // 以起点、120° 和 240° 两个途经点确定半径 0.05 m 的镜像圆。
          srv::MoveCircle::Request circle;
          circle.via_point1 = poses;
          circle.via_point2 = poses;
          constexpr double kRadiusM = 0.05;
          for (std::size_t arm = 0; arm < 2; ++arm) {
            const double dy = (arm == 0 ? -1.5 : 1.5) * kRadiusM;
            const double dz = std::sqrt(3.0) * kRadiusM / 2.0;
            circle.via_point1[arm].data[1] += dy;
            circle.via_point1[arm].data[2] += dz;
            circle.via_point2[arm].data[1] += dy;
            circle.via_point2[arm].data[2] -= dz;
          }
          circle.alpha = {2 * kPi, -2 * kPi};
          circle.velocity = 0.05;
          circle.acceleration = 0.1;
          std::cout << "双臂在 YZ 平面镜像画圆\n";
          client.Call<srv::MoveCircle>("Motion/MoveCircle", circle);
        }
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
