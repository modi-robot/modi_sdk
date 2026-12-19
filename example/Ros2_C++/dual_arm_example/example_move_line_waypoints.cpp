/**
 * @file example_move_line_waypoints.cpp
 * @brief 一次提交六个双臂笛卡尔路点，每圈结束后回到预备关节构型。
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

#include "dual_arm_client.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_positions.hpp"
#include "modi_system_msgs/srv/get_end_effector_names.hpp"
#include "modi_system_msgs/srv/get_end_effector_poses.hpp"
#include "modi_system_msgs/srv/get_planner_status.hpp"
#include "modi_system_msgs/srv/move_line_waypoints.hpp"

int main(int argc, char** argv) {
  try {
    DualArmClient client(argc, argv, "modi_dual_arm_move_line_waypoints", true);
    bool once = false;
    srv::MoveLineWaypoints::Request path;
    path.velocity = 0.1;
    path.acceleration = 0.8;
    path.blend_radius = 0.005;
    const auto& args = client.args();
    for (std::size_t i = 0; i < args.size(); ++i) {
      if (args[i] == "--once") {
        once = true;
      } else if (args[i] == "--blend-radius" && i + 1 < args.size()) {
        const auto& radius = args[++i];
        std::size_t end = 0;
        path.blend_radius = std::stod(radius, &end);
        if (end != radius.size() || !std::isfinite(path.blend_radius) ||
            path.blend_radius < 0.0) {
          throw std::invalid_argument("圆角半径必须为有限的非负数，单位 m");
        }
      } else {
        throw std::invalid_argument("可选参数为 [--once] [--blend-radius 米]");
      }
    }

    client.RequireReady();
    if (client.Call<srv::GetEndEffectorNames>("Model/GetEndEffectorNames")
            ->names.size() != 2) {
      throw std::runtime_error("需要两个末端");
    }
    constexpr double kRad = 3.14159265358979323846 / 180.0;
    const std::vector<double> preset{
        0., -30 * kRad, 0., -90 * kRad, 0., 30 * kRad,  0.,
        0., 30 * kRad,  0., 90 * kRad,  0., -30 * kRad, 0.};
    const auto joints = client
                            .Call<srv::GetActuatorJointPositions>(
                                "State/GetActuatorJointPositions")
                            ->values;
    if (joints.size() != preset.size())
      throw std::runtime_error("需要双臂各七个关节");
    if (!std::equal(joints.begin(), joints.end(), preset.begin(),
                    [](const double& actual, const double& target) {
                      return std::abs(actual - target) <= 0.1 * kRad;
                    })) {
      client.MoveJoint(preset, 0.2, 0.2, 0.1);
    }

    const auto poses =
        client.Call<srv::GetEndEffectorPoses>("State/GetEndEffectorPoses")
            ->poses;
    if (poses.size() != 2) throw std::runtime_error("需要两个末端位姿");
    std::vector<double> origin;
    for (const auto& pose : poses) {
      if (pose.data.size() != 6 ||
          !std::all_of(
              pose.data.begin(), pose.data.end(),
              [](const double& value) { return std::isfinite(value); })) {
        throw std::runtime_error("每个末端位姿须包含六个有限数值");
      }
      origin.insert(origin.end(), pose.data.begin(), pose.data.end());
    }

    // 每行依次为左右末端相对预备姿态的 xyzRPY 偏移量（m、rad），末行回到起点。
    constexpr double kOffsets[][12] = {
        {0.0060, 0.0840, 0.0720, 0.0400, -0.0250, 0.0550, -0.0720, -0.0480,
         0.0690, -0.0575, 0.0200, -0.0500},
        {-0.0600, 0.1410, 0.0150, -0.0400, 0.0325, -0.0500, 0.0210, -0.1110,
         -0.0570, 0.0275, -0.0350, 0.0300},
        {0.0150, 0.0570, -0.0840, 0.0300, 0.0500, -0.0300, -0.0600, -0.1350,
         0.0330, 0.0500, 0.0300, 0.0750},
        {-0.0810, 0.0270, 0.0630, -0.0575, -0.0350, 0.0725, 0.0150, -0.0618,
         0.0810, -0.0450, 0.0150, -0.0625},
        {-0.0510, 0.1110, -0.0630, 0.0475, -0.0450, 0.0450, -0.0750, -0.0270,
         -0.0750, 0.0250, -0.0425, -0.0500},
        {},
    };
    for (const auto& offset : kOffsets) {
      auto& waypoint = path.waypoints.emplace_back();
      waypoint.data = origin;
      for (std::size_t i = 0; i < origin.size(); ++i)
        waypoint.data[i] += offset[i];
    }
    for (std::size_t lap = 1; client.Running(); ++lap) {
      client.Call<srv::MoveLineWaypoints>("Motion/MoveLineWaypoints", path);
      std::cout << "第 " << lap << " 圈已提交 " << path.waypoints.size()
                << " 个双臂路点，圆角半径 " << path.blend_radius * 1000.0
                << " mm\n";

      // 路径起终点相同，须看到本圈进入规划，防止把上一圈结束标志当成本圈结束。
      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::seconds(90);
      bool started = false;
      while (client.Running()) {
        if (std::chrono::steady_clock::now() >= deadline) {
          throw std::runtime_error("等待本圈路点运动完成超时");
        }
        const auto status =
            client.Call<srv::GetPlannerStatus>("Motion/GetPlannerStatus")
                ->status;
        if (status < 0) throw std::runtime_error("路点运动规划失败");
        if (status == 1) started = true;
        if (started && status == 2) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      if (!client.Running()) break;
      // 末端已回起点，七轴冗余臂的关节构型仍可能不同。
      client.MoveJoint(preset, 0.2, 0.2, 0.1);
      if (once) break;
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
