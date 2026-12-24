/**
 * @file example_move_spline.cpp
 * @brief 一次提交八个双臂样条路点，每圈结束后回到预备关节构型。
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
#include "modi_system_msgs/srv/move_spline.hpp"

int main(int argc, char** argv) {
  try {
    DualArmClient client(argc, argv, "modi_dual_arm_move_spline");
    bool once = false;
    srv::MoveSpline::Request path;
    path.velocity = 0.1;
    path.acceleration = 0.8;
    const auto& args = client.args();
    if (!args.empty() && args != std::vector<std::string>{"--once"})
      throw std::invalid_argument("仅接受 --once");
    once = !args.empty();
    const auto names =
        client.Call<srv::GetArmNames>("Model/GetArmNames")->names;
    using Names = std::vector<std::string>;
    if (names != Names{"left", "right"} &&
        names != Names{"modi_dm3_l", "modi_dm3_r"} &&
        names != Names{"modi_coarm7_l", "modi_coarm7_r"})
      throw std::runtime_error("需要确认左右臂顺序");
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
        {-0.06, 0, 0, 0, 0.0174532925199, -0.0174532925199, -0.06, -0, 0, 0,
         -0.0174532925199, 0.0174532925199},
        {-0.11, 0.03, 0.075, 0.0174532925199, 0.0523598775598, -0.0698131700798,
         -0.11, -0.03, 0.075, 0.0174532925199, -0.0523598775598,
         0.0698131700798},
        {-0.09, 0.1, 0.055, 0.0349065850399, 0.12217304764, -0.13962634016,
         -0.09, -0.1, 0.055, 0.0349065850399, -0.12217304764, 0.13962634016},
        {-0.035, 0.145, -0.03, 0.0523598775598, 0.174532925199, -0.174532925199,
         -0.035, -0.145, -0.03, 0.0523598775598, -0.174532925199,
         0.174532925199},
        {0.005, 0.105, -0.075, 0.0349065850399, 0.12217304764, -0.10471975512,
         0.005, -0.105, -0.075, 0.0349065850399, -0.12217304764, 0.10471975512},
        {-0.065, 0.07, -0.02, 0, 0.0523598775598, 0, -0.065, -0.07, -0.02, 0,
         -0.0523598775598, -0},
        {-0.06, 0.025, 0.015, -0.0174532925199, 0.0174532925199,
         0.0523598775598, -0.06, -0.025, 0.015, -0.0174532925199,
         -0.0174532925199, -0.0523598775598},
        {0, 0, 0, 0, 0, 0, 0, -0, 0, 0, -0, -0},
    };
    for (const auto& offset : kOffsets) {
      auto& waypoint = path.waypoints.emplace_back();
      waypoint.data = origin;
      for (std::size_t i = 0; i < origin.size(); ++i)
        waypoint.data[i] += offset[i];
    }
    for (std::size_t lap = 1; client.Running(); ++lap) {
      client.Call<srv::MoveSpline>("Motion/MoveSpline", path);
      std::cout << "第 " << lap << " 圈已提交 " << path.waypoints.size()
                << " 个样条路点\n";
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
