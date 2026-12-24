/**
 * @file example_impedance_pose_tracking.cpp
 * @brief 双臂定位后开启笛卡尔阻抗，通过 ServoLine 跟踪平移和旋转目标。
 */
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "dual_arm_client.hpp"
#include "modi_system_msgs/msg/control_mode_array.hpp"
#include "modi_system_msgs/msg/robot_state.hpp"
#include "modi_system_msgs/msg/safety_state.hpp"
#include "modi_system_msgs/msg/servo_line_command.hpp"
#include "modi_system_msgs/srv/fc_disable.hpp"
#include "modi_system_msgs/srv/fc_enable.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_positions.hpp"
#include "modi_system_msgs/srv/get_arm_names.hpp"
#include "modi_system_msgs/srv/get_control_mode.hpp"
#include "modi_system_msgs/srv/get_control_period.hpp"
#include "modi_system_msgs/srv/get_end_effector_poses.hpp"
#include "modi_system_msgs/srv/set_cartesian_fc_params.hpp"

int main(int argc, char** argv) {
  using namespace std::chrono_literals;
  using Clock = std::chrono::steady_clock;
  using Names = std::vector<std::string>;
  constexpr double kRad = 3.14159265358979323846 / 180.0;
  constexpr int kCartesianImpedance = 2;
  constexpr int kPositionControl = 5;
  try {
    DualArmClient client(argc, argv, "modi_impedance_pose_tracking");
    const bool once = client.args() == Names{"--once"};
    if (!once && !client.args().empty())
      throw std::invalid_argument("仅支持可选参数 --once");
    client.RequireReady();
    const auto names =
        client.Call<srv::GetArmNames>("Model/GetArmNames")->names;
    const double period =
        client.Call<srv::GetControlPeriod>("Model/GetControlPeriod")->value;
    if (!(period >= 1e-9 && period <= 0.1) ||
        (names != Names{"left", "right"} &&
         names != Names{"modi_dm3_l", "modi_dm3_r"} &&
         names != Names{"modi_coarm7_l", "modi_coarm7_r"})) {
      throw std::runtime_error(
          "请检查控制周期和双臂顺序，预设要求先左臂、后右臂");
    }

    std::vector<double> preset{0, -30, 0, -90, 0, 30,  0,
                               0, 30,  0, 90,  0, -30, 0};
    const auto current = client
                             .Call<srv::GetActuatorJointPositions>(
                                 "State/GetActuatorJointPositions")
                             ->values;
    if (current.size() != preset.size())
      throw std::runtime_error("需要两条七轴机械臂");
    bool reached = true;
    for (std::size_t i = 0; i < preset.size(); ++i) {
      preset[i] *= kRad;
      if (!std::isfinite(current[i])) throw std::runtime_error("关节反馈无效");
      if (std::abs(current[i] - preset[i]) > 0.5 * kRad) reached = false;
    }
    if (!reached) client.MoveJoint(preset, 0.1, 0.2);
    // 反馈已经是世界系 TCP 位姿，直接作为伺服起点。
    const auto tcp_center =
        client.Call<srv::GetEndEffectorPoses>("State/GetEndEffectorPoses")
            ->poses;
    if (tcp_center.size() != 2) throw std::runtime_error("需要两个TCP 位姿");
    for (const auto& pose : tcp_center) {
      if (pose.data.size() != 6)
        throw std::runtime_error("TCP 位姿必须是 xyzRPY");
      for (double value : pose.data) {
        if (!std::isfinite(value))
          throw std::runtime_error("TCP 位姿存在无效值");
      }
    }

    // 平移刚度单位 N/m，旋转刚度单位 Nm/rad，两臂使用相同的阻尼和刚度。
    srv::SetCartesianFcParams::Request params;
    params.stiffnesses.resize(2);
    for (auto& stiffness : params.stiffnesses)
      stiffness.data = {500, 500, 500, 5, 5, 5};
    params.damps = params.stiffnesses;
    for (auto& damping : params.damps)
      for (double& d : damping.data) d = 2 * std::sqrt(d);
    if (!client.Running()) return 0;
    client.Call<srv::SetCartesianFcParams>("Force/SetCartesianFcParams",
                                           params);
    if (!client.Running()) return 0;
    std::exception_ptr failure;
    try {
      srv::FcEnable::Request enable;
      enable.controller_type = kCartesianImpedance;
      client.Call<srv::FcEnable>("Force/FcEnable", enable);
      msg::ServoLineCommand command;
      command.period = period;
      command.target_poses = tcp_center;
      const auto qos = rclcpp::SensorDataQoS().keep_last(1);
      const auto publisher =
          client.node()->create_publisher<msg::ServoLineCommand>(
              "Robot/Motion/ServoLine", qos);
      Clock::time_point safety_at, robot_at, mode_at;
      bool started = false;
      const auto safety = client.node()->create_subscription<msg::SafetyState>(
          "Robot/Manager/SafetyState", qos, [&](const msg::SafetyState& state) {
            if (state.state != 0) throw std::runtime_error("安全状态异常");
            safety_at = Clock::now();
          });
      const auto robot = client.node()->create_subscription<msg::RobotState>(
          "Robot/Manager/RobotState", qos, [&](const msg::RobotState& state) {
            if (state.state != 3) throw std::runtime_error("机器人未运行");
            robot_at = Clock::now();
          });
      const auto mode =
          client.node()->create_subscription<msg::ControlModeArray>(
              "Robot/State/ControlMode", qos,
              [&](const msg::ControlModeArray& state) {
                if (state.modes.size() == 2 &&
                    state.modes[0] == kCartesianImpedance &&
                    state.modes[1] == kCartesianImpedance) {
                  mode_at = Clock::now();
                } else if (started) {
                  throw std::runtime_error("双臂退出笛卡尔阻抗模式");
                } else {
                  mode_at = {};
                }
              });
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(client.node());
      const auto tick = std::chrono::duration_cast<Clock::duration>(
          std::chrono::duration<double>(period));
      const auto deadline = Clock::now() + 5s;
      auto next = Clock::now();
      auto begin = next;
      std::cout << "等待双臂进入阻抗模式，Ctrl+C 停止\n";
      while (client.Running()) {
        executor.spin_some();
        const auto now = Clock::now();
        const bool ready = publisher->get_subscription_count() > 0 &&
                           now - safety_at <= 300ms &&
                           now - robot_at <= 300ms && now - mode_at <= 300ms;
        if (!ready && (started || now >= deadline))
          throw std::runtime_error("阻抗反馈超时或伺服话题未连接");
        if (ready && client.Running()) {
          if (!started) {
            begin = now;
            started = true;
          }
          const double elapsed =
              std::chrono::duration<double>(now - begin).count();
          const double t =
              once ? std::min(elapsed, 6.5) : std::fmod(elapsed, 6.5);
          // 分四段平滑运动，依次平移、转动、平移返回、姿态复原。
          std::array<double, 4> blend{t, t - 1.75, t - 3.5, t - 5.0};
          for (auto& value : blend) {
            const double u = std::clamp(value / 1.5, 0.0, 1.0);
            value = u * u * u * (10 + u * (-15 + 6 * u));
          }
          const double dy = 0.05 * (blend[0] - blend[2]);
          const double yaw = 30 * kRad * (blend[1] - blend[3]);
          for (std::size_t i = 0; i < 2; ++i) {
            command.target_poses[i].data[1] =
                tcp_center[i].data[1] + (i == 0 ? dy : -dy);
            command.target_poses[i].data[5] =
                tcp_center[i].data[5] + (i == 0 ? yaw : -yaw);
          }
          publisher->publish(command);
          if (once && elapsed >= 6.5) break;
        }
        next += tick;
        if (Clock::now() > next) next = Clock::now() + tick;
        std::this_thread::sleep_until(next);
      }
    } catch (...) {
      failure = std::current_exception();
    }
    // 发布者先销毁。即便启用应答超时或只有一臂成功，也请求退出力控。
    client.Call<srv::FcDisable>("Force/FcDisable");
    if (client.Call<srv::GetControlMode>("State/GetControlMode")->modes !=
        std::vector<int>{kPositionControl, kPositionControl})
      throw std::runtime_error("未确认两臂恢复位置控制");
    if (failure) std::rethrow_exception(failure);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
