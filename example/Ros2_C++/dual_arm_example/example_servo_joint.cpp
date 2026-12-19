/**
 * @file example_servo_joint.cpp
 * @brief 双臂回零后周期发布 ServoJoint，全关节同步在 ±30° 之间往复。
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "dual_arm_client.hpp"
#include "modi_system_msgs/msg/planner_status.hpp"
#include "modi_system_msgs/msg/robot_state.hpp"
#include "modi_system_msgs/msg/safety_state.hpp"
#include "modi_system_msgs/msg/servo_joint_command.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_limits.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_names.hpp"

int main(int argc, char** argv) {
  using namespace std::chrono_literals;
  using Clock = std::chrono::steady_clock;
  constexpr double kRad = 3.14159265358979323846 / 180.0;
  constexpr int kLimitSteps = 3000;
  constexpr double kStep = 0.01 * kRad;
  constexpr auto kPeriod = 5ms;
  try {
    DualArmClient client(argc, argv, "modi_servo_joint", true);
    const bool once = client.args() == std::vector<std::string>{"--once"};
    if (!once && !client.args().empty())
      throw std::invalid_argument("仅支持可选参数 --once");
    client.RequireReady();
    const auto names =
        client.Call<srv::GetActuatorJointNames>("Model/GetActuatorJointNames")
            ->names;
    const auto limits = client.Call<srv::GetActuatorJointLimits>(
        "Model/GetActuatorJointLimits");
    if (names.empty() || limits->lower_limits.size() != names.size() ||
        limits->upper_limits.size() != names.size())
      throw std::runtime_error("关节名称或限位不完整");
    for (std::size_t i = 0; i < names.size(); ++i) {
      const auto low = limits->lower_limits[i];
      const auto high = limits->upper_limits[i];
      if (!std::isfinite(low) || !std::isfinite(high) || low > -30 * kRad ||
          high < 30 * kRad)
        throw std::runtime_error(names[i] + " 不支持 ±30° 的运动范围");
    }

    msg::ServoJointCommand command;
    command.target_joints.assign(names.size(), 0.0);
    command.period = std::chrono::duration<double>(kPeriod).count();
    client.MoveJoint(command.target_joints, 0.1, 0.5, 0.1);
    try {
      const auto qos = rclcpp::SensorDataQoS().keep_last(1);
      const auto publisher =
          client.node()->create_publisher<msg::ServoJointCommand>(
              "Robot/Motion/ServoJoint", qos);
      // 伺服期间直接接收反馈，不在 5 ms 的循环中等待同步服务。
      Clock::time_point safety_at, robot_at, planner_at;
      bool active = false, started = false;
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
      const auto planner =
          client.node()->create_subscription<msg::PlannerStatus>(
              "Robot/Motion/PlannerStatus", qos,
              [&](const msg::PlannerStatus& state) {
                if (state.status == -1)
                  throw std::runtime_error("伺服规划异常，错误码=" +
                                           std::to_string(state.error_code));
                if (started && state.status == 1) active = true;
                planner_at = Clock::now();
              });
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(client.node());
      const auto deadline = Clock::now() + 10s;
      auto next = Clock::now();
      int steps = 0, direction = 1;
      std::cout << "关节伺服，每 5 ms 步进 0.01°，Ctrl+C 停止\n";
      while (client.Running()) {
        executor.spin_some();
        const auto now = Clock::now();
        if (!active && now >= deadline)
          throw std::runtime_error("等待伺服就绪超时");
        const bool ready = publisher->get_subscription_count() > 0 &&
                           now - safety_at <= 300ms &&
                           now - robot_at <= 300ms && now - planner_at <= 300ms;
        if (!ready && started)
          throw std::runtime_error("伺服连接中断或反馈超时");
        if (ready && client.Running()) {
          // 先连续发送零位，确认规划器开始工作后再步进。端点保持一周期。
          std::fill(command.target_joints.begin(), command.target_joints.end(),
                    steps * kStep);
          publisher->publish(command);
          started = true;
          if (active) {
            if (once && steps != 0) break;
            if (steps == direction * kLimitSteps)
              direction = -direction;
            else
              steps += direction;
          }
        }
        next += kPeriod;
        if (Clock::now() > next) next = Clock::now() + kPeriod;
        std::this_thread::sleep_until(next);
      }
    } catch (...) {
      client.Stop();
      throw;
    }
    client.Stop();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
