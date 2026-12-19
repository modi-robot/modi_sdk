/**
 * @file example_follow_joint.cpp
 * @brief 双臂到达预设位置后，围绕固定末端位姿以 10 Hz 随机采样，按 Ctrl+C 停止。
 * @details 先使用最新关节位置求逆解，再将通过限位检查的结果发给 FollowJoint。
 */
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "dual_arm_client.hpp"
#include "modi_system_msgs/msg/joint_positions.hpp"
#include "modi_system_msgs/srv/follow_joint.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_limits.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_names.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_positions.hpp"
#include "modi_system_msgs/srv/get_end_effector_names.hpp"
#include "modi_system_msgs/srv/get_end_effector_poses.hpp"
#include "modi_system_msgs/srv/get_planner_status.hpp"
#include "modi_system_msgs/srv/solve_ik_pos.hpp"

int main(int argc, char** argv) {
  using namespace std::chrono_literals;
  using Clock = std::chrono::steady_clock;
  constexpr double kRad = 3.14159265358979323846 / 180.0;
  constexpr double kMargin = 3.0 * kRad;
  constexpr int kPlanningFailed = -303003;
  constexpr auto kPeriod = 100ms;
  try {
    DualArmClient client(argc, argv, "modi_follow_joint", true);
    const bool once = client.args() == std::vector<std::string>{"--once"};
    if (!once && !client.args().empty())
      throw std::invalid_argument("仅支持可选参数 --once");
    client.RequireReady();

    std::vector<double> preset{0, -30, 0, -90, 0, 30,  0,
                               0, 30,  0, 90,  0, -30, 0};
    for (auto& q : preset) q *= kRad;
    const auto names =
        client.Call<srv::GetActuatorJointNames>("Model/GetActuatorJointNames")
            ->names;
    const auto current = client
                             .Call<srv::GetActuatorJointPositions>(
                                 "State/GetActuatorJointPositions")
                             ->values;
    const auto limits = client.Call<srv::GetActuatorJointLimits>(
        "Model/GetActuatorJointLimits");
    const auto& lower = limits->lower_limits;
    const auto& upper = limits->upper_limits;
    if (names.size() != preset.size() || current.size() != names.size() ||
        lower.size() != names.size() || upper.size() != names.size() ||
        client.Call<srv::GetEndEffectorNames>("Model/GetEndEffectorNames")
                ->names.size() != 2) {
      throw std::runtime_error("需要两条七轴机械臂、两个末端和完整的关节限位");
    }
    for (std::size_t i = 0; i < names.size(); ++i) {
      if (!std::isfinite(current[i]) || !std::isfinite(lower[i]) ||
          !std::isfinite(upper[i]) || current[i] < lower[i] + kMargin ||
          current[i] > upper[i] - kMargin || preset[i] < lower[i] + kMargin ||
          preset[i] > upper[i] - kMargin) {
        throw std::runtime_error(names[i] + " 的当前或预设位置超出安全范围");
      }
    }
    client.MoveJoint(preset, 0.2, 0.5);
    const auto center =
        client.Call<srv::GetEndEffectorPoses>("State/GetEndEffectorPoses")
            ->poses;
    if (center.size() != 2) throw std::runtime_error("需要两个末端位姿");
    for (const auto& pose : center) {
      if (pose.data.size() != 6)
        throw std::runtime_error("末端位姿必须是 xyzRPY");
      for (double value : pose.data) {
        if (!std::isfinite(value))
          throw std::runtime_error("末端位姿存在无效值");
      }
    }

    // 只保留最新一帧，逆解参考值不得超过一个跟随周期。
    std::vector<double> reference;
    Clock::time_point received;
    const auto feedback =
        client.node()->create_subscription<msg::JointPositions>(
            "Robot/State/JointPositions", rclcpp::SensorDataQoS().keep_last(1),
            [&](const msg::JointPositions& sample,
                const rclcpp::MessageInfo& info) {
              const auto timestamp =
                  info.get_rmw_message_info().received_timestamp;
              const auto age =
                  std::chrono::system_clock::now().time_since_epoch() -
                  std::chrono::nanoseconds(timestamp);
              if (timestamp > 0 && age > kPeriod) return;
              reference = sample.joint_positions;
              received = Clock::now();
              if (timestamp > 0 && age > 0ns)
                received -= std::chrono::duration_cast<Clock::duration>(age);
            });
    const auto deadline = Clock::now() + 5s;
    while (client.Running() && reference.empty() && Clock::now() < deadline) {
      rclcpp::spin_some(client.node());
      std::this_thread::sleep_for(5ms);
    }
    if (reference.empty()) throw std::runtime_error("未收到实测关节位置");
    srv::SolveIkPos::Request ik;
    ik.max_position_error = 0.0005;
    ik.max_orientation_error = 0.1 * kRad;
    ik.max_iterations = 100;
    srv::FollowJoint::Request follow;
    follow.velocity = 0.15;
    follow.acceleration = 0.5;
    std::mt19937 rng(std::random_device{}());
    std::uniform_real_distribution<double> offset(-0.05, 0.05);
    std::uniform_real_distribution<double> angle(-15.0 * kRad, 15.0 * kRad);
    std::size_t cycles = 0, accepted = 0, skipped = 0, overruns = 0;
    auto next = Clock::now();
    auto report = next;
    int last_error = 0;
    std::cout << "开始 10 Hz 双臂跟随，Ctrl+C 停止\n";
    while (client.Running()) {
      auto targets = center;
      for (auto& pose : targets) {
        for (std::size_t j = 0; j < 6; ++j) {
          pose.data[j] += j < 3 ? offset(rng) : angle(rng);
        }
      }
      ++cycles;
      rclcpp::spin_some(client.node());
      bool valid = reference.size() == preset.size() &&
                   Clock::now() - received <= kPeriod;
      for (const double q : reference) valid = valid && std::isfinite(q);
      if (valid) {
        ik.ref_joint_positions = reference;
        ik.target_poses = targets;
        const auto solution =
            client.Call<srv::SolveIkPos>("Algo/SolveIkPos", ik, 5000, false);
        last_error = solution->error_code;
        const auto& q = solution->result_joint_positions;
        valid = last_error == 0 && q.size() == names.size();
        for (std::size_t i = 0; valid && i < q.size(); ++i) {
          valid = std::isfinite(q[i]) && q[i] >= lower[i] + kMargin &&
                  q[i] <= upper[i] - kMargin;
        }
        if (valid) follow.joint_positions = q;
      }
      if (!client.Running()) break;
      if (valid) {
        last_error = client
                         .Call<srv::FollowJoint>("Motion/FollowJoint", follow,
                                                 5000, false)
                         ->error_code;
        if (last_error != 0 && last_error != kPlanningFailed)
          throw std::runtime_error("FollowJoint 失败，错误码=" +
                                   std::to_string(last_error));
      }
      if (valid && last_error == 0)
        ++accepted;
      else
        ++skipped;
      const auto now = Clock::now();
      const auto elapsed = std::chrono::duration<double>(now - report).count();
      if (elapsed >= 1.0 || once) {
        if (client.Call<srv::GetPlannerStatus>("Motion/GetPlannerStatus")
                ->status == -1)
          throw std::runtime_error("跟随规划状态异常");
        if (!once) std::cout << cycles / elapsed << " Hz，";
        std::cout << "接受=" << accepted << "，跳过=" << skipped
                  << "，周期超时=" << overruns << "，最近错误码=" << last_error
                  << '\n';
        if (once) break;
        cycles = accepted = skipped = overruns = 0;
        report = now;
      }
      // 本周期超时时不补发积压目标。
      next += kPeriod;
      if (Clock::now() > next) {
        ++overruns;
        next = Clock::now();
      }
      std::this_thread::sleep_until(next);
    }
    client.Stop();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
