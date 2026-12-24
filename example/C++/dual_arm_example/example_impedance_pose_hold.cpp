// 双臂高刚度笛卡尔阻抗示例。先手动上电，运行后双臂移动到预设位并保持 TCP 位姿。
// Ctrl+C 退出阻抗，切回位置控制并保持供电。
// 用法：dual_arm_example_impedance_pose_hold <robot_id> [domain_id]

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <exception>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "modi_sdk/robot_client.hpp"
#include "modi_type_def.h"

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using modi_sdk::ControlMode;
constexpr char kTopic[] = "/Robot/Motion/ServoLine";
constexpr char kWrenchTopic[] = "/Robot/Force/RefPointWrenches";
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
volatile std::sig_atomic_t g_running = 1;
void HandleSignal(int) { g_running = 0; }

bool Ready(const std::shared_ptr<modi_sdk::RobotApi>& robot, ControlMode mode) {
  const auto modes = robot->State()->GetControlMode();
  return robot->Manager()->GetSafetyState() == modi_sdk::SafetyState::kNormal &&
         robot->Manager()->GetRobotState() == modi_sdk::RobotState::kRunning &&
         modes.size() == 2 && modes[0] == mode && modes[1] == mode;
}

bool Valid(const std::vector<double>& values, std::size_t size) {
  return values.size() == size &&
         std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}
}  // namespace

int main(int argc, char* argv[]) try {
  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);
  modi_sdk::RobotClient::Config config;
  const std::string domain = argc == 3 ? argv[2] : "0";
  const auto id = std::from_chars(domain.data(), domain.data() + domain.size(), config.domain_id);
  if (argc < 2 || argc > 3 || !*argv[1] || *argv[1] == '-' ||
      id.ec != std::errc{} || id.ptr != domain.data() + domain.size() || config.domain_id < 0 ||
      config.domain_id > 232) {
    std::cerr << "用法 " << argv[0] << " <robot_id> [domain_id]\n";
    return 2;
  }
  config.target_robot_id = argv[1];
  // 服务客户端订阅参考点六维力，主线程低频显示，不占用伺服发布线程。
  std::mutex wrench_mutex;
  Clock::time_point received_at{};
  WrenchArray latest;
  auto client = std::make_shared<modi_sdk::RobotClient>(config);
  const int sub = client->RegisterSubscriber(
      {kWrenchTopic}, [&](const modi_sdk::Parser& parser) {
        const auto stamp = std::chrono::milliseconds(parser.ReceivedAtMs(kWrenchTopic));
        std::lock_guard<std::mutex> lock(wrench_mutex);
        if (Clock::time_point(stamp) <= received_at) return;
        latest = parser.Value<WrenchArray>(kWrenchTopic);
        received_at = Clock::time_point(stamp);
      });
  if (sub != 0) std::cerr << "订阅末端力失败 " << sub << "，继续保持 TCP 位姿。\n";
  if (!client->Start()) {
    std::cerr << "RobotClient 启动失败\n";
    return 1;
  }
  const auto robot = client->Robot();
  const auto names = robot->Model()->GetArmNames();
  const double period = robot->Model()->GetControlPeriod();
  using Names = std::vector<std::string>;
  if (!(period > 0 && period <= 0.1) ||
      (names != Names{"left", "right"} && names != Names{"modi_dm3_l", "modi_dm3_r"} &&
       names != Names{"modi_coarm7_l", "modi_coarm7_r"})) {
    std::cerr << "请检查控制周期和双臂顺序，预设要求先左臂、后右臂\n";
    return 1;
  }

  // 1. 位置控制到预设，规划完成后检查实测关节角。
  const auto motion = robot->Motion();
  const auto state = robot->State();
  std::vector<double> preset{0, -30, 0, -90, 0, 30, 0, 0, 30, 0, 90, 0, -30, 0};
  for (double& q : preset) q *= kDegToRad;
  const auto at_preset = [&preset](const auto& joints) {
    return std::equal(joints.begin(), joints.end(), preset.begin(), preset.end(),
                      [](double q, double goal) { return std::abs(q - goal) <= 0.5 * kDegToRad; });
  };
  const auto initial = motion->GetPlannerStatus();
  const auto joints = state->GetActuatorJointPositions();
  if (initial == modi_sdk::PlannerStatus::kPlanning || initial == modi_sdk::PlannerStatus::kError ||
      !Ready(robot, ControlMode::kPositionControl) || !Valid(joints, preset.size())) {
    std::cerr << "请确认双臂处于位置控制、反馈正常且已结束当前运动\n";
    return 1;
  }

  if (!g_running) return 0;
  bool reached = at_preset(joints);
  try {
    // 已在预设位时跳过 MoveJoint，避免等待一条没有发出的指令。
    int move_result = 0;
    if (!reached) move_result = motion->MoveJoint(preset, 0.1, 0.2);
    if (move_result != 0) {
      std::cerr << "MoveJoint 失败 " << move_result << '\n';
      // 服务超时时指令可能已被接受，仍需在下方停止运动。
      if (move_result != modi_sdk::ToInt(modi_sdk::SdkError::kServiceTimeout)) return 1;
    }

    const auto deadline = Clock::now() + 60s;
    while (g_running && !reached && move_result == 0) {
      if (Clock::now() >= deadline) {
        std::cerr << "等待双臂到位超时\n";
        break;
      }
      const auto status = motion->GetPlannerStatus();
      const auto q = state->GetActuatorJointPositions();
      if (status == modi_sdk::PlannerStatus::kError || !Valid(q, preset.size()) ||
          !Ready(robot, ControlMode::kPositionControl)) {
        std::cerr << "定位期间规划、关节反馈或控制状态异常\n";
        break;
      }
      reached = status == modi_sdk::PlannerStatus::kFinished && at_preset(q);
      if (!reached) std::this_thread::sleep_for(20ms);
    }
  } catch (const std::exception& e) {
    std::cerr << "定位异常 " << e.what() << '\n';
  }
  if (!reached) {
    const int stop = motion->StopMotion();
    if (stop != 0) std::cerr << "StopMotion 失败 " << stop << '\n';
    return (g_running || stop != 0) ? 1 : 0;
  }
  if (!g_running) return 0;

  // 2. 到位后只读取一次双臂实测位姿，固定为阻抗目标。
  const auto hold_tcp_poses = state->GetEndEffectorPoses();
  if (!g_running) return 0;
  if (hold_tcp_poses.size() != 2 || !Valid(hold_tcp_poses[0], 6) ||
      !Valid(hold_tcp_poses[1], 6)) {
    std::cerr << "双臂 TCP 位姿无效\n";
    return 1;
  }

  // 3. 设置平移刚度 (N/m) 和旋转刚度 (Nm/rad)，启用笛卡尔阻抗。
  const auto force = robot->Force();
  const std::vector<double> stiffness{5000, 5000, 5000, 50, 50, 50};
  auto damping = stiffness;
  for (double& d : damping) d = 2 * std::sqrt(d);
  int ret = force->SetCartesianFcParams({damping, damping}, {stiffness, stiffness});
  if (ret != 0) {
    std::cerr << "SetCartesianFcParams 失败 " << ret << '\n';
    return 1;
  }
  if (!g_running) return 0;
  // 零空间只加阻尼，不将冗余关节拉回预设角度。
  const std::vector<double> null_damping(preset.size(), 1.0);
  const std::vector<double> null_stiffness(preset.size(), 0.0);
  ret = force->SetNullSpaceParams(null_damping, null_stiffness);
  if (ret != 0) {
    std::cerr << "SetNullSpaceParams 失败 " << ret << '\n';
    return 1;
  }
  if (!g_running) return 0;
  ret = force->FcEnable(modi_sdk::ControllerType::kCartesianImpedance);
  if (ret != 0) {
    std::cerr << "FcEnable 失败 " << ret << '\n';
    // 启用超时但已进入阻抗时仍需退出。
    if (ret == modi_sdk::ToInt(modi_sdk::SdkError::kServiceTimeout) &&
        state->GetControlMode() == std::vector<ControlMode>(2, ControlMode::kCartesianImpedance)) {
      if (int code = force->FcDisable()) std::cerr << "FcDisable 失败 " << code << '\n';
    }
    return 1;
  }

  int exit_code = 1;
  try {
    // 4. 独立客户端按控制周期发布目标，退出时先停发布，再通过服务客户端关闭阻抗。
    ServoLineCommand command;
    command.period(period);
    command.target_poses().resize(2);
    for (std::size_t i = 0; i < 2; ++i) command.target_poses()[i].data(hold_tcp_poses[i]);
    std::atomic<int> publish_error{0};
    config.spin_frequency_hz = 1.0 / period;
    auto servo_client = std::make_shared<modi_sdk::RobotClient>(config);
    auto publish = [&](modi_sdk::Publisher& pub) {
      if (int code = pub.Mutable(kTopic, command)) publish_error.store(code);
    };
    ret = servo_client->RegisterPublisher({kTopic}, publish);
    if (!g_running) {
      exit_code = 0;
    } else if (ret != 0) {
      std::cerr << "RegisterPublisher 失败 " << kTopic << "，错误码 " << ret << '\n';
    } else if (!Ready(robot, ControlMode::kCartesianImpedance)) {
      std::cerr << "未能确认双臂处于可运行的笛卡尔阻抗模式\n";
    } else if (!servo_client->Start()) {
      std::cerr << "伺服发布客户端 Start 失败\n";
    } else {
      std::cout << "保持双臂 TCP 目标位姿，零空间刚度为 0，阻尼为 1，Ctrl+C 退出。\n";
      auto last_display = Clock::now();
      std::cout << std::fixed << std::setprecision(2);
      while (g_running && !publish_error && Ready(robot, ControlMode::kCartesianImpedance)) {
        std::this_thread::sleep_for(150ms);
        if (sub != 0 || Clock::now() - last_display < 300ms) continue;
        WrenchArray sample;
        {
          std::lock_guard<std::mutex> lock(wrench_mutex);
          if (received_at > last_display) sample = latest;
        }
        last_display = Clock::now();
        const auto& pair = sample.wrenches();
        if (pair.size() != 2 || !Valid(pair[0].data(), 6) || !Valid(pair[1].data(), 6)) {
          std::cout << "双臂末端估计力暂不可用\n";
          continue;
        }
        for (std::size_t i = 0; i < pair.size(); ++i) {
          const auto& w = pair[i].data();
          std::cout << (i == 0 ? "左臂" : "  右臂")
                    << " Fxyz(N) " << w[0] << ' ' << w[1] << ' ' << w[2]
                    << " Mxyz(N·m) " << w[3] << ' ' << w[4] << ' ' << w[5];
        }
        std::cout << '\n';
      }
      if (publish_error) std::cerr << "更新 ServoLine 发布数据失败 " << publish_error.load() << '\n';
      else if (g_running) std::cerr << "双臂状态或控制模式异常\n";
      else exit_code = 0;
    }
    servo_client->Stop();
  } catch (const std::exception& e) {
    std::cerr << "阻抗保持异常 " << e.what() << '\n';
  }

  // 5. 先停止发布，再退出阻抗并保持当前位置。
  ret = force->FcDisable();
  if (ret != 0 || !Ready(robot, ControlMode::kPositionControl)) {
    std::cerr << "未能确认双臂切回位置控制，FcDisable 返回 " << ret << '\n';
    return 1;
  }
  client->Stop();
  return exit_code;
} catch (const std::exception& e) {
  std::cerr << "双臂阻抗示例异常 " << e.what() << '\n';
  return 1;
}
