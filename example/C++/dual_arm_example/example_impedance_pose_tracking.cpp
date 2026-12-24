// 双臂笛卡尔阻抗跟踪。先手动上电，Ctrl+C 退出后保持供电。
// 用法：dual_arm_example_impedance_pose_tracking <robot_id> <domain_id>

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <exception>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "modi_sdk/robot_client.hpp"
#include "modi_type_def.h"

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using modi_sdk::ControlMode;
constexpr char kTopic[] = "/Robot/Motion/ServoLine";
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

// 每段用 1.5 s 平滑地从 0 过渡到 1。
double SmoothStep(double t) {
  const double u = std::clamp(t / 1.5, 0.0, 1.0);
  return u * u * u * (10 + u * (-15 + 6 * u));
}
}  // namespace

int main(int argc, char* argv[]) {
  const bool help = argc > 1 && (std::string_view(argv[1]) == "--help" ||
                                 std::string_view(argv[1]) == "-h");
  if (argc != 3 || help) {
    (help ? std::cout : std::cerr)
        << "用法 " << argv[0] << " <robot_id> <domain_id>\n";
    return help ? 0 : 2;
  }
  const std::string device_id(argv[1]);
  const std::string_view domain(argv[2]);
  int domain_id = 0;
  const auto end = domain.data() + domain.size();
  const auto parsed = std::from_chars(domain.data(), end, domain_id);
  if (device_id.empty() || device_id.size() > 64 ||
      device_id.find_first_not_of(
          "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") !=
          std::string::npos ||
      parsed.ec != std::errc{} || parsed.ptr != end || domain_id < 0 ||
      domain_id > 232) {
    std::cerr
        << "设备 ID 应为 1～64 个字母、数字或下划线，域号应为 0～232 的整数\n";
    return 2;
  }
  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);
  modi_sdk::RobotClient::Config config;
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  auto client = std::make_shared<modi_sdk::RobotClient>(config);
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

  // 2. 控制器已返回世界系 TCP 位姿，直接作为 ServoLine 的初始目标。
  const auto tcp_center = state->GetEndEffectorPoses();
  if (!g_running) return 0;
  if (tcp_center.size() != 2 || !Valid(tcp_center[0], 6) || !Valid(tcp_center[1], 6)) {
    std::cerr << "双臂TCP 位姿无效\n";
    return 1;
  }

  // 3. 设置平移刚度 (N/m) 和旋转刚度 (Nm/rad)，启用笛卡尔阻抗。
  const auto force = robot->Force();
  const std::vector<double> stiffness{400, 400, 400, 10, 10, 10};
  auto damping = stiffness;
  for (double& d : damping) d = 2 * std::sqrt(d);
  int ret = force->SetCartesianFcParams({damping, damping}, {stiffness, stiffness});
  if (ret != 0) {
    std::cerr << "SetCartesianFcParams 失败 " << ret << '\n';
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
    for (std::size_t i = 0; i < 2; ++i) command.target_poses()[i].data(tcp_center[i]);
    std::atomic<int> publish_error{0};
    config.spin_frequency_hz = 1.0 / period;
    auto servo_client = std::make_shared<modi_sdk::RobotClient>(config);
    auto publish = [&, begin = Clock::time_point{}](modi_sdk::Publisher& pub) mutable {
      if (begin == Clock::time_point{}) begin = Clock::now();
      // 0–1.5 s 沿世界 Y 外移 50 mm，1.75–3.25 s 绕TCP 自身 X 轴旋转 30°。
      // 前两段结束后各保持 0.25 s，3.5–5 s 平移返回，5–6.5 s 姿态复原。
      const double t = std::fmod(std::chrono::duration<double>(Clock::now() - begin).count(), 6.5);
      const double dy = 0.05 * (SmoothStep(t) - SmoothStep(t - 3.5));
      const double roll = 30 * kDegToRad * (SmoothStep(t - 1.75) - SmoothStep(t - 5.0));
      for (std::size_t i = 0; i < 2; ++i) {
        auto& pose = command.target_poses()[i].data();
        pose[1] = tcp_center[i][1] + (i == 0 ? dy : -dy);
        pose[3] = tcp_center[i][3] + (i == 0 ? roll : -roll);
      }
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
      std::cout << "开始发布双臂阻抗目标，Ctrl+C 退出。\n";
      while (g_running && !publish_error && Ready(robot, ControlMode::kCartesianImpedance))
        std::this_thread::sleep_for(150ms);
      if (publish_error) std::cerr << "更新 ServoLine 发布数据失败 " << publish_error.load() << '\n';
      else if (g_running) std::cerr << "双臂状态或控制模式异常\n";
      else exit_code = 0;
    }
    servo_client->Stop();
  } catch (const std::exception& e) {
    std::cerr << "阻抗跟踪异常 " << e.what() << '\n';
  }

  // 5. 先停止发布，再退出阻抗并保持当前位置。
  ret = force->FcDisable();
  if (ret != 0 || !Ready(robot, ControlMode::kPositionControl)) {
    std::cerr << "未能确认双臂切回位置控制，FcDisable 返回 " << ret << '\n';
    return 1;
  }
  client->Stop();
  return exit_code;
}
