/**
 * @brief 演示加载地图、等待定位有效后执行底盘导航。
 *
 * 调用流程：创建并启动 RobotClient，获取 Chassis、Manager、Motion、State
 * 和 Slam 接口，调用 ClearFaults()、GetSafetyState()、PowerOn() 准备底盘，
 * 调用 Slam::LoadMap() 加载地图并等待 GetBasePose() 有效，再调用
 * MoveHolonomicInMap() 导航；运行期间通过 GetSlamMode()、
 * GetNavigationStatus() 和 GetBasePose() 查询状态，退出时停止 SLAM 和运动、
 * 下电并调用 client.Stop()。
 *
 * 用法：chassis_example_localization_navigation <chassis_id> <domain_id> [地图名称]。
 * 前两个参数依次为底盘 ID 和 DDS 域号。
 * 省略地图名称时使用控制器当前加载的地图。
 */

#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>

#include "modi_sdk/robot_client.hpp"

namespace {

constexpr modi_sdk::ChassisBasePose kTarget{0.0, 0.0, 0.0, true};
std::atomic<bool> g_running{true};

// Ctrl-C 后让定位或导航循环结束，主流程负责清理 SDK 和底盘状态。
void Stop(int) { g_running.store(false); }

}  // namespace

int main(int argc, char** argv) {
  const bool help = argc > 1 && (std::string_view(argv[1]) == "--help" ||
                                 std::string_view(argv[1]) == "-h");
  if (argc < 3 || help) {
    (help ? std::cout : std::cerr)
        << "用法 " << argv[0] << " <chassis_id> <domain_id> [地图名称]\n";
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
  if (argc > 4 || (argc == 4 && (argv[3][0] == '\0' || argv[3][0] == '-'))) {
    std::cerr << "请在域号后提供一个有效的地图名称。\n";
    return 2;
  }
  std::string map_name = argc == 4 ? argv[3] : "";
  // 注册信号处理，允许用户按 Ctrl-C 安全退出。
  std::signal(SIGINT, Stop);
  std::signal(SIGTERM, Stop);

  // 1. 创建并启动 SDK 客户端。
  modi_sdk::RobotClient::Config config;
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  modi_sdk::RobotClient client(config);
  if (!client.Start()) {
    std::cerr << "RobotClient::Start() 失败\n";
    return 1;
  }

  // 2. 获取底盘管理、运动、状态和 SLAM 接口。
  auto chassis = client.Chassis();
  auto manager = chassis->Manager();
  auto motion = chassis->Motion();
  auto state = chassis->State();
  auto slam = chassis->Slam();
  if (map_name.empty()) {
    modi_sdk::GridMapInfo current_map;
    if (slam->GetCurrentMapInfo(current_map) != 0 || current_map.name.empty()) {
      std::cerr << "没有可用的当前地图，请在域号后指定地图名称。\n";
      client.Stop();
      return 1;
    }
    map_name = current_map.name;
  }

  // 3. 加载地图和导航前，先清除故障、确认安全状态正常并给底盘上电。
  modi_sdk::SafetyState safety_state = modi_sdk::SafetyState::kUnknown;
  if (manager->ClearFaults() != 0 ||
      manager->GetSafetyState(safety_state) != 0 ||
      safety_state != modi_sdk::SafetyState::kNormal ||
      manager->PowerOn() != 0) {
    std::cerr << "底盘准备失败\n";
    client.Stop();
    return 1;
  }

  // 4. 按名称加载 system 端地图，再显式切换到底盘定位模式。
  int localization_result = slam->LoadMap(map_name);
  if (localization_result == 0) {
    localization_result = slam->SetSlamMode(modi_sdk::SlamMode::kLocalization);
  }
  if (localization_result != 0) {
    std::cerr << "LoadMap/SetSlamMode failed: " << localization_result << '\n';
    (void)motion->StopMotion();
    (void)manager->PowerOff();
    client.Stop();
    return 1;
  }
  std::cout << "Localization started with map: " << map_name << '\n';
  std::cout << "Waiting for a valid localization pose...\n";

  // 5. 通过 GetSlamMode() 确认定位模式，并通过 GetBasePose() 等待有效位姿。
  bool localized = false;
  const auto localization_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(120);
  while (g_running.load() &&
         std::chrono::steady_clock::now() < localization_deadline) {
    modi_sdk::SlamMode slam_mode = modi_sdk::SlamMode::kIdle;
    if (slam->GetSlamMode(slam_mode) != 0 ||
        slam_mode != modi_sdk::SlamMode::kLocalization) {
      break;
    }
    modi_sdk::ChassisBasePose pose;
    const int pose_result = state->GetBasePose(pose);
    if (pose_result == 0 && pose.valid && std::isfinite(pose.x) &&
        std::isfinite(pose.y) && std::isfinite(pose.yaw)) {
      std::cout << "Localization ready: pose=(" << pose.x << ", " << pose.y
                << ", " << pose.yaw << ")\n";
      localized = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }
  if (!localized) {
    std::cerr << "Localization did not become valid within 120 seconds; "
                 "verify the MID360 power and network connection.\n";
    (void)motion->StopMotion();
    (void)slam->SetSlamMode(modi_sdk::SlamMode::kIdle);
    (void)manager->PowerOff();
    client.Stop();
    return 1;
  }

  // 6. 定位有效后调用 MoveHolonomicInMap() 发送地图导航目标。
  std::cout << "Navigating to target=(0, 0, 0)\n";
  const int navigation_result = motion->MoveHolonomicInMap(kTarget);
  if (navigation_result != 0) {
    std::cerr << "MoveHolonomicInMap failed: " << navigation_result << '\n';
    (void)motion->StopMotion();
    (void)slam->SetSlamMode(modi_sdk::SlamMode::kIdle);
    (void)manager->PowerOff();
    client.Stop();
    return 1;
  }

  // 7. 通过 State API 轮询导航状态和当前位姿，直到完成、失败或超时。
  const auto navigation_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(120);
  bool observed_running = false;
  while (g_running.load() &&
         std::chrono::steady_clock::now() < navigation_deadline) {
    modi_sdk::SlamMode slam_mode = modi_sdk::SlamMode::kIdle;
    if (slam->GetSlamMode(slam_mode) != 0 ||
        slam_mode != modi_sdk::SlamMode::kLocalization) {
      break;
    }
    modi_sdk::ChassisNavigationStatus status =
        modi_sdk::ChassisNavigationStatus::kUnknown;
    modi_sdk::ChassisBasePose pose;
    const int status_result = state->GetNavigationStatus(status);
    const int pose_result = state->GetBasePose(pose);
    if (status_result != 0 || pose_result != 0) {
      std::cerr << "导航状态查询失败：" << status_result << "，定位查询结果："
                << pose_result << '\n';
      break;
    }
    std::cout << "navigation=" << static_cast<int>(status) << " pose=("
              << pose.x << ", " << pose.y << ", " << pose.yaw << ")\n";
    if (status == modi_sdk::ChassisNavigationStatus::kRunning) {
      observed_running = true;
    }
    const bool at_target =
        pose.valid &&
        std::hypot(pose.x - kTarget.x, pose.y - kTarget.y) < 0.08 &&
        std::abs(std::remainder(pose.yaw - kTarget.yaw, 2.0 * M_PI)) < 0.08;
    if (status == modi_sdk::ChassisNavigationStatus::kFinished &&
        (observed_running || at_target)) {
      // 导航完成后停止运动、下电并关闭 SDK 客户端。
      std::cout << "Navigation finished\n";
      (void)motion->StopMotion();
      (void)slam->SetSlamMode(modi_sdk::SlamMode::kIdle);
      (void)manager->PowerOff();
      client.Stop();
      return 0;
    }
    if (status == modi_sdk::ChassisNavigationStatus::kError) {
      std::cerr << "Navigation failed\n";
      (void)motion->StopMotion();
      (void)slam->SetSlamMode(modi_sdk::SlamMode::kIdle);
      (void)manager->PowerOff();
      client.Stop();
      return 1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  // 中断、模式异常或超时时，都执行统一的停止、下电和退出流程。
  if (!g_running.load())
    std::cerr << "Interrupted by user\n";
  else {
    modi_sdk::SlamMode slam_mode = modi_sdk::SlamMode::kIdle;
    if (slam->GetSlamMode(slam_mode) != 0 ||
        slam_mode != modi_sdk::SlamMode::kLocalization) {
      std::cerr << "Localization process exited unexpectedly\n";
    } else {
      std::cerr << "Navigation timed out after 120 seconds\n";
    }
  }
  (void)motion->StopMotion();
  (void)slam->SetSlamMode(modi_sdk::SlamMode::kIdle);
  (void)manager->PowerOff();
  client.Stop();
  return 1;
}
