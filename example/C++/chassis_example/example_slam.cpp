/**
 * @brief 演示通过 MODI SDK 启动和停止建图或定位。
 *
 * 调用流程：创建并启动 RobotClient，通过 client.Chassis()->Slam() 获取
 * Slam 接口。建图时由 system 管理临时目录，Ctrl-C 后按名称同步保存；
 * 定位时先按名称加载地图，再显式切换到定位模式。
 *
 * 用法：chassis_example_slam <chassis_id> <domain_id> [mapping|localization] [地图名称]
 * 前两个参数依次为底盘 ID 和 DDS 域号。
 */

#include <atomic>
#include <charconv>
#include <chrono>
#include <csignal>
#include <ctime>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "modi_sdk/robot_client.hpp"

namespace {
std::atomic<bool> g_running{true};

// Ctrl-C 后结束建图或定位等待循环。
void Stop(int) { g_running.store(false); }
}  // namespace

int main(int argc, char** argv) {
  const bool help = argc > 1 && (std::string_view(argv[1]) == "--help" ||
                                 std::string_view(argv[1]) == "-h");
  if (argc < 3 || help) {
    (help ? std::cout : std::cerr)
        << "用法 " << argv[0]
        << " <chassis_id> <domain_id> [mapping|localization] [地图名称]\n";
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
  const std::string mode = argc > 3 ? argv[3] : "mapping";
  if (argc > 5 || (mode != "mapping" && mode != "localization") ||
      (argc == 5 && (argv[4][0] == '\0' || argv[4][0] == '-'))) {
    std::cerr << "可选参数为 [mapping|localization] [地图名称]。\n";
    return 2;
  }
  std::string map_name = argc == 5 ? argv[4] : "";

  // 注册信号处理，允许用户按 Ctrl-C 停止当前 SLAM 模式。
  std::signal(SIGINT, Stop);
  std::signal(SIGTERM, Stop);

  // 1. 创建并启动 SDK 客户端。
  modi_sdk::RobotClient::Config config;
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  modi_sdk::RobotClient client(config);
  if (!client.Start()) {
    std::cerr << "RobotClient::Start failed\n";
    return 1;
  }

  // 2. 获取底盘接口，再获取 SLAM 接口。
  auto chassis = client.Chassis();
  auto slam = chassis->Slam();

  // 地图列表由 chassis system 扫描和校验；SDK 客户端不读取本机地图目录。
  std::vector<std::string> maps;
  const int list_ret = slam->GetMapList(maps);
  if (list_ret == modi_sdk::ToInt(modi_sdk::SdkError::kOk)) {
    std::cout << "available maps:";
    for (const auto& name : maps) std::cout << ' ' << name;
    std::cout << '\n';
  } else {
    std::cerr << "GetMapList failed: " << list_ret << '\n';
  }

  if (map_name.empty()) {
    if (mode == "mapping") {
      map_name = "modi_map_" + std::to_string(std::time(nullptr));
      std::cout << "建图保存名称 " << map_name << '\n';
    } else {
      modi_sdk::GridMapInfo current_map;
      if (slam->GetCurrentMapInfo(current_map) != 0 || current_map.name.empty()) {
        std::cerr << "没有可用的当前地图，请在 localization 后指定地图名称。\n";
        client.Stop();
        return 1;
      }
      map_name = current_map.name;
    }
  }

  // 3. 定位模式先让 system 按名称加载正式地图。
  if (mode == "localization") {
    const int load_ret = slam->LoadMap(map_name);
    if (load_ret != 0) {
      std::cerr << "LoadMap failed: " << load_ret << '\n';
      client.Stop();
      return 1;
    }
  }

  // 4. 将命令行参数转换为 SDK 的 SLAM 模式枚举并启动。
  const auto selected_mode = mode == "mapping"
                                 ? modi_sdk::SlamMode::kMapping
                                 : modi_sdk::SlamMode::kLocalization;
  const int start_ret = slam->SetSlamMode(selected_mode);
  if (start_ret != 0) {
    std::cerr << "Start " << mode << " failed: " << start_ret << '\n';
    client.Stop();
    return 1;
  }

  // 定位模式下，名称与原始二维栅格由同一个 system 快照返回。
  if (mode == "localization") {
    modi_sdk::GridMapInfo current_map;
    const int map_ret = slam->GetCurrentMapInfo(current_map);
    if (map_ret == modi_sdk::ToInt(modi_sdk::SdkError::kOk)) {
      std::cout << "current map: " << current_map.name << " ("
                << current_map.width << 'x' << current_map.height << ")\n";
    } else {
      std::cerr << "GetCurrentMapInfo failed: " << map_ret << '\n';
    }
  }

  std::cout << mode << " started. Press Ctrl-C to stop.\n";
  const auto expected_mode = mode == "mapping"
                                 ? modi_sdk::SlamMode::kMapping
                                 : modi_sdk::SlamMode::kLocalization;
  // 5. 通过 GetSlamMode() 等待服务端保持在目标模式。
  while (g_running.load()) {
    modi_sdk::SlamMode current_mode = modi_sdk::SlamMode::kIdle;
    const int state_ret = slam->GetSlamMode(current_mode);
    if (state_ret != 0 || current_mode != expected_mode) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  // 6. 建图同步保存；定位则显式切回空闲模式。
  const int finish_ret = mode == "mapping"
                             ? slam->SaveMapping(map_name)
                             : slam->SetSlamMode(modi_sdk::SlamMode::kIdle);
  std::cout << (mode == "mapping" ? "SaveMapping" : "SetSlamMode(kIdle)")
            << " ret=" << finish_ret << '\n';

  client.Stop();
  return finish_ret == 0 ? 0 : 1;
}
