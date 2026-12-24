/**
 * @brief 演示通过 MODI SDK 读取底盘八路超声波雷达最新距离。
 *
 * 调用流程与其他底盘状态示例一致：创建并启动 RobotClient，通过
 * client.Chassis()->State() 获取状态接口，再调用
 * GetUltrasonicRadarData() 读取八路最新缓存。
 * 前两个参数依次为底盘 ID 和 DDS 域号。
 */

#include <atomic>
#include <charconv>
#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>

#include "modi_sdk/robot_client.hpp"

namespace {

std::atomic<bool> g_running{true};

void Stop(int) { g_running.store(false); }

}  // namespace

int main(int argc, char** argv) {
  const bool help = argc > 1 && (std::string_view(argv[1]) == "--help" ||
                                 std::string_view(argv[1]) == "-h");
  if (argc != 3 || help) {
    (help ? std::cout : std::cerr)
        << "用法 " << argv[0] << " <chassis_id> <domain_id>\n";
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

  std::signal(SIGINT, Stop);
  std::signal(SIGTERM, Stop);

  modi_sdk::RobotClient::Config config;
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  modi_sdk::RobotClient client(config);
  if (!client.Start()) {
    std::cerr << "RobotClient::Start() 失败\n";
    return 1;
  }

  auto state = client.Chassis()->State();
  std::cout << "读取底盘超声波雷达（单位 m），按 Ctrl-C 退出\n";

  while (g_running.load()) {
    modi_sdk::UltrasonicRadarData data;
    const int result = state->GetUltrasonicRadarData(data);
    if (result != 0) {
      std::cerr << "GetUltrasonicRadarData 失败：" << result << '\n';
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      continue;
    }
    std::cout << std::fixed << std::setprecision(3)
              << "distance_1=" << data.distance_1
              << " distance_2=" << data.distance_2
              << " distance_3=" << data.distance_3
              << " distance_4=" << data.distance_4
              << " distance_5=" << data.distance_5
              << " distance_6=" << data.distance_6
              << " distance_7=" << data.distance_7
              << " distance_8=" << data.distance_8 << "\n---\n"
              << std::flush;
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  client.Stop();
  return 0;
}
