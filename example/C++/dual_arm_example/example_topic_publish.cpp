#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

// DDS 生成的 Pose / PoseArray（Publisher::Mutable<PoseArray>(...)
// 在本文件实例化，需完整类型）。
#include "modi_sdk/robot_client.hpp"
#include "modi_type_def.h"

// example_topic_publish
// ----------------------
// 双臂场景：RegisterPublisher + RT 回调里 Publisher::Mutable 发布
// /Robot/Model/SetFbasePose（PoseArray）。 SetFbasePose 的 PoseArray 仍按「整机 /
// 多机」维度（每台机器人一个浮动基位姿），不是按单臂拆分。 单台时 poses 长度为
// 1；多台时须与 modi_config.yaml::robot_name 数量一致。

namespace {

std::atomic<bool> g_running{true};
void SignalHandler(int) { g_running.store(false); }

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
  signal(SIGINT, SignalHandler);
  signal(SIGTERM, SignalHandler);

  modi_sdk::RobotClient::Config cfg;
  cfg.target_robot_id = device_id;
  cfg.domain_id = domain_id;
  auto client = std::make_shared<modi_sdk::RobotClient>(cfg);

  std::atomic<int> seq{0};
  const int pub_ret = client->RegisterPublisher(
      {"/Robot/Model/SetFbasePose"}, [&seq](modi_sdk::Publisher& pub) {
        constexpr double kAmp = 1.57;
        constexpr int kPeriod = 5000;
        const int s = seq.fetch_add(1, std::memory_order_relaxed);
        const double t =
            static_cast<double>(s % kPeriod) / static_cast<double>(kPeriod);
        const double tri = 1.0 - std::abs(2.0 * t - 1.0);
        Pose pose0;
        pose0.data({0.0, 0.0, 0.0, kAmp * tri, 0.0, 0.0});
        Pose pose1;
        pose1.data({0.0, 0.0, 0.0, -kAmp * tri, 0.0, 0.0});
        PoseArray pose_array;
        pose_array.poses({std::move(pose0), std::move(pose1)});
        (void)pub.Mutable<PoseArray>("/Robot/Model/SetFbasePose", pose_array);
      });
  if (pub_ret != 0) {
    std::cerr
        << "RegisterPublisher failed (topic not in SDK publish registry?)\n";
    return 1;
  }

  if (!client->Start()) {
    std::cerr << "RobotClient::Start failed\n";
    return 1;
  }

  std::cerr << "Publishing /Robot/Model/SetFbasePose (roll 0<->1.57 and 0<->-1.57). "
               "Ctrl-C to stop.\n";
  while (g_running.load(std::memory_order_relaxed)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  client->Stop();
  std::cerr << "Done.\n";
  return 0;
}
