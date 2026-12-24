/**
 * @brief 演示使用 MODI SDK 控制全向底盘速度。
 *
 * 调用流程：创建并启动 RobotClient，获取 Chassis、Manager 和 Motion
 * 接口，调用 ClearFaults()、GetSafetyState() 和 PowerOn() 准备底盘，
 * 然后周期性调用 SetHolonomicVelocity(vx, vy, wz) 发送速度，最后调用
 * StopMotion()、PowerOff() 和 client.Stop()。
 *
 * 本示例发送 vx=0.1 m/s、vy=0.1 m/s、wz=0.15 rad/s，持续约 3 秒。
 * 前两个参数依次为底盘 ID 和 DDS 域号。
 */

#include <charconv>
#include <chrono>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>

#include "modi_sdk/robot_client.hpp"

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

  // 1. 创建并启动 SDK 客户端。
  modi_sdk::RobotClient::Config config;
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  modi_sdk::RobotClient client(config);
  if (!client.Start()) {
    std::cerr << "RobotClient::Start() 失败\n";
    return 1;
  }

  // 2. 获取底盘管理和运动控制接口。
  auto chassis = client.Chassis();
  auto manager = chassis->Manager();
  auto motion = chassis->Motion();

  // 3. 清除故障、确认安全状态正常并给底盘上电。
  modi_sdk::SafetyState safety_state = modi_sdk::SafetyState::kUnknown;
  if (manager->ClearFaults() != 0 ||
      manager->GetSafetyState(safety_state) != 0 ||
      safety_state != modi_sdk::SafetyState::kNormal ||
      manager->PowerOn() != 0) {
    std::cerr << "底盘准备失败\n";
    client.Stop();
    return 1;
  }

  // 4. 周期性调用 SetHolonomicVelocity(vx, vy, wz) 发送全向速度。
  // vx、vy 的单位为 m/s，wz 的单位为 rad/s。
  std::cout << "SetHolonomicVelocity(vx=0.1 m/s, vy=0.1 m/s, wz=0.15 rad/s)\n";
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (std::chrono::steady_clock::now() < deadline) {
    // 周期更新目标速度，停止时显式请求停车。
    const int result = motion->SetHolonomicVelocity(0.1, 0.1, 0.15);
    if (result != 0) {
      std::cerr << "SetHolonomicVelocity() 失败：" << result << '\n';
      (void)motion->StopMotion();
      (void)manager->PowerOff();
      client.Stop();
      return 1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  // 5. 速度测试完成后停止运动、下电并关闭 SDK 客户端。
  (void)motion->StopMotion();
  (void)manager->PowerOff();
  client.Stop();
  return 0;
}
