/**
 * @brief 演示通过 MODI SDK 管理移动底盘。
 *
 * 调用流程：
 * 1. 创建并启动 modi_sdk::RobotClient。
 * 2. 通过 client.Chassis() 获取底盘接口，再获取 Manager 子接口。
 * 3. 直接调用 Manager API 读取 Domain ID、清除故障、读取状态、
 *    上下电以及触发/解除急停。
 * 4. 完成操作后调用 client.Stop() 关闭 SDK 客户端。
 *
 * 命令行参数：
 * - <chassis_id> <domain_id>：依次演示清故障、状态读取和上下电。
 * - <chassis_id> <domain_id> estop-on / estop-off：触发或解除急停。
 * - <chassis_id> <domain_id> set-domain <id>：修改 DDS Domain ID，重启后生效。
 * 前两个参数依次为底盘 ID 和 DDS 域号。
 */

#include <charconv>
#include <iostream>
#include <string>
#include <string_view>

#include "modi_sdk/robot_client.hpp"

int main(int argc, char** argv) {
  const bool help = argc > 1 && (std::string_view(argv[1]) == "--help" ||
                                 std::string_view(argv[1]) == "-h");
  if (argc < 3 || help) {
    (help ? std::cout : std::cerr)
        << "用法 " << argv[0]
        << " <chassis_id> <domain_id> [estop-on|estop-off|set-domain 新域号]\n";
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
  const std::string action = argc > 3 ? argv[3] : "";
  int new_domain_id = 0;
  if (action == "set-domain" && argc == 5) {
    const std::string value(argv[4]);
    const auto end = value.data() + value.size();
    const auto parsed = std::from_chars(value.data(), end, new_domain_id);
    if (parsed.ec != std::errc{} || parsed.ptr != end || new_domain_id < 0 ||
        new_domain_id > 232) {
      std::cerr << "新域号必须是 0～232 的整数。\n";
      return 2;
    }
  } else if (argc != 3 &&
             !(argc == 4 && (action == "estop-on" || action == "estop-off"))) {
    std::cerr << "可选参数为 estop-on、estop-off 或 set-domain 新域号。\n";
    return 2;
  }

  // 1. 创建并启动 SDK 客户端，建立与底盘服务的通信。
  modi_sdk::RobotClient::Config config;
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  modi_sdk::RobotClient client(config);
  if (!client.Start()) {
    std::cerr << "RobotClient::Start failed\n";
    return 1;
  }

  // 2. 通过 RobotClient 获取底盘接口，再获取底盘管理接口。
  auto chassis = client.Chassis();
  auto manager = chassis->Manager();

  // 3. 读取底盘当前配置的 DDS Domain ID。
  int current_domain_id = 0;
  const int domain_result = manager->GetDomainId(current_domain_id);
  if (domain_result == 0) {
    std::cout << "DomainId: " << current_domain_id << '\n';
  } else {
    std::cerr << "GetDomainId 失败：" << domain_result << '\n';
  }

  if (action == "set-domain") {
    std::cout << "SetDomainId(" << new_domain_id
              << "): " << manager->SetDomainId(new_domain_id) << '\n';
    client.Stop();
    return 0;
  }

  if (action == "estop-on" || action == "estop-off") {
    std::cout << "Estop: " << manager->Estop(action == "estop-on") << '\n';
    client.Stop();
    return 0;
  }

  // 4. 清除可恢复故障，并读取安全状态和底盘状态。
  std::cout << "ClearFaults: " << manager->ClearFaults() << '\n';
  modi_sdk::SafetyState safety_state = modi_sdk::SafetyState::kUnknown;
  modi_sdk::ChassisFsmState chassis_state = modi_sdk::ChassisFsmState::kUnknown;
  const int safety_error = manager->GetSafetyState(safety_state);
  const int chassis_error = manager->GetChassisState(chassis_state);
  if (safety_error == 0) {
    std::cout << "SafetyState: " << static_cast<int>(safety_state) << '\n';
  } else {
    std::cerr << "GetSafetyState 失败：" << safety_error << '\n';
  }
  if (chassis_error == 0) {
    std::cout << "ChassisState: " << static_cast<int>(chassis_state) << '\n';
  } else {
    std::cerr << "GetChassisState 失败：" << chassis_error << '\n';
  }

  // 5. 演示底盘上电和下电。
  std::cout << "PowerOn: " << manager->PowerOn() << '\n';
  std::cout << "PowerOff: " << manager->PowerOff() << '\n';

  // 6. 所有管理操作完成后停止 SDK 客户端。
  client.Stop();
  return 0;
}
