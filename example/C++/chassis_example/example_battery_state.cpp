/**
 * @brief 演示通过 MODI SDK 查询底盘电池状态。
 *
 * 调用流程：创建并启动 modi_sdk::RobotClient，通过 client.Chassis()
 * 获取底盘接口，再通过 chassis->State() 获取状态接口，
 * 分别调用电流、电压、SOC、温度、电池是否在位、充电器连接/充电/充满状态、
 * 错误/警告和充电器故障码接口，每轮查询结束后等待 1000 ms。
 * 数组顺序与服务端电池舱 battery.id 一致，只返回最新缓存值。
 *
 * CAN 接口在服务端 battery.bus 配置，客户端只通过 DDS 查询。
 * 前两个参数依次为底盘 ID 和 DDS 域号。
 * 按 Ctrl-C 结束读取，最后调用 client.Stop()。
 */

#include <atomic>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "modi_sdk/robot_client.hpp"

namespace {

std::atomic<bool> g_running{true};

// Ctrl-C 后结束读取循环，主流程负责停止 SDK 客户端。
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
  std::cout << std::boolalpha << std::fixed << std::setprecision(2);

  // 1. 使用命令行指定的底盘 ID 创建并启动 SDK 客户端。
  modi_sdk::RobotClient::Config config;
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  modi_sdk::RobotClient client(config);
  if (!client.Start()) {
    std::cerr << "RobotClient::Start() 失败\n";
    return 1;
  }

  // 2. 获取底盘接口和状态接口。
  auto chassis = client.Chassis();
  auto state = chassis->State();

  std::cout << "目标底盘: " << config.target_robot_id
            << ", DDS Domain ID: " << config.domain_id << '\n';
  std::cout << "分项读取底盘电池舱，顺序与 battery.id 一致，按 Ctrl-C 退出\n";
  std::cout << "电池舱数据和充电器故障码超过 8 秒未收到 CAN 报文时失效。\n";
  std::cout << "charging_state 为电池舱充电状态：未连接=无电池/充电器未接，"
               "已连接=尚未检测到充电电流，充电中=检测到充电电流，"
               "已充满=BMS 0x180 报告整组充电完成，映射当前参与充电舱，"
               "不是各舱独立满电报文，也不按 SOC 或低电流推断。\n";

  // 3. 按需调用独立接口，与电机电流/电压/温度的读取方式一致。
  while (g_running.load()) {
    std::vector<double> currents;
    if (const int result = state->GetBatteryCurrents(currents); result == 0) {
      std::cout << "current:";
      for (const auto value : currents) std::cout << ' ' << value << "A";
      std::cout << '\n';
    } else {
      std::cerr << "GetBatteryCurrents 失败：" << result << '\n';
    }
    if (!g_running.load()) break;
    std::vector<double> voltages;
    if (const int result = state->GetBatteryVoltages(voltages); result == 0) {
      std::cout << "voltage:";
      for (const auto value : voltages) std::cout << ' ' << value << "V";
      std::cout << '\n';
    } else {
      std::cerr << "GetBatteryVoltages 失败：" << result << '\n';
    }
    if (!g_running.load()) break;
    std::vector<double> soc;
    if (const int result = state->GetBatterySoc(soc); result == 0) {
      std::cout << "soc:";
      for (const auto value : soc) std::cout << ' ' << value << "%";
      std::cout << '\n';
    } else {
      std::cerr << "GetBatterySoc 失败：" << result << '\n';
    }
    if (!g_running.load()) break;
    std::vector<double> temperatures;
    if (const int result = state->GetBatteryTemperatures(temperatures);
        result == 0) {
      std::cout << "temperature:";
      for (const auto value : temperatures) std::cout << ' ' << value << "C";
      std::cout << '\n';
    } else {
      std::cerr << "GetBatteryTemperatures 失败：" << result << '\n';
    }
    if (!g_running.load()) break;
    std::vector<bool> present;
    if (const int result = state->HasBattery(present); result == 0) {
      std::cout << "has_battery:";
      for (const auto value : present) std::cout << ' ' << value << "";
      std::cout << '\n';
    } else {
      std::cerr << "HasBattery 失败：" << result << '\n';
    }
    if (!g_running.load()) break;
    std::vector<modi_sdk::ChargingState> charging_states;
    if (const int result = state->GetBatteryChargingStates(charging_states);
        result == 0) {
      std::cout << "charging_state:";
      for (const auto charging_state : charging_states) {
        switch (charging_state) {
          case modi_sdk::ChargingState::kNotConnected:
            std::cout << " 未连接";
            break;
          case modi_sdk::ChargingState::kConnected:
            std::cout << " 已连接";
            break;
          case modi_sdk::ChargingState::kCharging:
            std::cout << " 充电中";
            break;
          case modi_sdk::ChargingState::kFullyCharged:
            std::cout << " 已充满";
            break;
        }
      }
      std::cout << '\n';
    } else {
      std::cerr << "GetBatteryChargingStates 失败：" << result << '\n';
    }
    if (!g_running.load()) break;
    std::vector<std::uint32_t> error_bits;
    if (const int result = state->GetBatteryErrorBits(error_bits);
        result == 0) {
      std::cout << "error_bits:" << std::hex << std::showbase;
      for (const auto value : error_bits) std::cout << ' ' << value;
      std::cout << std::dec << std::noshowbase << '\n';
    } else {
      std::cerr << "GetBatteryErrorBits 失败：" << result << '\n';
    }
    if (!g_running.load()) break;
    std::vector<std::uint32_t> warning_bits;
    if (const int result = state->GetBatteryWarningBits(warning_bits);
        result == 0) {
      std::cout << "warning_bits:" << std::hex << std::showbase;
      for (const auto value : warning_bits) std::cout << ' ' << value;
      std::cout << std::dec << std::noshowbase << '\n';
    } else {
      std::cerr << "GetBatteryWarningBits 失败：" << result << '\n';
    }
    if (!g_running.load()) break;
    std::optional<std::uint8_t> charger_fault_code;
    const int charger_result = state->GetChargerFaultCode(charger_fault_code);
    if (charger_result != 0) {
      std::cerr << "GetChargerFaultCode 失败：" << charger_result << '\n';
    } else {
      std::cout << "charger_fault_code: ";
      if (charger_fault_code) {
        std::cout << "0x" << std::hex << std::setw(2) << std::setfill('0')
                  << static_cast<unsigned>(*charger_fault_code) << std::dec
                  << std::setfill(' ');
      } else {
        std::cout << "无有效报文";
      }
      std::cout << '\n';
    }
    std::cout << "---\n" << std::flush;
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  }

  // 4. 状态读取结束后停止 SDK 客户端。
  client.Stop();
  return 0;
}
