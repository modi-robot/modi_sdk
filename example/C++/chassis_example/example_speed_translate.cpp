/**
 * @brief 演示使用 MODI SDK 设置底盘速度限制并进行平移控制。
 *
 * 前两个参数依次为底盘 ID 和 DDS 域号。
 *
 * 调用流程：创建并启动 modi_sdk::RobotClient，通过 client.Chassis()
 * 获取 Model、Manager、Motion 和 State 接口；调用 ClearFaults()、
 * GetSafetyState() 和 PowerOn() 准备底盘；调用
 * SetMaxBaseLinearSpeed() 修改本示例使用的线速度上限；周期性调用
 * SetTranslationVelocity(vx, vy) 发送平移速度；最后调用 StopMotion()、
 * PowerOff() 和 client.Stop()。
 *
 * 本示例发送 vx=0.2 m/s、vy=0.0 m/s，持续约 3 秒，并通过 State API
 * 读取底盘速度、伺服状态和故障码。SetMaxBaseLinearSpeed() 会修改底盘
 * 运行时速度上限，实际使用时应根据设备安全范围设置。
 */

#include <atomic>
#include <charconv>
#include <chrono>
#include <csignal>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "modi_sdk/robot_client.hpp"

namespace {

std::atomic<bool> g_running{true};

// Ctrl-C 后结束速度发送循环，主流程负责停止底盘并关闭 SDK。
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

  // 注册信号处理，允许用户提前结束速度测试。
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

  // 2. 获取模型、管理、运动和状态接口。
  auto chassis = client.Chassis();
  auto model = chassis->Model();
  auto manager = chassis->Manager();
  auto motion = chassis->Motion();
  auto state = chassis->State();

  // 3. 清除可恢复故障，并确认安全状态正常。
  const int ret = manager->ClearFaults();
  std::cout << "ClearFaults ret=" << ret << "\n";
  if (ret == modi_sdk::ToInt(modi_sdk::SdkError::kServiceTimeout)) {
    std::cerr << "Chassis service timed out. Start modi_chassis_node and "
                 "verify that the SDK and server use the same chassis_id "
                 "and DDS domain.\n";
    client.Stop();
    return 2;
  }
  modi_sdk::SafetyState safety_state = modi_sdk::SafetyState::kUnknown;
  modi_sdk::ChassisFsmState chassis_state = modi_sdk::ChassisFsmState::kUnknown;
  const int safety_error = manager->GetSafetyState(safety_state);
  const int chassis_error = manager->GetChassisState(chassis_state);
  if (safety_error == 0) {
    std::cout << "safety_fsm=" << static_cast<int>(safety_state) << '\n';
  } else {
    std::cerr << "GetSafetyState 失败：" << safety_error << '\n';
  }
  if (chassis_error == 0) {
    std::cout << "chassis_fsm=" << static_cast<int>(chassis_state) << '\n';
  } else {
    std::cerr << "GetChassisState 失败：" << chassis_error << '\n';
  }
  std::vector<modi_sdk::ServoState> servo_states;
  if (const int result = state->GetServoState(servo_states); result == 0) {
    std::cout << "servo_state:";
    for (const auto servo_state : servo_states) {
      std::cout << ' ' << static_cast<int>(servo_state);
    }
    std::cout << '\n';
  } else {
    std::cerr << "GetServoState 失败：" << result << '\n';
  }
  if (ret != 0 || safety_error != 0 ||
      safety_state != modi_sdk::SafetyState::kNormal) {
    std::cerr << "清除故障失败，或安全状态不是正常状态，停止上电流程。\n";
    client.Stop();
    return 1;
  }

  // 4. 调用 PowerOn() 给底盘上电，成功后才能发送运动指令。
  const int power_on_result = manager->PowerOn();
  std::cout << "PowerOn: " << power_on_result << '\n';
  if (power_on_result != 0) {
    client.Stop();
    return 1;
  }

  // 5. 准备 SetTranslationVelocity() 的目标速度和发送周期。
  constexpr double kVx = 0.2;  // m/s
  constexpr double kVy = 0.0;  // m/s
  constexpr auto kDuration = std::chrono::seconds(3);
  constexpr auto kCommandPeriod = std::chrono::milliseconds(100);

  // 修改底盘线速度上限，成功后 SetTranslationVelocity() 使用该配置。
  const int set_speed_result = model->SetMaxBaseLinearSpeed(kVx);
  std::cout << "SetMaxBaseLinearSpeed(" << kVx << "): " << set_speed_result
            << '\n';
  if (set_speed_result != 0) {
    (void)motion->StopMotion();
    (void)manager->PowerOff();
    client.Stop();
    return 1;
  }

  // 6. 周期性调用 SetTranslationVelocity(vx, vy) 发送平移速度。
  const auto deadline = std::chrono::steady_clock::now() + kDuration;
  while (g_running.load() && std::chrono::steady_clock::now() < deadline) {
    // 周期更新目标速度，停止时显式请求停车。
    const int result = motion->SetTranslationVelocity(kVx, kVy);
    if (result != 0) {
      std::cerr << "SetTranslationVelocity() 失败：" << result << '\n';
      (void)motion->StopMotion();
      (void)manager->PowerOff();
      client.Stop();
      return 1;
    }
    std::this_thread::sleep_for(kCommandPeriod);
  }

  // 7. 通过 State API 读取运动后的底盘实际速度。
  modi_sdk::ChassisBaseVelocity base_velocity;
  if (const int result = state->GetBaseVelocity(base_velocity); result == 0) {
    std::cout << "BaseVelocity: " << base_velocity.linear_x << ", "
              << base_velocity.linear_y << ", " << base_velocity.angular_z
              << '\n';
  } else {
    std::cerr << "GetBaseVelocity 失败：" << result << '\n';
  }

  // 8. 停止运动、底盘下电并关闭 SDK 客户端。
  std::cout << "StopMotion: " << motion->StopMotion() << '\n';
  std::cout << "PowerOff: " << manager->PowerOff() << '\n';
  client.Stop();
  return 0;
}
