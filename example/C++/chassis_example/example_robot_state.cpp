/**
 * @brief 演示通过 MODI SDK 读取移动底盘实时状态。
 *
 * 调用流程：创建并启动 modi_sdk::RobotClient，通过 client.Chassis()
 * 获取底盘接口，再通过 chassis->State() 获取状态接口，循环调用
 * GetBaseVelocity()、GetBasePose()、GetNavigationStatus()、
 * GetSteeringPositions()、GetWheelPositions()、GetWheelSpeeds()、
 * 电流/电压/温度、电池、GetServoState() 和故障码
 * 查询 API 读取状态。
 *
 * 原始点云在 Start() 前通过 RegisterSubscriber() 注册订阅，回调先检查
 * ReceivedSequence()，有新消息时再通过 Value<LidarPointCloud>() 读取完整点云。
 * 示例仅打印每个雷达的坐标系、源时间戳和点数。
 *
 * 用法：chassis_example_robot_state <chassis_id> <domain_id>。
 * 前两个参数依次为底盘 ID 和 DDS 域号。
 * 按 Ctrl-C 结束状态读取，最后调用 client.Stop()。
 */

#include <atomic>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "modi_sdk/robot_client.hpp"
#include "modi_type_def.h"

namespace {

std::atomic<bool> g_running{true};

// Ctrl-C 后让状态读取循环结束，主流程负责停止 SDK 客户端。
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

  // 注册信号处理，允许用户按 Ctrl-C 结束实时状态读取。
  std::signal(SIGINT, Stop);
  std::signal(SIGTERM, Stop);

  // 1. 创建并启动 SDK 客户端。
  modi_sdk::RobotClient::Config config;
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  modi_sdk::RobotClient client(config);

  // 复用同一客户端，在启动前注册原始点云订阅。
  const std::string lidar_topic = "/Chassis/State/LidarPointCloud";
  const int subscribe_result = client.RegisterSubscriber(
      {lidar_topic},
      [lidar_topic, last_sequence = std::uint64_t{0}](
          const modi_sdk::Parser& parser) mutable {
        const auto sequence = parser.ReceivedSequence(lidar_topic);
        if (sequence == 0 || sequence == last_sequence) return;

        const auto cloud = parser.Value<LidarPointCloud>(lidar_topic);
        last_sequence = sequence;
        for (const auto& frame : cloud.frames()) {
          std::cout << "lidar_point_cloud: frame_id=" << frame.frame_id()
                    << " timestamp_ns=" << frame.timestamp_ns()
                    << " points=" << frame.points().size() << '\n';
          // frame.points() 保留全部点，可遍历并读取每个点的 x()、y()、z()、
          // intensity() 和 offset_ms()；回调中避免逐点打印或执行耗时处理。
        }
      });
  if (subscribe_result != 0) {
    std::cerr << "原始点云订阅注册失败：" << subscribe_result << '\n';
    return 1;
  }

  if (!client.Start()) {
    std::cerr << "RobotClient::Start() 失败\n";
    return 1;
  }

  // 2. 获取底盘接口和状态接口。
  auto chassis = client.Chassis();
  auto state = chassis->State();

  // 循环读取状态，每次查询成功后才展示对应业务数据。
  while (g_running.load()) {
    modi_sdk::ChassisBaseVelocity base_velocity;
    if (const int result = state->GetBaseVelocity(base_velocity); result == 0) {
      std::cout << "base_velocity: " << base_velocity.linear_x << ", "
                << base_velocity.linear_y << ", " << base_velocity.angular_z
                << '\n';
    } else {
      std::cerr << "GetBaseVelocity 失败：" << result << '\n';
    }
    modi_sdk::ChassisBasePose base_pose;
    if (const int result = state->GetBasePose(base_pose); result == 0) {
      std::cout << "base_pose: " << base_pose.x << ", " << base_pose.y << ", "
                << base_pose.yaw << " valid=" << base_pose.valid << '\n';
    } else {
      std::cerr << "GetBasePose 失败：" << result << '\n';
    }
    modi_sdk::ChassisNavigationStatus navigation_status =
        modi_sdk::ChassisNavigationStatus::kUnknown;
    if (const int result = state->GetNavigationStatus(navigation_status);
        result == 0) {
      std::cout << "navigation_status: " << static_cast<int>(navigation_status)
                << '\n';
    } else {
      std::cerr << "GetNavigationStatus 失败：" << result << '\n';
    }

    std::vector<double> steering_positions;
    if (const int result = state->GetSteeringPositions(steering_positions);
        result == 0) {
      std::cout << "steering_positions:";
      for (const auto value : steering_positions) std::cout << ' ' << value;
      std::cout << '\n';
    } else {
      std::cerr << "GetSteeringPositions 失败：" << result << '\n';
    }

    std::vector<double> wheel_positions;
    if (const int result = state->GetWheelPositions(wheel_positions);
        result == 0) {
      std::cout << "wheel_positions:";
      for (const auto value : wheel_positions) std::cout << ' ' << value;
      std::cout << '\n';
    } else {
      std::cerr << "GetWheelPositions 失败：" << result << '\n';
    }

    std::vector<double> wheel_speeds;
    if (const int result = state->GetWheelSpeeds(wheel_speeds); result == 0) {
      std::cout << "wheel_speeds:";
      for (const auto value : wheel_speeds) std::cout << ' ' << value;
      std::cout << '\n';
    } else {
      std::cerr << "GetWheelSpeeds 失败：" << result << '\n';
    }

    std::vector<double> joint_currents;
    if (const int result = state->GetJointsCurrents(joint_currents);
        result == 0) {
      std::cout << "joint_currents:";
      for (const auto value : joint_currents) std::cout << ' ' << value;
      std::cout << '\n';
    } else {
      std::cerr << "GetJointsCurrents 失败：" << result << '\n';
    }

    std::vector<double> joint_voltages;
    if (const int result = state->GetJointsVoltages(joint_voltages);
        result == 0) {
      std::cout << "joint_voltages:";
      for (const auto value : joint_voltages) std::cout << ' ' << value;
      std::cout << '\n';
    } else {
      std::cerr << "GetJointsVoltages 失败：" << result << '\n';
    }

    std::vector<double> joint_temperatures;
    if (const int result = state->GetJointsTemperatures(joint_temperatures);
        result == 0) {
      std::cout << "joint_temperatures:";
      for (const auto value : joint_temperatures) std::cout << ' ' << value;
      std::cout << '\n';
    } else {
      std::cerr << "GetJointsTemperatures 失败：" << result << '\n';
    }

    std::vector<double> battery_currents;
    if (const int result = state->GetBatteryCurrents(battery_currents);
        result == 0) {
      std::cout << "battery_currents:";
      for (const auto value : battery_currents) std::cout << ' ' << value;
      std::cout << '\n';
    } else {
      std::cerr << "GetBatteryCurrents 失败：" << result << '\n';
    }

    std::vector<double> battery_voltages;
    if (const int result = state->GetBatteryVoltages(battery_voltages);
        result == 0) {
      std::cout << "battery_voltages:";
      for (const auto value : battery_voltages) std::cout << ' ' << value;
      std::cout << '\n';
    } else {
      std::cerr << "GetBatteryVoltages 失败：" << result << '\n';
    }

    std::vector<double> battery_soc;
    if (const int result = state->GetBatterySoc(battery_soc); result == 0) {
      std::cout << "battery_soc:";
      for (const auto value : battery_soc) std::cout << ' ' << value;
      std::cout << '\n';
    } else {
      std::cerr << "GetBatterySoc 失败：" << result << '\n';
    }

    std::vector<double> battery_temperatures;
    if (const int result = state->GetBatteryTemperatures(battery_temperatures);
        result == 0) {
      std::cout << "battery_temperatures:";
      for (const auto value : battery_temperatures) std::cout << ' ' << value;
      std::cout << '\n';
    } else {
      std::cerr << "GetBatteryTemperatures 失败：" << result << '\n';
    }

    std::vector<modi_sdk::ServoState> servo_states;
    if (const int result = state->GetServoState(servo_states); result == 0) {
      std::cout << "servo_states:";
      for (const auto value : servo_states)
        std::cout << ' ' << static_cast<int>(value);
      std::cout << '\n';
    } else {
      std::cerr << "GetServoState 失败：" << result << '\n';
    }

    std::vector<modi_sdk::FaultCode> fault_codes;
    if (const int result = state->GetJointFaultCode(fault_codes); result == 0) {
      std::cout << "fault_codes:";
      for (const auto value : fault_codes)
        std::cout << ' ' << static_cast<int>(value);
      std::cout << '\n';
    } else {
      std::cerr << "GetJointFaultCode 失败：" << result << '\n';
    }

    std::vector<modi_sdk::FaultCode> emcy_codes;
    if (const int result = state->GetJointEmcyCode(emcy_codes); result == 0) {
      std::cout << "emcy_codes:";
      for (const auto value : emcy_codes)
        std::cout << ' ' << static_cast<int>(value);
      std::cout << '\n';
    } else {
      std::cerr << "GetJointEmcyCode 失败：" << result << '\n';
    }

    std::vector<modi_sdk::WarningCode> warning_codes;
    if (const int result = state->GetJointWarningCode(warning_codes);
        result == 0) {
      std::cout << "warning_codes:";
      for (const auto value : warning_codes)
        std::cout << ' ' << static_cast<int>(value);
      std::cout << '\n';
    } else {
      std::cerr << "GetJointWarningCode 失败：" << result << '\n';
    }

    modi_sdk::Path2D path;
    if (const int result = state->GetGlobalPath(path); result == 0) {
      std::cout << "global_path: " << path.size() << " points\n";
    } else {
      std::cerr << "GetGlobalPath 失败：" << result << '\n';
    }
    std::cout << "---\n";
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  // 5. 状态读取结束后停止 SDK 客户端。
  client.Stop();
  return 0;
}
