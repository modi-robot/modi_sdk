/**
 * @brief 演示通过 MODI SDK 读取移动底盘模型信息。
 *
 * 调用流程：创建并启动 modi_sdk::RobotClient，通过 client.Chassis()
 * 获取底盘接口，再通过 chassis->Model() 获取模型接口，最后直接调用
 * GetSteeringJointNames()、GetWheelJointNames()、GetWheelCount()、
 * GetWheelRadius()、GetControlPeriod() 和各种 GetMaxBase*() API 读取模型。
 * 读取完成后调用 client.Stop() 关闭 SDK 客户端。
 * 前两个参数依次为底盘 ID 和 DDS 域号。
 */

#include <charconv>
#include <iomanip>
#include <iostream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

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

  // 2. 获取底盘接口和模型接口。
  auto chassis = client.Chassis();
  auto model = chassis->Model();

  // 3. 读取转向关节名称，帮助用户确认底盘模型的关节拓扑。
  std::vector<std::string> steering_joint_names;
  if (const int result = model->GetSteeringJointNames(steering_joint_names);
      result != 0) {
    std::cerr << "GetSteeringJointNames 失败：" << result << '\n';
    client.Stop();
    return 1;
  }
  std::cout << "SteeringJointNames [" << steering_joint_names.size() << "]:";
  for (const auto& name : steering_joint_names) {
    std::cout << ' ' << name;
  }
  std::cout << '\n';

  // 4. 读取轮关节名称和轮组数量。
  std::vector<std::string> wheel_joint_names;
  if (const int result = model->GetWheelJointNames(wheel_joint_names);
      result != 0) {
    std::cerr << "GetWheelJointNames 失败：" << result << '\n';
    client.Stop();
    return 1;
  }
  std::cout << "WheelJointNames [" << wheel_joint_names.size() << "]:";
  for (const auto& name : wheel_joint_names) {
    std::cout << ' ' << name;
  }
  std::cout << '\n';

  // 5. 读取轮径、控制周期以及底盘速度和加速度限制。
  int wheel_count = 0;
  if (const int result = model->GetWheelCount(wheel_count); result != 0) {
    std::cerr << "GetWheelCount 失败：" << result << '\n';
    client.Stop();
    return 1;
  }
  std::cout << "WheelCount: " << wheel_count << '\n';
  double wheel_radius = 0;
  if (const int result = model->GetWheelRadius(wheel_radius); result != 0) {
    std::cerr << "GetWheelRadius 失败：" << result << '\n';
    client.Stop();
    return 1;
  }
  std::cout << "WheelRadius: " << wheel_radius << '\n';
  double control_period = 0;
  if (const int result = model->GetControlPeriod(control_period); result != 0) {
    std::cerr << "GetControlPeriod 失败：" << result << '\n';
    client.Stop();
    return 1;
  }
  std::cout << "ControlPeriod: " << control_period << '\n';
  double max_linear_speed = 0;
  if (const int result = model->GetMaxBaseLinearSpeed(max_linear_speed);
      result != 0) {
    std::cerr << "GetMaxBaseLinearSpeed 失败：" << result << '\n';
    client.Stop();
    return 1;
  }
  std::cout << "MaxBaseLinearSpeed: " << max_linear_speed << '\n';
  double max_angular_speed = 0;
  if (const int result = model->GetMaxBaseAngularSpeed(max_angular_speed);
      result != 0) {
    std::cerr << "GetMaxBaseAngularSpeed 失败：" << result << '\n';
    client.Stop();
    return 1;
  }
  std::cout << "MaxBaseAngularSpeed: " << max_angular_speed << '\n';
  double max_linear_accel = 0;
  if (const int result = model->GetMaxBaseLinearAccel(max_linear_accel);
      result != 0) {
    std::cerr << "GetMaxBaseLinearAccel 失败：" << result << '\n';
    client.Stop();
    return 1;
  }
  std::cout << "MaxBaseLinearAccel: " << max_linear_accel << '\n';
  double max_angular_accel = 0;
  if (const int result = model->GetMaxBaseAngularAccel(max_angular_accel);
      result != 0) {
    std::cerr << "GetMaxBaseAngularAccel 失败：" << result << '\n';
    client.Stop();
    return 1;
  }
  std::cout << "MaxBaseAngularAccel: " << max_angular_accel << '\n';

  // 6. 读取每个转向关节的位置限制。
  std::vector<std::pair<double, double>> steering_limits;
  if (const int result = model->GetSteeringPositionLimits(steering_limits);
      result != 0) {
    std::cerr << "GetSteeringPositionLimits 失败：" << result << '\n';
    client.Stop();
    return 1;
  }
  std::cout << std::fixed << std::setprecision(4)
            << "SteeringPositionLimits:\n";
  for (std::size_t i = 0; i < steering_limits.size(); ++i) {
    std::cout << "  steering[" << i << "]: [" << steering_limits[i].first
              << ", " << steering_limits[i].second << "]\n";
  }

  // 7. 读取每个轮组相对于底盘坐标系的安装位姿。
  std::vector<std::vector<double>> wheel_mount_poses;
  if (const int result = model->GetWheelMountPoses(wheel_mount_poses);
      result != 0) {
    std::cerr << "GetWheelMountPoses 失败：" << result << '\n';
    client.Stop();
    return 1;
  }
  std::cout << "WheelMountPoses:\n";
  for (std::size_t i = 0; i < wheel_mount_poses.size(); ++i) {
    std::cout << "  wheel[" << i << "]:";
    for (const double value : wheel_mount_poses[i]) {
      std::cout << ' ' << value;
    }
    std::cout << '\n';
  }

  // 8. 模型信息读取完成后停止 SDK 客户端。
  client.Stop();
  return 0;
}
