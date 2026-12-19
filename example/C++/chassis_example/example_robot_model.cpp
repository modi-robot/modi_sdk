/**
 * @brief 演示通过 MODI SDK 读取移动底盘模型信息。
 *
 * 调用流程：创建并启动 modi_sdk::RobotClient，通过 client.Chassis()
 * 获取底盘接口，再通过 chassis->Model() 获取模型接口，最后直接调用
 * GetSteeringJointNames()、GetWheelJointNames()、GetWheelCount()、
 * GetWheelRadius()、GetControlPeriod() 和各种 GetMaxBase*() API 读取模型。
 * 读取完成后调用 client.Stop() 关闭 SDK 客户端。
 * 通过首个命令行参数指定 chassis_id，DDS Domain ID 使用默认值 0。
 */

#include <iomanip>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include "modi_sdk/robot_client.hpp"

int main(int argc, char** argv) {
  if (argc != 2 || argv[1][0] == '\0') {
    std::cerr << "Usage: " << argv[0] << " <chassis_id>\n";
    return 2;
  }

  // 1. 创建并启动 SDK 客户端。
  modi_sdk::RobotClient::Config config;
  config.target_robot_id = argv[1];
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
