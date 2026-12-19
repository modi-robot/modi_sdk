/**
 * @brief 演示使用 MODI SDK 执行底盘地图导航。
 *
 * 调用流程：创建并启动 RobotClient，获取 Chassis、Manager、Motion 和
 * State 接口，调用 ClearFaults()、GetSafetyState() 和 PowerOn() 准备底盘，
 * 调用 MoveHolonomicInMap() 发送地图目标，再通过 GetNavigationStatus()
 * 和 GetBasePose() 查询导航状态，结束后调用 StopMotion()、PowerOff()
 * 和 client.Stop()。
 *
 * 使用前应确保服务端已加载地图，并根据实际地图修改 target。
 * 通过首个命令行参数指定 chassis_id，DDS Domain ID 使用默认值 0。
 */

#include <chrono>
#include <iostream>
#include <string>
#include <thread>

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

  // 2. 获取底盘管理、运动和状态接口。
  auto chassis = client.Chassis();
  auto manager = chassis->Manager();
  auto motion = chassis->Motion();
  auto state = chassis->State();

  // 3. 导航前清除故障、确认安全状态正常并给底盘上电。
  modi_sdk::SafetyState safety_state = modi_sdk::SafetyState::kUnknown;
  if (manager->ClearFaults() != 0 ||
      manager->GetSafetyState(safety_state) != 0 ||
      safety_state != modi_sdk::SafetyState::kNormal ||
      manager->PowerOn() != 0) {
    std::cerr << "底盘准备失败\n";
    client.Stop();
    return 1;
  }

  // 4. 设置地图目标位姿：x、y、yaw 的单位分别为 m、m、rad。
  const modi_sdk::ChassisBasePose target{0.5, 0.0, 0.0, true};
  // 调用 MoveHolonomicInMap() 发送全向地图导航目标。
  const int result = motion->MoveHolonomicInMap(target);
  if (result != 0) {
    std::cerr << "MoveHolonomicInMap failed: " << result
              << " (verify that a map is loaded and the target is free)\n";
    (void)motion->StopMotion();
    (void)manager->PowerOff();
    client.Stop();
    return 1;
  }

  // 5. 通过 State API 轮询导航状态和当前底盘位姿。
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(30);
  while (std::chrono::steady_clock::now() < deadline) {
    modi_sdk::ChassisNavigationStatus status =
        modi_sdk::ChassisNavigationStatus::kUnknown;
    modi_sdk::ChassisBasePose pose;
    const int status_result = state->GetNavigationStatus(status);
    const int pose_result = state->GetBasePose(pose);
    if (status_result != 0 || pose_result != 0) {
      std::cerr << "导航状态查询失败：" << status_result << "，定位查询结果："
                << pose_result << '\n';
      (void)motion->StopMotion();
      (void)manager->PowerOff();
      client.Stop();
      return 1;
    }
    std::cout << "navigation=" << static_cast<int>(status) << " pose=("
              << pose.x << ", " << pose.y << ", " << pose.yaw << ")\n";
    if (status == modi_sdk::ChassisNavigationStatus::kFinished) {
      // 导航完成后停止运动、下电并关闭 SDK 客户端。
      (void)motion->StopMotion();
      (void)manager->PowerOff();
      client.Stop();
      return 0;
    }
    if (status == modi_sdk::ChassisNavigationStatus::kError) {
      std::cerr << "Navigation failed\n";
      (void)motion->StopMotion();
      (void)manager->PowerOff();
      client.Stop();
      return 1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  // 超时或导航失败时同样执行停止、下电和客户端关闭。
  std::cerr << "Navigation timed out\n";
  (void)motion->StopMotion();
  (void)manager->PowerOff();
  client.Stop();
  return 1;
}
