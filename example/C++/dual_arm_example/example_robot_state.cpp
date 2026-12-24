// 双臂：轮询整机关节与全部末端状态
#include <charconv>
#include <chrono>
#include <csignal>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "modi_sdk/robot_client.hpp"

static volatile bool g_running = true;
void SignalHandler(int) { g_running = false; }

void PrintVec(const std::string& label, const std::vector<double>& v,
              int max_n = 6) {
  std::cout << label << " [" << v.size() << "]: ";
  for (int i = 0; i < static_cast<int>(v.size()) && i < max_n; ++i)
    std::cout << v[i] << " ";
  if (static_cast<int>(v.size()) > max_n) std::cout << "...";
  std::cout << std::endl;
}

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

  modi_sdk::RobotClient::Config config;
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  auto client = std::make_shared<modi_sdk::RobotClient>(config);
  auto state = client->Robot()->State();
  auto motion = client->Robot()->Motion();

  if (!client->Start()) {
    std::cerr << "Start failed" << std::endl;
    return 1;
  }

  const auto arm_names = client->Robot()->Model()->GetArmNames();
  while (g_running) {
    const auto modes = state->GetControlMode();
    if (modes.size() == arm_names.size()) {
      for (std::size_t i = 0; i < arm_names.size(); ++i) {
        std::cout << "  " << arm_names[i] << " ControlMode: "
                  << static_cast<int>(modes[i]) << std::endl;
      }
    }

    auto pos = state->GetActuatorJointPositions();
    auto vel = state->GetActuatorJointVelocities();
    auto torque = state->GetActuatorJointTorquesData();

    if (!pos.empty()) PrintVec("  pos", pos);
    if (!vel.empty()) PrintVec("  vel", vel);
    if (!torque.empty()) PrintVec("  torque", torque);

    const auto tcp_poses = state->GetEndEffectorPoses();
    if (!tcp_poses.empty()) {
      for (size_t i = 0; i < tcp_poses.size(); ++i) {
        PrintVec("  世界系 TCP[" + std::to_string(i) + "] xyzRPY (m, rad)",
                 tcp_poses[i]);
      }
    }

    // End effector wrenches
    auto wrenches = state->GetEndEffectorWrenchesData();
    if (!wrenches.empty()) {
      for (size_t i = 0; i < wrenches.size(); ++i) {
        PrintVec("  wrench[" + std::to_string(i) + "]", wrenches[i]);
      }
    }

    // Planner status
    const auto status = motion->GetPlannerStatus();
    std::cout << "  PlannerStatus: " << static_cast<int>(status) << std::endl;

    std::cout << "---" << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  client->Stop();
  std::cout << "Done." << std::endl;
  return 0;
}
