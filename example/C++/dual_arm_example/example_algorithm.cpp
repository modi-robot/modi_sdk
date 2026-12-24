// 双臂：整机关节向量 + 多末端位姿
#include <charconv>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "modi_sdk/robot_client.hpp"

void PrintVec(const std::string& label, const std::vector<double>& v) {
  std::cout << label << " [" << v.size() << "]: ";
  for (auto x : v) std::cout << x << " ";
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
  modi_sdk::RobotClient::Config cfg;
  cfg.target_robot_id = device_id;
  cfg.domain_id = domain_id;
  auto client = std::make_shared<modi_sdk::RobotClient>(cfg);
  auto model = client->Robot()->Model();
  auto state = client->Robot()->State();
  auto algo = client->Robot()->Algo();

  if (!client->Start()) {
    std::cerr << "Start failed" << std::endl;
    return 1;
  }

  auto ee_names = model->GetEndEffectorNames();
  std::cout << "EndEffectorNames [" << ee_names.size() << "]:";
  for (const auto& n : ee_names) std::cout << " " << n;
  std::cout << std::endl;

  // get current joint positions as reference
  auto ref_joints = state->GetActuatorJointPositions();
  if (ref_joints.empty()) {
    std::cerr
        << "GetActuatorJointPositions failed.\n"
        << "Make sure modi_system is running: ros2 run modi_system modi_system"
        << std::endl;
    client->Stop();
    return 1;
  }
  PrintVec("ref_joints", ref_joints);

  // FkPosSolver: joints -> end effector poses
  std::cout << "\n=== FkPosSolver ===" << std::endl;
  std::vector<std::vector<double>> fk_poses;
  int ret = algo->FkPosSolver(ref_joints, fk_poses);
  std::cout << "FkPosSolver ret=" << ret << std::endl;
  for (size_t i = 0; i < fk_poses.size(); ++i) {
    PrintVec("  ee[" + std::to_string(i) + "]", fk_poses[i]);
  }
  if (fk_poses.size() < 2) {
    std::cout << "Note: dual-arm plant usually exposes >=2 EE poses; fewer may "
                 "indicate model/config mismatch.\n";
  }

  // SolveIkPos: end effector poses -> joints
  if (!fk_poses.empty()) {
    std::cout << "\n=== SolveIkPos ===" << std::endl;
    std::vector<double> ik_result;
    std::vector<double> psi_selected;
    modi_sdk::IkSolveOptions options;
    ret = algo->SolveIkPos(ref_joints, fk_poses, options, ik_result,
                           psi_selected);
    std::cout << "SolveIkPos ret=" << ret << std::endl;
    if (ret == 0) PrintVec("  ik_result", ik_result);
  }

  // IdSolver: inverse dynamics
  std::cout << "\n=== IdSolver ===" << std::endl;
  std::vector<double> zero_vel(ref_joints.size(), 0.0);
  std::vector<double> zero_acc(ref_joints.size(), 0.0);
  std::vector<double> torques;
  ret = algo->IdSolver(ref_joints, zero_vel, zero_acc, torques);
  std::cout << "IdSolver ret=" << ret << std::endl;
  if (ret == 0) PrintVec("  gravity_torques", torques);
  client->Stop();
  std::cout << "Done." << std::endl;
  return 0;
}
