// 双臂：打印整机关节/末端信息（末端通常为 2）
#include <charconv>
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
  modi_sdk::RobotClient::Config config;
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  auto client = std::make_shared<modi_sdk::RobotClient>(config);
  auto model = client->Robot()->Model();

  if (!client->Start()) {
    std::cerr << "Start failed" << std::endl;
    return 1;
  }

  // DOF
  std::cout << "AllJointDOF: " << model->GetAllJointDOF() << std::endl;
  std::cout << "ActuatorJointDOF: " << model->GetActuatorJointDOF()
            << std::endl;

  // Joint names
  auto all_names = model->GetAllJointNames();
  std::cout << "AllJointNames [" << all_names.size() << "]:";
  for (const auto& n : all_names) std::cout << " " << n;
  std::cout << std::endl;

  auto act_names = model->GetActuatorJointNames();
  std::cout << "ActuatorJointNames [" << act_names.size() << "]:";
  for (const auto& n : act_names) std::cout << " " << n;
  std::cout << std::endl;

  // Joint limits
  std::vector<double> lower, upper;
  if (model->GetActuatorJointLimits(lower, upper) == 0) {
    PrintVec("  lower", lower);
    PrintVec("  upper", upper);
  }

  std::vector<double> limits;
  if (model->GetActuatorJointVelocityLimits(limits) == 0)
    PrintVec("Joint velocity limits (rad/s)", limits);
  if (model->GetActuatorJointCurrentLimits(limits) == 0)
    PrintVec("Joint current limits (A)", limits);
  if (model->GetActuatorJointAccelerationLimits(limits) == 0)
    PrintVec("Joint acceleration limits (rad/s^2)", limits);
  std::vector<double> translation, rotation;
  if (model->GetEndEffectorVelocityLimits(translation, rotation) == 0) {
    PrintVec("End-effector translation limits (m/s)", translation);
    PrintVec("End-effector rotation limits (rad/s)", rotation);
  }

  // End effector names
  auto ee_names = model->GetEndEffectorNames();
  std::cout << "EndEffectorNames [" << ee_names.size() << "]:";
  for (const auto& n : ee_names) std::cout << " " << n;
  std::cout << std::endl;

  // TCP offset
  for (const auto& name : ee_names) {
    std::vector<double> tcp;
    if (model->GetTcpOffset(name, tcp) == 0) {
      PrintVec("  TcpOffset(" + name + ")", tcp);
    }
  }

  // Control period
  std::cout << "ControlPeriod: " << model->GetControlPeriod() << " s"
            << std::endl;

  client->Stop();
  std::cout << "Done." << std::endl;
  return 0;
}
