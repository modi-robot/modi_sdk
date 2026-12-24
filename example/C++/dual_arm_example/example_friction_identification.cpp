// Usage: dual_arm_example_friction_identification <robot_id> <domain_id> [--write]
// 一次启动双臂任务，共享状态；结果按臂查询，取消任一臂会停止整组。
// Writes are explicitly enabled with --write, after both identifications
// finish.
#include <charconv>
#include <chrono>
#include <csignal>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>

#include "modi_error_codes/name.hpp"
#include "modi_sdk/robot_client.hpp"
namespace {
volatile std::sig_atomic_t running = 1;
void Signal(int) { running = 0; }
}  // namespace
int main(int argc, char** argv) {
  const bool help = argc > 1 && (std::string_view(argv[1]) == "--help" ||
                                 std::string_view(argv[1]) == "-h");
  if (argc < 3 || help) {
    (help ? std::cout : std::cerr)
        << "用法 " << argv[0] << " <robot_id> <domain_id> [--write]\n";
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
  const bool write = argc == 4 && std::string(argv[3]) == "--write";
  if (argc > 3 && !write) {
    std::cerr << "辨识只支持附加 --write 写回结果\n";
    return 2;
  }
  std::signal(SIGINT, Signal);
  std::signal(SIGTERM, Signal);
  modi_sdk::RobotClient::Config config;
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  modi_sdk::RobotClient client(config);
  if (!client.Start()) return 1;
  auto robot = client.Robot();
  auto calibration = robot->Calibration();
  const auto arms = robot->Model()->GetArmNames();
  if (arms.size() != 2) {
    std::cerr << "Expected two arms\n";
    return 1;
  }
  const int start_result = calibration->StartFrictionIdentification(arms);
  if (start_result) {
    std::cerr << "Start task failed: " << start_result << '\n';
    return 1;
  }
  std::vector<bool> active(2, true), success(2, false);
  bool cancellation_requested = false;
  while (active[0] || active[1]) {
    if (!running && !cancellation_requested) {
      calibration->CancelCalibration(arms.front());
      cancellation_requested = true;
    }
    for (std::size_t i = 0; i < arms.size(); ++i)
      if (active[i]) {
        auto status = modi_sdk::CalibrationTaskStatus::kIdle;
        const int ret = calibration->GetCalibrationStatus(arms[i], status);
        if (ret) {
          std::cerr << arms[i] << ": " << ret << ' '
                    << modi_error_codes::RemoteErrorCodeNameOrUnknown(ret)
                    << '\n';
          if (status != modi_sdk::CalibrationTaskStatus::kFailed)
            calibration->CancelCalibration(arms[i]);
          active[i] = false;
        } else if (status != modi_sdk::CalibrationTaskStatus::kRunning) {
          active[i] = false;
          success[i] = status == modi_sdk::CalibrationTaskStatus::kSucceeded;
        }
      }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (!success[0] || !success[1]) return 1;
  for (const auto& arm : arms) {
    std::vector<std::vector<double>> params;
    std::vector<double> residuals;
    if (calibration->GetFrictionIdentificationResult(arm, params, &residuals)) return 1;
    std::cout << arm << " [Fs,Fc,vs,p,B]\n";
    for (const auto& row : params) {
      for (double x : row) std::cout << x << ' ';
      std::cout << '\n';
    }
    if (!write || !running) continue;
    for (int stage = 0; stage < 2; ++stage) {
      if (!running) return 1;
      int ret = stage == 0 ? robot->Model()->SetJointFrictionParams(arm, params)
                           : robot->Model()->SetCollisionResiduals(arm, residuals);
      if (ret) return 1;
      auto status = modi_sdk::CalibrationTaskStatus::kRunning;
      bool cancel_sent = false;
      do {
        if (!running && !cancel_sent) {
          calibration->CancelCalibration(arm);
          cancel_sent = true;
        }
        ret = calibration->GetCalibrationStatus(arm, status);
        if (ret) return 1;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      } while (status == modi_sdk::CalibrationTaskStatus::kRunning);
      if (status != modi_sdk::CalibrationTaskStatus::kSucceeded) return 1;
    }
    // The server has already verified the write. Read and display values
    // directly without repeating the protocol scaling in the application.
    std::vector<std::vector<double>> actual;
    if (robot->Model()->GetJointFrictionParams(arm, actual) ||
        actual.size() != params.size())
      return 1;
    std::cout << arm
              << ": write verified by server. Current [Fs,Fc,vs,p,B]:\n";
    for (const auto& row : actual) {
      for (double x : row) std::cout << x << ' ';
      std::cout << '\n';
    }
  }
  return 0;
}
