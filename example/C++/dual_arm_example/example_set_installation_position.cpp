/**
 * @file example_set_installation_position.cpp
 * @brief 在双臂模型中设置安装位姿，随后往返移动两个末端。
 */

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#include "modi_sdk/robot_client.hpp"

namespace {

static_assert(std::atomic<bool>::is_always_lock_free);
std::atomic<bool> g_running{true};

void SignalHandler(int) { g_running.store(false, std::memory_order_relaxed); }

}  // namespace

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

  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);

  modi_sdk::RobotClient::Config config;
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  modi_sdk::RobotClient client(config);
  if (!client.Start()) {
    std::cerr << "SDK 启动失败\n";
    return 1;
  }

  const auto robot = client.Robot();
  const auto motion = robot->Motion();
  const auto state = robot->State();
  constexpr double kInstallRollRad = 1.5707963267948966;
  constexpr double kInstallHeightM = 0.5;
  constexpr double kTravelM = 0.1;
  using Clock = std::chrono::steady_clock;
  using modi_sdk::PlannerStatus;
  bool motion_requested = false;
  int exit_code = 0;

  try {
    if (g_running.load(std::memory_order_relaxed)) {
      auto installation_poses = state->GetFbasePosition();
      if (g_running.load(std::memory_order_relaxed)) {
        if (installation_poses.size() != 2 ||
            std::any_of(installation_poses.begin(), installation_poses.end(),
                        [](const auto& pose) {
                          return pose.size() != 6 ||
                                 !std::all_of(pose.begin(), pose.end(),
                                              [](const auto& value) {
                                                return std::isfinite(value);
                                              });
                        })) {
          throw std::runtime_error("安装位姿须包含双臂各一组有限的 xyzRPY");
        }
        for (auto& pose : installation_poses) {
          pose[2] = kInstallHeightM;
          pose[3] = kInstallRollRad;
        }
        if (g_running.load(std::memory_order_relaxed)) {
          const int result =
              robot->Model()->SetInstallationPosition(installation_poses);
          if (result != 0) {
            throw std::runtime_error("设置安装位姿失败，错误码 " +
                                     std::to_string(result));
          }
          std::cout << "已设置双臂安装位姿，等待末端往返运动\n";
        }
      }
    }

    while (g_running.load(std::memory_order_relaxed)) {
      const auto start_poses = state->GetEndEffectorPoses();
      if (!g_running.load(std::memory_order_relaxed)) break;
      if (start_poses.size() != 2 ||
          std::any_of(start_poses.begin(), start_poses.end(),
                      [](const auto& pose) {
                        return pose.size() != 6 ||
                               !std::all_of(pose.begin(), pose.end(),
                                            [](const auto& value) {
                                              return std::isfinite(value);
                                            });
                      })) {
        throw std::runtime_error("末端位姿须包含双臂各一组有限的 xyzRPY");
      }
      for (const double offset_z_m : {-kTravelM, 0.0}) {
        auto target_poses = start_poses;
        for (auto& pose : target_poses) pose[2] += offset_z_m;
        if (!g_running.load(std::memory_order_relaxed)) break;
        motion_requested = true;
        const int result = motion->MoveLine(target_poses, 0.1, 0.1);
        if (!g_running.load(std::memory_order_relaxed)) break;
        if (result != 0) {
          throw std::runtime_error("MoveLine 失败，错误码 " +
                                   std::to_string(result));
        }

        // 较短的轨迹可能在两次查询之间结束，等待期满后用最新状态确认。
        const auto started_at = Clock::now();
        const auto start_deadline = started_at + std::chrono::seconds(10);
        const auto finish_deadline = started_at + std::chrono::seconds(30);
        bool saw_planning = false;
        while (g_running.load(std::memory_order_relaxed)) {
          int status_error = 0;
          const auto status = motion->GetPlannerStatus(&status_error);
          if (!g_running.load(std::memory_order_relaxed)) break;
          if (status_error != 0 || status == PlannerStatus::kError) {
            throw std::runtime_error("运动规划状态异常，查询错误码 " +
                                     std::to_string(status_error));
          }
          saw_planning |= status == PlannerStatus::kPlanning;
          if (saw_planning && status == PlannerStatus::kFinished) break;
          const auto now = Clock::now();
          if (!saw_planning && now >= start_deadline) {
            if (status == PlannerStatus::kFinished) break;
            throw std::runtime_error("等待运动开始超时");
          }
          if (now >= finish_deadline) {
            throw std::runtime_error("等待运动结束超时");
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      }
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    exit_code = 1;
  }

  if (motion_requested) {
    const int result = motion->StopMotion();
    if (result != 0) {
      std::cerr << "StopMotion 失败，错误码 " << result << '\n';
      exit_code = 1;
    }
  }
  client.Stop();
  return exit_code;
}
