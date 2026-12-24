#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "modi_sdk/robot_client.hpp"

namespace {

using modi_sdk::PlannerStatus;
using namespace std::chrono_literals;

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kVelocity = 0.10;      // 等效路径速度上限，m/s。
constexpr double kAcceleration = 0.80;  // 等效路径加速度上限，m/s²。
constexpr double kDefaultBlendRadius = 0.005;  // TCP 圆角半径，m。
volatile std::sig_atomic_t running = 1;

struct StopRequested {};

void HandleSignal(int) { running = 0; }

void CheckResult(int result, const char* operation) {
  if (result != 0) {
    throw std::runtime_error(std::string(operation) + " 失败，错误码 " +
                             std::to_string(result));
  }
}

PlannerStatus ReadPlannerStatus(modi_sdk::MotionApi& motion) {
  int error = 0;
  const auto status = motion.GetPlannerStatus(&error);
  CheckResult(error, "GetPlannerStatus");
  if (status == PlannerStatus::kError) {
    throw std::runtime_error("运动规划状态为 ERROR");
  }
  return status;
}

template <typename Reached>
void WaitForMotion(modi_sdk::MotionApi& motion, Reached reached) {
  const auto deadline = std::chrono::steady_clock::now() + 90s;
  bool started = false;
  try {
    while (running && std::chrono::steady_clock::now() < deadline) {
      const auto status = ReadPlannerStatus(motion);
      started |= status == PlannerStatus::kPlanning;
      if (status == PlannerStatus::kFinished && reached(started)) {
        return;
      }
      std::this_thread::sleep_for(20ms);
    }
    if (running) {
      throw std::runtime_error("等待本次运动完成超时");
    }
  } catch (...) {
    const int error = motion.StopMotion();
    if (error != 0) {
      std::cerr << "StopMotion 失败，错误码 " << error << '\n';
    }
    throw;
  }
  CheckResult(motion.StopMotion(), "StopMotion");
  throw StopRequested{};
}

std::vector<std::vector<double>> BuildWaypoints(
    const std::vector<std::vector<double>>& poses) {
  constexpr std::size_t kPoseSize = 6;
  if (poses.size() != 2 ||
      std::any_of(poses.begin(), poses.end(), [](const auto& pose) {
        return pose.size() != kPoseSize ||
               !std::all_of(pose.begin(), pose.end(),
                            [](double value) { return std::isfinite(value); });
      })) {
    throw std::runtime_error("需要两组有效的世界系 TCP xyzRPY 位姿");
  }

  // 同一组选点用于 DM3 和 CoArm7。每行依次为左、右 TCP 的 xyzRPY
  // 偏移（m、rad），相对于预备姿态的实测 TCP，末行回到起点。
  constexpr double offsets[][2 * kPoseSize] = {
      {0.0060, 0.0840, 0.0720, 0.0400, -0.0250, 0.0550, -0.0720, -0.0480,
       0.0690, -0.0575, 0.0200, -0.0500},
      {-0.0600, 0.1410, 0.0150, -0.0400, 0.0325, -0.0500, 0.0210, -0.1110,
       -0.0570, 0.0275, -0.0350, 0.0300},
      {0.0150, 0.0570, -0.0840, 0.0300, 0.0500, -0.0300, -0.0600, -0.1350,
       0.0330, 0.0500, 0.0300, 0.0750},
      {-0.0810, 0.0270, 0.0630, -0.0575, -0.0350, 0.0725, 0.0150, -0.0618,
       0.0810, -0.0450, 0.0150, -0.0625},
      {-0.0510, 0.1110, -0.0630, 0.0475, -0.0450, 0.0450, -0.0750, -0.0270,
       -0.0750, 0.0250, -0.0425, -0.0500},
      {},
  };

  auto origin = poses[0];
  origin.insert(origin.end(), poses[1].begin(), poses[1].end());
  std::vector<std::vector<double>> waypoints;
  for (const auto& offset : offsets) {
    auto& target = waypoints.emplace_back(origin);
    for (std::size_t i = 0; i < origin.size(); ++i) {
      target[i] += offset[i];
    }
  }
  return waypoints;
}

}  // namespace

int main(int argc, char* argv[]) {
  const bool help = argc > 1 && (std::string_view(argv[1]) == "--help" ||
                                 std::string_view(argv[1]) == "-h");
  if (argc < 3 || help) {
    (help ? std::cout : std::cerr)
        << "用法 " << argv[0]
        << " <robot_id> <domain_id> [--blend-radius 半径]\n";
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

  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);

  try {
    modi_sdk::RobotClient::Config config;
    config.target_robot_id = device_id;
    config.domain_id = domain_id;
    double blend_radius = kDefaultBlendRadius;
    if (argc > 3) {
      if (argc != 5 || std::string(argv[3]) != "--blend-radius") {
        throw std::invalid_argument("可选参数为 --blend-radius 半径，单位 m");
      }
      const std::string radius(argv[4]);
      std::size_t end = 0;
      blend_radius = std::stod(radius, &end);
      if (end != radius.size() || !std::isfinite(blend_radius) ||
          blend_radius < 0.0) {
        throw std::invalid_argument("圆角半径必须为有限的非负数，单位 m");
      }
    }
    modi_sdk::RobotClient client(config);
    if (!client.Start()) {
      throw std::runtime_error("RobotClient::Start 失败");
    }
    const auto robot = client.Robot();
    const auto state = robot->State();
    const auto motion = robot->Motion();
    const auto modes = state->GetControlMode();
    if (robot->Model()->GetArmNames().size() != 2 ||
        robot->Model()->GetEndEffectorNames().size() != 2 ||
        modes.size() != 2) {
      throw std::runtime_error("此示例需要两条臂及两个末端");
    }
    if (robot->Manager()->GetSafetyState() != modi_sdk::SafetyState::kNormal ||
        robot->Manager()->GetRobotState() != modi_sdk::RobotState::kRunning ||
        std::any_of(modes.begin(), modes.end(), [](auto mode) {
          return mode != modi_sdk::ControlMode::kPositionControl;
        })) {
      throw std::runtime_error("需要已上电且处于正常位置控制模式");
    }
    if (ReadPlannerStatus(*motion) == PlannerStatus::kPlanning) {
      throw std::runtime_error("请等当前运动完成后运行示例");
    }

    // 与双臂 motion_control 示例相同的预备关节角，单位 rad。
    const std::vector<double> preset{
        0., -30. * kDegToRad, 0., -90. * kDegToRad, 0., 30. * kDegToRad,  0.,
        0., 30. * kDegToRad,  0., 90. * kDegToRad,  0., -30. * kDegToRad, 0.};
    const auto at_preset = [&preset](const auto& joints) {
      return joints.size() == preset.size() &&
             std::equal(joints.begin(), joints.end(), preset.begin(),
                        [](double actual, double target) {
                          return std::abs(actual - target) <= 0.1 * kDegToRad;
                        });
    };
    const auto joints = state->GetActuatorJointPositions();
    if (joints.size() != preset.size()) {
      throw std::runtime_error("此示例需要双臂各 7 个关节");
    }
    const auto move_to_preset = [&] {
      CheckResult(motion->MoveJoint(preset, 0.2, 0.2), "MoveJoint");
      WaitForMotion(*motion, [&](bool) {
        return at_preset(state->GetActuatorJointPositions());
      });
    };
    if (running && !at_preset(joints)) {
      move_to_preset();
    }
    if (!running) {
      return 0;
    }

    // 只在预备姿态读取一次 TCP，每圈使用同一组绝对路点。
    const auto waypoints = BuildWaypoints(state->GetEndEffectorPoses());
    for (std::size_t lap = 1; running; ++lap) {
      CheckResult(motion->MoveLineWaypoints(waypoints, kVelocity, kAcceleration,
                                            blend_radius),
                  "MoveLineWaypoints");
      std::cout << "开始第 " << lap << " 圈，已一次提交 " << waypoints.size()
                << " 个双臂路点，圆角半径 " << blend_radius * 1000.0
                << " mm。\n"
                << std::flush;
      // 看到本圈的 PLANNING 后再等待 FINISHED。
      WaitForMotion(*motion, [](bool started) { return started; });
      if (!running) {
        break;
      }

      // TCP 已回到起点，七轴关节仍可能处于不同构型。
      std::cout << "第 " << lap << " 圈轨迹已完成，返回预备关节构型。\n"
                << std::flush;
      move_to_preset();
    }
  } catch (const StopRequested&) {
    std::cout << "已发送停止运动请求，退出示例。\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
