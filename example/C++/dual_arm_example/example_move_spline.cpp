// DM3 / CoArm7 双臂同步样条。先手动上电并切到位置控制，Ctrl+C 停止循环。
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
using namespace std::chrono_literals;
using modi_sdk::PlannerStatus;

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kVelocity = 0.10;      // 等效路径速度上限，m/s
constexpr double kAcceleration = 0.80;  // 等效路径加速度上限，m/s²
volatile std::sig_atomic_t running = 1;

void HandleSignal(int) { running = 0; }

bool Valid(const std::vector<double>& values, std::size_t size) {
  return values.size() == size &&
         std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}

void CheckPoses(const std::vector<std::vector<double>>& poses) {
  if (poses.size() != 2 || !Valid(poses[0], 6) || !Valid(poses[1], 6))
    throw std::runtime_error("需要双臂有效的 world TCP 位姿");
}

bool AtSplineTarget(const std::vector<std::vector<double>>& poses,
                    const std::vector<double>& target) {
  CheckPoses(poses);
  constexpr double kPositionTolerance = 0.001;  // m
  constexpr double kAngleTolerance = 0.5 * kDegToRad;
  for (std::size_t arm = 0; arm < poses.size(); ++arm) {
    const auto& pose = poses[arm];
    const auto goal = target.begin() + 6 * arm;
    if (std::hypot(pose[0] - goal[0], pose[1] - goal[1], pose[2] - goal[2]) >
        kPositionTolerance)
      return false;
    for (int i = 3; i < 6; ++i) {
      const double delta = std::remainder(pose[i] - goal[i], 360 * kDegToRad);
      if (std::abs(delta) > kAngleTolerance) return false;
    }
  }
  return true;
}

std::vector<std::vector<double>> BuildWaypoints(
    const std::vector<std::vector<double>>& poses) {
  CheckPoses(poses);
  // 相对预备位的世界系 xyz 偏移（m）和 RPY 增量（°），最后一行回到起点。
  struct Offset {
    double x, y, z, roll, pitch, yaw;
  };
  constexpr Offset offsets[] = {
      {-0.060,  0.000,  0.000,   0,   1,  -1},
      {-0.110,  0.030,  0.075,   1,   3,  -4},
      {-0.090,  0.100,  0.055,   2,   7,  -8},
      {-0.035,  0.145, -0.030,   3,  10, -10},
      { 0.005,  0.105, -0.075,   2,   7,  -6},
      {-0.065,  0.070, -0.020,   0,   3,   0},
      {-0.060,  0.025,  0.015,  -1,   1,   3},
      { 0.000,  0.000,  0.000,   0,   0,   0},
  };

  // 每行依次为左、右 TCP 的 xyzRPY。按双臂预备姿态镜像 Y、俯仰和偏航。
  const auto& left = poses[0];
  const auto& right = poses[1];
  std::vector<std::vector<double>> waypoints;
  for (const auto& [x, y, z, roll, pitch, yaw] : offsets) {
    waypoints.push_back({
        left[0] + x, left[1] + y, left[2] + z,
        left[3] + roll * kDegToRad, left[4] + pitch * kDegToRad,
        left[5] + yaw * kDegToRad,
        right[0] + x, right[1] - y, right[2] + z,
        right[3] + roll * kDegToRad, right[4] - pitch * kDegToRad,
        right[5] - yaw * kDegToRad,
    });
  }
  return waypoints;
}

PlannerStatus ReadStatus(modi_sdk::MotionApi& motion) {
  int error = 0;
  const auto status = motion.GetPlannerStatus(&error);
  if (error != 0)
    throw std::runtime_error("GetPlannerStatus 失败，错误码 " + std::to_string(error));
  if (status == PlannerStatus::kError)
    throw std::runtime_error("运动规划状态为 ERROR");
  return status;
}

template <typename Reached>
void WaitForMotion(modi_sdk::MotionApi& motion, const char* name, int result,
                   Reached reached) {
  // 服务超时时请求可能已被接收。明确拒绝的请求不应打断已有运动。
  if (result && result != modi_sdk::ToInt(modi_sdk::SdkError::kServiceTimeout))
    throw std::runtime_error(std::string(name) + " 失败，错误码 " + std::to_string(result));
  using Clock = std::chrono::steady_clock;
  bool started = false;
  auto status = PlannerStatus::kIdle;
  try {
    if (result) throw std::runtime_error(std::string(name) + " 服务超时");
    const auto submitted = Clock::now();
    while (running) {
      status = ReadStatus(motion);
      const auto elapsed = Clock::now() - submitted;
      // 首尾位姿相同，须先看到本次运动开始，避免误读上一圈的 FINISHED。
      if (status == PlannerStatus::kPlanning)
        started = true;
      else if (started || elapsed >= 1s)
        break;
      if (elapsed >= 90s)
        throw std::runtime_error(std::string(name) + " 等待运动完成超时");
      std::this_thread::sleep_for(20ms);
    }
  } catch (...) {
    if (const int code = motion.StopMotion())
      std::cerr << "StopMotion 失败，错误码 " << code << '\n';
    throw;
  }
  if (!running) {
    if (const int code = motion.StopMotion())
      throw std::runtime_error("StopMotion 失败，错误码 " + std::to_string(code));
    return;
  }

  // 外部减速停止也会返回 FINISHED。这里只确认反馈，不再发停止或复位命令。
  if (!started)
    throw std::runtime_error(std::string(name) + " 未确认运动开始，退出循环");
  const auto deadline = Clock::now() + 300ms;
  while (running && status == PlannerStatus::kFinished) {
    const bool at_target = reached();
    status = ReadStatus(motion);
    if (status != PlannerStatus::kFinished) break;
    if (at_target) return;
    if (Clock::now() >= deadline) break;
    std::this_thread::sleep_for(20ms);
  }
  if (running)
    throw std::runtime_error(std::string(name) + " 未确认到位，运动可能已被外部中断，退出循环");
}
}  // namespace

int main(int argc, char* argv[]) try {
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
  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);
  config.target_robot_id = device_id;
  config.domain_id = domain_id;
  modi_sdk::RobotClient client(config);
  if (!client.Start()) throw std::runtime_error("RobotClient 启动失败");

  const auto robot = client.Robot();
  const auto state = robot->State();
  const auto motion = robot->Motion();
  const auto model = robot->Model();
  const auto names = model->GetArmNames();
  if (names.empty())
    throw std::runtime_error("未读取到机械臂名称，请检查 System、机器人 ID 和 DDS 通信");
  using Names = std::vector<std::string>;
  if (names != Names{"left", "right"} && names != Names{"modi_dm3_l", "modi_dm3_r"} &&
      names != Names{"modi_coarm7_l", "modi_coarm7_r"})
    throw std::runtime_error("双臂预备位要求先左臂、后右臂");
  const auto tips = model->GetEndEffectorNames();
  if (tips.empty()) throw std::runtime_error("未读取到末端名称，请检查 DDS 通信");
  if (tips.size() != 2) throw std::runtime_error("双臂示例要求每臂一个末端");
  const auto modes = state->GetControlMode();
  if (robot->Manager()->GetSafetyState() != modi_sdk::SafetyState::kNormal ||
      robot->Manager()->GetRobotState() != modi_sdk::RobotState::kRunning ||
      modes.size() != 2 || modes[0] != modi_sdk::ControlMode::kPositionControl ||
      modes[1] != modi_sdk::ControlMode::kPositionControl ||
      ReadStatus(*motion) == PlannerStatus::kPlanning)
    throw std::runtime_error("需要双臂已上电、状态正常、处于位置控制且无运动在执行");

  // 每圈结束时 TCP 回到起点，七轴关节构型仍可能不同。
  std::vector<double> preset{0, -30, 0, -90, 0, 30, 0, 0, 30, 0, 90, 0, -30, 0};
  for (double& q : preset) q *= kDegToRad;
  const auto at_preset = [&] {
    const auto joints = state->GetActuatorJointPositions();
    if (!Valid(joints, preset.size())) throw std::runtime_error("双臂关节反馈无效");
    return std::equal(joints.begin(), joints.end(), preset.begin(),
                      [](double q, double target) { return std::abs(q - target) <= 0.1 * kDegToRad; });
  };

  std::vector<std::vector<double>> waypoints;
  for (std::size_t lap = 1; running; ++lap) {
    if (!at_preset()) {
      std::cout << "双臂移至预备位。" << std::endl;
      if (!running) break;
      const int result = motion->MoveJoint(preset, 0.2, 0.2);
      WaitForMotion(*motion, "MoveJoint", result, at_preset);
    }
    if (!running) break;
    if (lap == 1) waypoints = BuildWaypoints(state->GetEndEffectorPoses());
    std::cout << "第 " << lap << " 圈，提交 " << waypoints.size()
              << " 个双臂样条路点。" << std::endl;
    if (!running) break;
    const int result = motion->MoveSpline(waypoints, kVelocity, kAcceleration);
    WaitForMotion(*motion, "MoveSpline", result, [&] {
      return AtSplineTarget(state->GetEndEffectorPoses(), waypoints.back());
    });
    if (running) std::cout << "第 " << lap << " 圈双臂样条已完成。" << std::endl;
  }
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
