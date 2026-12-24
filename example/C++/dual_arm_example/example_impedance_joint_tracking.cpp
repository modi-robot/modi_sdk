// 双臂关节阻抗跟踪。先手动上电，确认全关节 ±30° 行程无干涉。
// 用法：dual_arm_example_impedance_joint_tracking <robot_id> [domain_id]
// Ctrl+C 停止发布，退出阻抗后保持供电。

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <exception>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "modi_sdk/robot_client.hpp"
#include "modi_type_def.h"

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using modi_sdk::ControlMode;
using Status = modi_sdk::PlannerStatus;
constexpr std::size_t kJoints = 14;  // 左、右臂各七轴
constexpr char kTopic[] = "/Robot/Motion/ServoJoint";
constexpr char kVelocityTopic[] = "/Robot/State/JointVelocities";
constexpr auto kFeedbackTimeout = 50ms;
constexpr auto kSettleTime = 300ms;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kLimit = 30 * kDegToRad;
constexpr double kSpeed = 0.2;  // rad/s
constexpr double kRamp = 0.5;   // 单程加速、减速各 0.5 s
static_assert(std::atomic<bool>::is_always_lock_free);
std::atomic<bool> g_running{true};
void HandleSignal(int) { g_running = false; }

bool Ready(const std::shared_ptr<modi_sdk::RobotApi>& robot, ControlMode mode) {
  const auto modes = robot->State()->GetControlMode();
  return robot->Manager()->GetSafetyState() == modi_sdk::SafetyState::kNormal &&
         robot->Manager()->GetRobotState() == modi_sdk::RobotState::kRunning &&
         modes.size() == 2 && modes[0] == mode && modes[1] == mode;
}

bool Valid(const std::vector<double>& values) {
  return values.size() == kJoints &&
         std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}

bool AtPreset(const std::vector<double>& joints) {
  return joints.size() == kJoints && std::all_of(joints.begin(), joints.end(), [](double q) {
    return std::abs(q - kLimit) <= 0.5 * kDegToRad;
  });
}

// 加速段速度为 3u²−2u³，积分得到位移。减速段按剩余时间对称计算。
void CalculateJointTarget(const std::vector<double>& start, double goal, int step, int steps,
                          ServoJointCommand& command) {
  const bool slowing = step > steps / 2;
  const double t = (slowing ? steps - step : step) * command.period();
  const double u = std::min(t / kRamp, 1.0);
  const double s = t < kRamp ? kRamp * u * u * u * (1.0 - 0.5 * u) : t - 0.5 * kRamp;
  const double v = u * u * (3.0 - 2.0 * u);
  const double a = 6.0 * u * (1.0 - u) / kRamp;
  for (std::size_t i = 0; i < start.size(); ++i) {
    const double speed = (goal - start[i]) / (steps * command.period() - kRamp);
    command.target_joints()[i] = slowing ? goal - speed * s : start[i] + speed * s;
    command.target_velocity()[i] = speed * v;
    command.target_acceleration()[i] = slowing ? -speed * a : speed * a;
  }
}
}  // namespace

int main(int argc, char* argv[]) try {
  std::signal(SIGINT, HandleSignal);
  std::signal(SIGTERM, HandleSignal);
  modi_sdk::RobotClient::Config config;
  const std::string domain = argc == 3 ? argv[2] : "0";
  const auto id = std::from_chars(domain.data(), domain.data() + domain.size(), config.domain_id);
  if (argc < 2 || argc > 3 || !*argv[1] || *argv[1] == '-' ||
      id.ec != std::errc{} || id.ptr != domain.data() + domain.size() || config.domain_id < 0 ||
      config.domain_id > 232) {
    std::cerr << "用法 " << argv[0] << " <robot_id> [domain_id]\n";
    return 2;
  }
  config.target_robot_id = argv[1];

  // 订阅关节速度，切换阻抗前只用连续的新反馈判断静止。
  auto last_feedback = 0ms, still_since = 0ms;
  std::atomic<Clock::time_point> settled_at{Clock::time_point{}};
  auto client = std::make_shared<modi_sdk::RobotClient>(config);
  const int sub = client->RegisterSubscriber({kVelocityTopic}, [&](const modi_sdk::Parser& parser) {
    const auto stamp = std::chrono::milliseconds(parser.ReceivedAtMs(kVelocityTopic));
    if (stamp <= last_feedback) return;
    const auto sample = parser.Value<JointVelocities>(kVelocityTopic);
    const auto& v = sample.joint_velocities();
    const bool still = v.size() == kJoints && std::all_of(v.begin(), v.end(), [](double speed) {
      return std::abs(speed) <= 0.01;  // rad/s，与 System 切入阈值一致
    });
    if (!still) still_since = 0ms;
    else if (still_since == 0ms || stamp - last_feedback > kFeedbackTimeout) still_since = stamp;
    last_feedback = stamp;
    const bool settled = still && stamp - still_since >= kSettleTime;
    settled_at = settled ? Clock::time_point(stamp) : Clock::time_point{};
  });
  if (sub != 0 || !client->Start()) {
    std::cerr << "客户端启动失败，速度订阅返回 " << sub << '\n';
    return 1;
  }
  const auto robot = client->Robot();
  const auto state = robot->State();
  const auto motion = robot->Motion();

  // 1. 检查 ±30° 行程，位置控制到 +30°。
  const double period = robot->Model()->GetControlPeriod();
  const auto initial = motion->GetPlannerStatus();
  const auto joints = state->GetActuatorJointPositions();
  if (!(period > 0 && period <= 0.1) || initial == Status::kPlanning || initial == Status::kError ||
      !Ready(robot, ControlMode::kPositionControl) || !Valid(joints)) {
    std::cerr << "请确认双臂已上电、反馈正常且处于空闲的位置控制模式\n";
    return 1;
  }
  std::vector<double> lower, upper;
  const int limits_result = robot->Model()->GetActuatorJointLimits(lower, upper);
  if (limits_result != 0 || !Valid(lower) || !Valid(upper) ||
      *std::max_element(lower.begin(), lower.end()) > -kLimit ||
      *std::min_element(upper.begin(), upper.end()) < kLimit) {
    std::cerr << "限位无效或不支持 ±30° 行程，GetActuatorJointLimits 返回 " << limits_result << '\n';
    return 1;
  }
  if (!g_running) return 0;
  const std::vector<double> preset(kJoints, kLimit);
  bool reached = AtPreset(joints);
  try {
    int ret = 0;
    if (!reached) ret = motion->MoveJoint(preset, kSpeed, 0.5);
    if (ret != 0) {
      std::cerr << "MoveJoint 失败 " << ret << '\n';
      if (ret != modi_sdk::ToInt(modi_sdk::SdkError::kServiceTimeout)) return 1;
    }
    const auto deadline = Clock::now() + 60s;
    while (g_running && !reached && ret == 0 && Clock::now() < deadline) {
      const auto status = motion->GetPlannerStatus();
      const auto q = state->GetActuatorJointPositions();
      if (status == Status::kError || !Valid(q) || !Ready(robot, ControlMode::kPositionControl)) break;
      reached = status == Status::kFinished && AtPreset(q);
      if (!reached) std::this_thread::sleep_for(20ms);
    }
  } catch (const std::exception& e) {
    std::cerr << "定位异常 " << e.what() << '\n';
  }
  if (!reached) {
    const int ret = motion->StopMotion();
    if (!g_running && ret == 0) return 0;
    std::cerr << "定位超时或状态异常，StopMotion 返回 " << ret << '\n';
    return 1;
  }
  if (!g_running) return 0;

  // 2. 按左、右臂顺序设置刚度 (N·m/rad)，阻尼由 WBC 自动计算。
  const auto force = robot->Force();
  const std::vector<double> stiffness(kJoints, 40.0);
  int ret = force->SetJointFcParams({}, stiffness);
  if (ret != 0) {
    std::cerr << "SetJointFcParams 失败 " << ret << '\n';
    return 1;
  }
  const auto configured = Clock::now();
  bool settled = false;
  while (g_running && !settled && Clock::now() - configured < 5s) {
    std::this_thread::sleep_for(5ms);
    if (settled_at.load() < configured + kSettleTime) continue;
    if (!AtPreset(state->GetActuatorJointPositions())) break;
    const auto latest = settled_at.load();
    settled = latest >= configured + kSettleTime && Clock::now() - latest <= kFeedbackTimeout;
  }
  if (!g_running) return 0;
  if (!settled) {
    std::cerr << "双臂偏离起点或等待连续静止超时\n";
    return 1;
  }

  // 3. 启用关节阻抗。服务超时但已切入时，跳过发布，仍须退出阻抗。
  int exit_code = 1;
  ret = force->FcEnable(modi_sdk::ControllerType::kJointImpedance);
  try {
    std::vector<double> start;
    if (ret == 0) start = state->GetActuatorJointPositions();
    else {
      std::cerr << "FcEnable 失败 " << ret << '\n';
      if (ret != modi_sdk::ToInt(modi_sdk::SdkError::kServiceTimeout) ||
          state->GetControlMode() != std::vector<ControlMode>(2, ControlMode::kJointImpedance))
        return 1;
    }

    // 4. 先保持实测角度，确认 System 接收目标后开始往复。
    ServoJointCommand command;
    command.period(period);
    command.target_joints(start);
    command.target_velocity().resize(kJoints);
    command.target_acceleration().resize(kJoints);
    std::atomic<bool> tracking{false};
    double goal = -kLimit;
    int step = 0, steps = 0;
    auto publish = [&](modi_sdk::Publisher& pub) {
      if (!g_running) return;
      if (step == steps) {
        std::fill(start.begin(), start.end(), goal);
        goal = -goal;
        step = 0;
      }
      if (tracking) CalculateJointTarget(start, goal, ++step, steps, command);
      pub.Mutable(kTopic, command);
    };

    std::shared_ptr<modi_sdk::RobotClient> servo_client;
    bool publishing = false;
    if (AtPreset(start) && Ready(robot, ControlMode::kJointImpedance)) {
      double travel = 2 * kLimit;
      for (double q : start) travel = std::max(travel, q + kLimit);
      steps = static_cast<int>(std::ceil((travel / kSpeed + kRamp) / period));
      config.spin_frequency_hz = 1.0 / period;
      servo_client = std::make_shared<modi_sdk::RobotClient>(config);
      ret = servo_client->RegisterPublisher({kTopic}, publish);
      if (ret != 0) std::cerr << "注册 ServoJoint 失败 " << ret << '\n';
      else if (g_running) publishing = servo_client->Start();
    }

    auto deadline = Clock::now() + 10s;
    while (publishing && g_running && Ready(robot, ControlMode::kJointImpedance)) {
      const auto status = motion->GetPlannerStatus();
      if (status == Status::kError) break;
      if (status == Status::kPlanning) {
        if (!tracking) std::cout << "双臂关节阻抗跟踪 ±30°，速度上限 0.2 rad/s，Ctrl+C 退出。\n";
        tracking = true;
        deadline = Clock::now() + 1s;
      } else if (Clock::now() >= deadline) break;
      std::this_thread::sleep_for(50ms);
    }
    if (servo_client) servo_client->Stop();
    if (!g_running && ret == 0) exit_code = 0;
    else if (publishing) std::cerr << "伺服超时或双臂控制状态异常\n";
    else if (ret == 0) std::cerr << "请检查双臂起点、阻抗模式和伺服客户端状态\n";
  } catch (const std::exception& e) {
    std::cerr << "关节阻抗跟踪异常 " << e.what() << '\n';
  }

  // 5. 停止发布后退出阻抗，保持当前位置。
  ret = force->FcDisable();
  if (ret != 0 || !Ready(robot, ControlMode::kPositionControl)) {
    std::cerr << "未能确认双臂切回位置控制，FcDisable 返回 " << ret << '\n';
    return 1;
  }
  return exit_code;
} catch (const std::exception& e) {
  std::cerr << "双臂阻抗示例异常 " << e.what() << '\n';
  return 1;
}
