#include <atomic>
#include <charconv>
#include <chrono>
#include <csignal>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "modi_sdk/robot_client.hpp"
#include "modi_sdk/type_def.hpp"
#include "modi_type_def.h"

// example_rt_topic（双臂）
// ------------------------
// 演示 modi_sdk 的实时 topic 订阅（双臂整机关节维度 + 多末端状态）：
//   - RegisterSubscriber 一次注册多个 topic
//   - 回调运行在 SDK spin 线程（spin_frequency_hz）
//   - 主线程低频读取最新快照并打印；MoveJoint 目标由当前关节向量派生

namespace {

std::atomic<bool> g_running{true};
void SignalHandler(int) { g_running.store(false); }

// 回调与主线程共享的快照，互斥保护。
struct Snapshot {
  std::mutex mu;
  ControlModeArray control_modes;
  JointPositions jpos;
  JointVelocities jvel;
  JointTorques jtor;
  PoseArray ee_poses;
  WrenchArray ee_wrenches;
  modi_sdk::PlannerStatus planner = modi_sdk::PlannerStatus::kIdle;
};

// 通用序列打印：seq 需支持 size() 与 operator[]，元素需可流输出。
template <typename Seq>
void PrintSeq(const std::string& label, const Seq& seq) {
  std::cout << label << ": ";
  const int n = static_cast<int>(seq.size());
  for (int i = 0; i < n && i < seq.size(); ++i) std::cout << seq[i] << " ";
  std::cout << "\n";
}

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
  signal(SIGINT, SignalHandler);
  signal(SIGTERM, SignalHandler);

  modi_sdk::RobotClient::Config cfg;
  cfg.target_robot_id = device_id;
  cfg.domain_id = domain_id;
  auto client = std::make_shared<modi_sdk::RobotClient>(cfg);
  Snapshot snap;

  const std::vector<std::string> topics = {
      "/Robot/State/ControlMode",
      "/Robot/State/JointPositions",      "/Robot/State/JointVelocities",
      "/Robot/State/JointTorques",        "/Robot/State/EndEffectorPoses",
      "/Robot/State/EndEffectorWrenches", "/Robot/Motion/PlannerStatus",
  };

  // RT 回调：从 parser 取最新值写入快照。
  const int ret =
      client->RegisterSubscriber(topics, [&snap](const modi_sdk::Parser& p) {
        std::lock_guard<std::mutex> lk(snap.mu);
        snap.control_modes = p.Value<ControlModeArray>("/Robot/State/ControlMode");
        snap.jpos = p.Value<JointPositions>("/Robot/State/JointPositions");
        snap.jvel = p.Value<JointVelocities>("/Robot/State/JointVelocities");
        snap.jtor = p.Value<JointTorques>("/Robot/State/JointTorques");
        snap.ee_poses = p.Value<PoseArray>("/Robot/State/EndEffectorPoses");
        snap.ee_wrenches = p.Value<WrenchArray>("/Robot/State/EndEffectorWrenches");
        snap.planner = static_cast<modi_sdk::PlannerStatus>(
            p.Value<PlannerStatus>("/Robot/Motion/PlannerStatus").status());
      });
  if (ret < 0) {
    std::cerr << "RegisterSubscriber failed" << std::endl;
    return 1;
  }

  if (!client->Start()) {
    std::cerr << "RobotClient Start failed" << std::endl;
    return 1;
  }

  auto motion = client->Robot()->Motion();
  auto st = client->Robot()->State();
  auto seed = st->GetActuatorJointPositions();
  if (seed.empty()) {
    std::cerr << "GetActuatorJointPositions empty (is modi_system running?)\n";
    client->Stop();
    return 1;
  }
  const size_t dof = seed.size();
  const size_t half = dof / 2;
  auto alt = seed;
  if (half >= 1) {
    alt[0] += 0.25;
    alt[half] -= 0.25;
  } else {
    alt[0] += 0.25;
  }
  const std::vector<std::vector<double>> targets = {std::move(seed),
                                                    std::move(alt)};
  size_t target_idx = 0;

  auto next = std::chrono::steady_clock::now();
  const auto period = std::chrono::milliseconds(500);
  while (g_running.load()) {
    std::this_thread::sleep_until(next);
    next += period;

    // 在锁内拷贝出本周期所需字段，避免持锁打印。
    Snapshot s;
    {
      std::lock_guard<std::mutex> lk(snap.mu);
      s.control_modes = snap.control_modes;
      s.jpos = snap.jpos;
      s.jvel = snap.jvel;
      s.jtor = snap.jtor;
      s.ee_poses = snap.ee_poses;
      s.ee_wrenches = snap.ee_wrenches;
      s.planner = snap.planner;
    }

    std::cout << "---\n";
    if (s.control_modes.arm_names().size() == s.control_modes.modes().size()) {
      for (std::size_t i = 0; i < s.control_modes.modes().size(); ++i) {
        std::cout << s.control_modes.arm_names()[i] << " ControlMode: "
                  << s.control_modes.modes()[i] << "\n";
      }
    }
    PrintSeq("jpos", s.jpos.joint_positions());
    PrintSeq("jvel", s.jvel.joint_velocities());
    PrintSeq("jtorque", s.jtor.joint_torques());
    for (size_t i = 0; i < s.ee_poses.poses().size(); ++i) {
      PrintSeq("世界系 TCP[" + std::to_string(i) + "] xyzRPY (m, rad)",
               s.ee_poses.poses()[i].data());
    }
    for (size_t i = 0; i < s.ee_wrenches.wrenches().size(); ++i) {
      PrintSeq("ee[" + std::to_string(i) + "] wrench",
               s.ee_wrenches.wrenches()[i].data());
    }
    std::cout << "planner_status: " << static_cast<int>(s.planner) << "\n";

    // IDLE / FINISHED：发起下一段 MoveJoint，目标在两个姿态间切换。
    if (s.planner == modi_sdk::PlannerStatus::kIdle ||
        s.planner == modi_sdk::PlannerStatus::kFinished) {
      const auto& target = targets[target_idx];
      target_idx = (target_idx + 1) % targets.size();
      motion->MoveJoint(target, 0.01, 0.1);
    }
  }

  client->Stop();
  std::cout << "Done." << std::endl;
  return 0;
}
