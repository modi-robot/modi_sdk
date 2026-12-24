#include <charconv>
#include <string>
#include <string_view>
#include <cstdlib>
#include "dual_arm_client.hpp"


#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <modi_system_msgs/srv/cancel_calibration.hpp>
#include <modi_system_msgs/srv/fc_disable.hpp>
#include <modi_system_msgs/srv/fc_enable.hpp>
#include <modi_system_msgs/srv/fk_pos_solver.hpp>
#include <modi_system_msgs/srv/follow_joint.hpp>
#include <modi_system_msgs/srv/follow_pose.hpp>
#include <modi_system_msgs/srv/get_actuator_joint_acceleration_limits.hpp>
#include <modi_system_msgs/srv/get_actuator_joint_current_limits.hpp>
#include <modi_system_msgs/srv/get_actuator_joint_dof.hpp>
#include <modi_system_msgs/srv/get_actuator_joint_limits.hpp>
#include <modi_system_msgs/srv/get_actuator_joint_names.hpp>
#include <modi_system_msgs/srv/get_actuator_joint_positions.hpp>
#include <modi_system_msgs/srv/get_actuator_joint_torques_data.hpp>
#include <modi_system_msgs/srv/get_actuator_joint_velocities.hpp>
#include <modi_system_msgs/srv/get_actuator_joint_velocity_limits.hpp>
#include <modi_system_msgs/srv/get_all_joint_dof.hpp>
#include <modi_system_msgs/srv/get_all_joint_names.hpp>
#include <modi_system_msgs/srv/get_calibration_status.hpp>
#include <modi_system_msgs/srv/get_control_mode.hpp>
#include <modi_system_msgs/srv/get_control_period.hpp>
#include <modi_system_msgs/srv/get_current_arm_angles.hpp>
#include <modi_system_msgs/srv/get_end_effector_names.hpp>
#include <modi_system_msgs/srv/get_end_effector_poses.hpp>
#include <modi_system_msgs/srv/get_end_effector_velocity_limits.hpp>
#include <modi_system_msgs/srv/get_end_effector_wrenches_data.hpp>
#include <modi_system_msgs/srv/get_fbase_position.hpp>
#include <modi_system_msgs/srv/get_friction_identification_result.hpp>
#include <modi_system_msgs/srv/get_joint_friction_params.hpp>
#include <modi_system_msgs/srv/get_planner_status.hpp>
#include <modi_system_msgs/srv/get_robot_state.hpp>
#include <modi_system_msgs/srv/get_safety_state.hpp>
#include <modi_system_msgs/srv/get_tcp_offset.hpp>
#include <modi_system_msgs/srv/id_solver.hpp>
#include <modi_system_msgs/srv/move_circle.hpp>
#include <modi_system_msgs/srv/move_joint.hpp>
#include <modi_system_msgs/srv/move_line.hpp>
#include <modi_system_msgs/srv/move_line_waypoints.hpp>
#include <modi_system_msgs/srv/move_spline.hpp>
#include <modi_system_msgs/srv/set_cartesian_fc_params.hpp>
#include <modi_system_msgs/srv/set_collision_residuals.hpp>
#include <modi_system_msgs/srv/set_installation_position.hpp>
#include <modi_system_msgs/srv/set_joint_friction_params.hpp>
#include <modi_system_msgs/srv/solve_ik_pos.hpp>
#include <modi_system_msgs/srv/start_friction_identification.hpp>
#include <modi_system_msgs/srv/stop_motion.hpp>
#include <stdexcept>
#include <thread>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;
}

DualArmClient::DualArmClient(const int& argc, char** argv,
                             const std::string& name) {
  const bool help = argc > 1 && (std::string_view(argv[1]) == "--help" ||
                                  std::string_view(argv[1]) == "-h");
  if (argc < 3 || help) {
    (help ? std::cout : std::cerr) << "用法 " << argv[0]
                                   << " <robot_id> <domain_id> [示例选项]\n";
    std::exit(help ? 0 : 2);
  }
  const std::string device_id(argv[1]);
  const std::string_view domain(argv[2]);
  int domain_id = 0;
  const auto end = domain.data() + domain.size();
  const auto parsed = std::from_chars(domain.data(), end, domain_id);
  if (device_id.empty() || device_id.size() > 64 ||
      device_id.find_first_not_of(
          "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") != std::string::npos ||
      parsed.ec != std::errc{} || parsed.ptr != end || domain_id < 0 || domain_id > 232) {
    std::cerr << "设备 ID 应为 1～64 个字母、数字或下划线，域号应为 0～232 的整数\n";
    throw std::invalid_argument("设备 ID 或域号无效");
  }
  args_.assign(argv + 3, argv + argc);
  // 中断只通知主循环退出，保留节点以便停止运动、取消辨识或退出力控。
  rclcpp::InitOptions options;
  options.set_domain_id(domain_id);
  rclcpp::init(0, nullptr, options, rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) { interrupted = 1; });
  std::signal(SIGTERM, [](int) { interrupted = 1; });
  node_ = std::make_shared<rclcpp::Node>(name, "/" + device_id);
}

DualArmClient::~DualArmClient() {
  if (motion_pending_ && rclcpp::ok()) {
    try {
      Stop();
    } catch (const std::exception& e) {
      std::cerr << "未确认停止，请检查设备 " << e.what() << '\n';
    }
  }
  clients_.clear();
  node_.reset();
  rclcpp::shutdown();
}

template <typename Service>
std::shared_ptr<typename Service::Response> DualArmClient::Call(
    const std::string& path, const typename Service::Request& request,
    const int& timeout_ms, const bool& check_error) {
  const auto timeout = std::chrono::milliseconds(timeout_ms);
  auto& entry = clients_[path];
  if (!entry) entry = node_->create_client<Service>("Robot/" + path);
  auto client = std::dynamic_pointer_cast<rclcpp::Client<Service>>(entry);
  if (!client || !client->wait_for_service(timeout))
    throw std::runtime_error(path + " 服务不可用，请检查机器人编号和 DDS 域");
  auto req = std::make_shared<typename Service::Request>(request);
  req->request_id = std::string(node_->get_name()) + "-" +
                    std::to_string(Clock::now().time_since_epoch().count());
  const bool motion =
      path.rfind("Motion/Move", 0) == 0 || path.rfind("Motion/Follow", 0) == 0;
  const bool writes = motion || path.rfind("Model/Set", 0) == 0 ||
                      path.rfind("Force/Set", 0) == 0 ||
                      path == "Force/FcEnable" ||
                      path == "Calibration/StartFrictionIdentification";
  if (writes && !Running())
    throw std::runtime_error("已取消控制请求 " + path);
  const bool previous = motion_pending_;
  if (motion) motion_pending_ = true;
  auto future = client->async_send_request(req);
  if (rclcpp::spin_until_future_complete(node_, future, timeout) !=
      rclcpp::FutureReturnCode::SUCCESS) {
    client->remove_pending_request(future);
    throw std::runtime_error(path + " 等待响应超时或被中断，未重发");
  }
  auto response = future.get();
  if (response->error_code != 0) {
    if (motion) motion_pending_ = previous;
    if (check_error)
      throw std::runtime_error(path + " 错误码 " +
                               std::to_string(response->error_code) + " " +
                               response->message);
  }
  return response;
}

void DualArmClient::RequireReady() {
  auto arms = Call<srv::GetArmNames>("Model/GetArmNames");
  if (arms->names.size() != 2 ||
      Call<srv::GetActuatorJointPositions>("State/GetActuatorJointPositions")
              ->values.size() != 14)
    throw std::runtime_error("需要两条七轴机械臂");
  if (Call<srv::GetSafetyState>("Manager/GetSafetyState")->state != 0 ||
      Call<srv::GetRobotState>("Manager/GetRobotState")->state != 3 ||
      Call<srv::GetControlMode>("State/GetControlMode")->modes !=
          std::vector<int32_t>{5, 5})
    throw std::runtime_error("双臂须已使能、安全正常并处于位置控制模式");
  const auto status =
      Call<srv::GetPlannerStatus>("Motion/GetPlannerStatus")->status;
  if (status != 0 && status != 2)
    throw std::runtime_error("规划器忙或存在错误");
}

void DualArmClient::MoveJoint(const std::vector<double>& q,
                              const double& velocity,
                              const double& acceleration,
                              const double& tolerance_deg) {
  if (q.size() != 14 || !std::all_of(q.begin(), q.end(),
                                     [](double v) { return std::isfinite(v); }))
    throw std::invalid_argument("双臂目标须为 14 个有限关节角");
  srv::MoveJoint::Request req;
  req.joint_positions = q;
  req.velocity = velocity;
  req.acceleration = acceleration;
  Call<srv::MoveJoint>("Motion/MoveJoint", req);
  const auto deadline = Clock::now() + 120s;
  const double tolerance = tolerance_deg * std::acos(-1.0) / 180.0;
  while (Running() && Clock::now() < deadline) {
    const auto status =
        Call<srv::GetPlannerStatus>("Motion/GetPlannerStatus")->status;
    if (status < 0) throw std::runtime_error("关节规划失败");
    if (status == 2 || status == 0) {
      const auto actual = Call<srv::GetActuatorJointPositions>(
          "State/GetActuatorJointPositions");
      if (actual->values.size() == q.size() &&
          std::equal(q.begin(), q.end(), actual->values.begin(),
                     [tolerance](double a, double b) {
                       return std::abs(a - b) <= tolerance;
                     })) {
        motion_pending_ = false;
        return;
      }
    }
    std::this_thread::sleep_for(20ms);
  }
  throw std::runtime_error("等待关节到位超时或被中断");
}

void DualArmClient::WaitIdle() {
  const auto start_deadline = Clock::now() + 10s;
  const auto deadline = Clock::now() + 120s;
  bool planning = false;
  while (Running() && Clock::now() < deadline) {
    const auto status =
        Call<srv::GetPlannerStatus>("Motion/GetPlannerStatus")->status;
    if (status < 0) throw std::runtime_error("运动规划失败");
    if (status == 1) planning = true;
    // 首次查询可能仍是上一段的完成状态。短轨迹可能在两次采样间完成。
    if (!planning && Clock::now() >= start_deadline && status != 2)
      throw std::runtime_error("等待运动开始超时");
    if (status == 2 && (planning || Clock::now() >= start_deadline)) {
      motion_pending_ = false;
      return;
    }
    std::this_thread::sleep_for(10ms);
  }
  throw std::runtime_error("等待运动结束超时或被中断");
}

void DualArmClient::Stop() {
  srv::StopMotion::Request req;
  req.acceleration = 8.0;
  motion_pending_ = false;
  Call<srv::StopMotion>("Motion/StopMotion", req);
}

bool DualArmClient::Running() const { return !interrupted && rclcpp::ok(); }
rclcpp::Node::SharedPtr DualArmClient::node() const { return node_; }
const std::vector<std::string>& DualArmClient::args() const { return args_; }

// 仅实例化示例调用的服务，模板实现不进入头文件。
#define MODI_ROS_SERVICE(Name)                  \
  template std::shared_ptr<srv::Name::Response> \
  DualArmClient::Call<srv::Name>(               \
      const std::string&, const srv::Name::Request&, const int&, const bool&);
MODI_ROS_SERVICE(CancelCalibration)
MODI_ROS_SERVICE(FcDisable)
MODI_ROS_SERVICE(FcEnable)
MODI_ROS_SERVICE(FkPosSolver)
MODI_ROS_SERVICE(FollowJoint)
MODI_ROS_SERVICE(FollowPose)
MODI_ROS_SERVICE(GetActuatorJointAccelerationLimits)
MODI_ROS_SERVICE(GetActuatorJointCurrentLimits)
MODI_ROS_SERVICE(GetActuatorJointDOF)
MODI_ROS_SERVICE(GetActuatorJointLimits)
MODI_ROS_SERVICE(GetActuatorJointNames)
MODI_ROS_SERVICE(GetActuatorJointPositions)
MODI_ROS_SERVICE(GetActuatorJointTorquesData)
MODI_ROS_SERVICE(GetActuatorJointVelocities)
MODI_ROS_SERVICE(GetActuatorJointVelocityLimits)
MODI_ROS_SERVICE(GetAllJointDOF)
MODI_ROS_SERVICE(GetAllJointNames)
MODI_ROS_SERVICE(GetArmNames)
MODI_ROS_SERVICE(GetCalibrationStatus)
MODI_ROS_SERVICE(GetControlMode)
MODI_ROS_SERVICE(GetControlPeriod)
MODI_ROS_SERVICE(GetCurrentArmAngles)
MODI_ROS_SERVICE(GetEndEffectorNames)
MODI_ROS_SERVICE(GetEndEffectorPoses)
MODI_ROS_SERVICE(GetEndEffectorVelocityLimits)
MODI_ROS_SERVICE(GetEndEffectorWrenchesData)
MODI_ROS_SERVICE(GetFbasePosition)
MODI_ROS_SERVICE(GetFrictionIdentificationResult)
MODI_ROS_SERVICE(GetJointFrictionParams)
MODI_ROS_SERVICE(GetPlannerStatus)
MODI_ROS_SERVICE(GetRobotState)
MODI_ROS_SERVICE(GetSafetyState)
MODI_ROS_SERVICE(GetTcpOffset)
MODI_ROS_SERVICE(IdSolver)
MODI_ROS_SERVICE(MoveCircle)
MODI_ROS_SERVICE(MoveJoint)
MODI_ROS_SERVICE(MoveLine)
MODI_ROS_SERVICE(MoveLineWaypoints)
MODI_ROS_SERVICE(MoveSpline)
MODI_ROS_SERVICE(SetCartesianFcParams)
MODI_ROS_SERVICE(SetCollisionResiduals)
MODI_ROS_SERVICE(SetInstallationPosition)
MODI_ROS_SERVICE(SetJointFrictionParams)
MODI_ROS_SERVICE(SolveIkPos)
MODI_ROS_SERVICE(StartFrictionIdentification)
MODI_ROS_SERVICE(StopMotion)
#undef MODI_ROS_SERVICE
