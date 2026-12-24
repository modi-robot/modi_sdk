#include "chassis_client.hpp"

#include <poll.h>
#include <unistd.h>

#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <modi_system_msgs/srv/cancel_docking.hpp>
#include <modi_system_msgs/srv/clear_chassis_faults.hpp>
#include <modi_system_msgs/srv/estop.hpp>
#include <modi_system_msgs/srv/get_chassis_base_velocity.hpp>
#include <modi_system_msgs/srv/get_chassis_control_period.hpp>
#include <modi_system_msgs/srv/get_chassis_map_info.hpp>
#include <modi_system_msgs/srv/get_chassis_max_base_angular_accel.hpp>
#include <modi_system_msgs/srv/get_chassis_max_base_angular_speed.hpp>
#include <modi_system_msgs/srv/get_chassis_max_base_linear_accel.hpp>
#include <modi_system_msgs/srv/get_chassis_max_base_linear_speed.hpp>
#include <modi_system_msgs/srv/get_chassis_steering_joint_names.hpp>
#include <modi_system_msgs/srv/get_chassis_wheel_count.hpp>
#include <modi_system_msgs/srv/get_chassis_wheel_joint_names.hpp>
#include <modi_system_msgs/srv/get_chassis_wheel_positions.hpp>
#include <modi_system_msgs/srv/get_chassis_wheel_radius.hpp>
#include <modi_system_msgs/srv/get_chassis_wheel_speeds.hpp>
#include <modi_system_msgs/srv/get_docking_state.hpp>
#include <modi_system_msgs/srv/get_navigation_status.hpp>
#include <modi_system_msgs/srv/get_robot_domain_id.hpp>
#include <modi_system_msgs/srv/get_robot_name.hpp>
#include <modi_system_msgs/srv/get_robot_state.hpp>
#include <modi_system_msgs/srv/get_safety_state.hpp>
#include <modi_system_msgs/srv/get_slam_map_list.hpp>
#include <modi_system_msgs/srv/get_slam_mode.hpp>
#include <modi_system_msgs/srv/get_ultrasonic_radar_data.hpp>
#include <modi_system_msgs/srv/load_map.hpp>
#include <modi_system_msgs/srv/move_holonomic_in_map.hpp>
#include <modi_system_msgs/srv/power_off.hpp>
#include <modi_system_msgs/srv/power_on.hpp>
#include <modi_system_msgs/srv/save_slam_map.hpp>
#include <modi_system_msgs/srv/set_chassis_max_base_angular_accel.hpp>
#include <modi_system_msgs/srv/set_chassis_max_base_angular_speed.hpp>
#include <modi_system_msgs/srv/set_chassis_max_base_linear_accel.hpp>
#include <modi_system_msgs/srv/set_chassis_max_base_linear_speed.hpp>
#include <modi_system_msgs/srv/set_robot_domain_id.hpp>
#include <modi_system_msgs/srv/set_slam_mode.hpp>
#include <modi_system_msgs/srv/speed_ackermann.hpp>
#include <modi_system_msgs/srv/speed_holonomic.hpp>
#include <modi_system_msgs/srv/speed_translate.hpp>
#include <modi_system_msgs/srv/start_docking.hpp>
#include <modi_system_msgs/srv/stop_chassis_motion.hpp>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <type_traits>

namespace {
volatile std::sig_atomic_t interrupted = 0;
using Clock = std::chrono::steady_clock;
}  // namespace

ChassisClient::ChassisClient(const int& argc, char** argv,
                             const std::string& name,
                             const std::string& options) {
  const bool help = argc > 1 && (std::string_view(argv[1]) == "-h" ||
                                 std::string_view(argv[1]) == "--help");
  if (help || argc < 3 || (argc != 3 && options.empty())) {
    (help ? std::cout : std::cerr)
        << "用法 " << argv[0] << " <chassis_id> <domain_id> " << options
        << '\n';
    std::exit(help ? 0 : 2);
  }
  const std::string id(argv[1]);
  const std::string_view value(argv[2]);
  const auto end = value.data() + value.size();
  int domain = 0;
  const auto parsed = std::from_chars(value.data(), end, domain);
  if (id.empty() || id.size() > 64 ||
      id.find_first_not_of(
          "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") !=
          std::string::npos ||
      parsed.ec != std::errc{} || parsed.ptr != end || domain < 0 ||
      domain > 232)
    throw std::invalid_argument("请提供有效的底盘 ID 和 0～232 的 DDS 域号");
  rclcpp::InitOptions init;
  init.set_domain_id(domain);
  rclcpp::init(0, nullptr, init, rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) { interrupted = 1; });
  std::signal(SIGTERM, [](int) { interrupted = 1; });
  node_ = std::make_shared<rclcpp::Node>(name, "/" + id);
}

ChassisClient::~ChassisClient() {
  if (interactive_) tcsetattr(STDIN_FILENO, TCSANOW, &previous_);
  try {
    if (moving_) Stop();
  } catch (const std::exception& e) {
    std::cerr << "未确认停车 " << e.what() << '\n';
  }
  try {
    if (localizing_) {
      srv::SetSlamMode::Request req;
      req.mode = "idle";
      Call<srv::SetSlamMode>("Manager/SetSlamMode", req, 35000);
    }
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
  }
  try {
    if (powered_) Call<srv::PowerOff>("Manager/PowerOff");
  } catch (const std::exception& e) {
    std::cerr << "未确认下电 " << e.what() << '\n';
  }
  try {
    if (docking_) {
      Call<srv::CancelDocking>("Motion/CancelDocking");
      const auto end = Clock::now() + std::chrono::seconds(10);
      while (Call<srv::GetDockingState>("Motion/GetDockingState")->active) {
        if (Clock::now() >= end) throw std::runtime_error("未确认回充已结束");
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
  }
  rclcpp::shutdown();
}

bool ChassisClient::Running() const { return rclcpp::ok() && !interrupted; }

template <typename Service>
std::shared_ptr<typename Service::Response> ChassisClient::Call(
    const std::string& path, const typename Service::Request& request,
    const int& timeout_ms) {
  auto& slot = clients_[path];
  if (!slot) slot = node_->create_client<Service>("Chassis/" + path);
  auto connection = std::dynamic_pointer_cast<rclcpp::Client<Service>>(slot);
  const auto timeout = std::chrono::milliseconds(timeout_ms);
  if (!connection || !connection->wait_for_service(timeout))
    throw std::runtime_error(path + " 服务不可用，请核对底盘 ID 和域号");
  auto req = std::make_shared<typename Service::Request>(request);
  req->request_id = std::string(node_->get_name()) + "-" +
                    std::to_string(Clock::now().time_since_epoch().count());
  const bool motion =
      path.rfind("Motion/Speed", 0) == 0 || path == "Motion/moveHolonomicInMap";
  if (!Running() &&
      (motion || path == "Manager/PowerOn" || path == "Motion/StartDocking"))
    throw std::runtime_error("已取消控制请求");
  if (motion) moving_ = true;
  if (path == "Manager/PowerOn") powered_ = true;
  if (path == "Motion/StartDocking") docking_ = true;
  if constexpr (std::is_same_v<Service, srv::SetSlamMode>) {
    if (req->mode == "localization") localizing_ = true;
  }
  auto future = connection->async_send_request(req);
  if (rclcpp::spin_until_future_complete(node_, future, timeout) !=
      rclcpp::FutureReturnCode::SUCCESS) {
    connection->remove_pending_request(future);
    throw std::runtime_error(path + " 响应超时，未重发");
  }
  auto response = future.get();
  if (response->error_code != 0)
    throw std::runtime_error(path + " 错误码 " +
                             std::to_string(response->error_code) + " " +
                             response->message);
  if (path == "Manager/PowerOff") powered_ = false;
  if (path == "Motion/StopMotion") moving_ = false;
  if constexpr (std::is_same_v<Service, srv::GetDockingState>) {
    if (!response->active) docking_ = false;
  }
  return response;
}

void ChassisClient::PowerOn() {
  Call<srv::ClearChassisFaults>("Manager/ClearFaults");
  if (Call<srv::GetSafetyState>("Manager/GetSafetyState")->state != 0)
    throw std::runtime_error("底盘安全状态异常");
  Call<srv::PowerOn>("Manager/PowerOn");
}

void ChassisClient::Stop() {
  srv::StopChassisMotion::Request req;
  req.acceleration = 0.5;
  Call<srv::StopChassisMotion>("Motion/StopMotion", req);
}

void ChassisClient::Navigate(const double& x) {
  auto deadline = Clock::now() + std::chrono::seconds(30);
  while (Running() &&
         !Call<srv::GetChassisBasePose>("State/GetBasePose")->valid) {
    if (Clock::now() >= deadline) throw std::runtime_error("等待定位超时");
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  srv::MoveHolonomicInMap::Request req;
  auto& target = req.target_poses.emplace_back();
  target.x = x;
  target.valid = true;
  Call<srv::MoveHolonomicInMap>("Motion/moveHolonomicInMap", req);
  deadline = Clock::now() + std::chrono::seconds(120);
  while (Running() && Clock::now() < deadline) {
    auto pose = Call<srv::GetChassisBasePose>("State/GetBasePose");
    int status =
        Call<srv::GetNavigationStatus>("State/GetNavigationStatus")->value;
    if (!pose->valid || status < 0 || status >= 3)
      throw std::runtime_error("定位或导航异常");
    if ((status == 0 || status == 2) &&
        std::hypot(pose->x - x, pose->y) < 0.08 &&
        std::abs(std::remainder(pose->yaw, 2 * M_PI)) < 0.08) {
      std::cout << "到达目标\n";
      Stop();
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  throw std::runtime_error("导航超时或中断");
}

char ChassisClient::ReadKey() {
  if (!interactive_) {
    if (tcgetattr(STDIN_FILENO, &previous_) != 0)
      throw std::runtime_error("需要交互式终端");
    auto mode = previous_;
    mode.c_lflag &= ~(ICANON | ECHO);
    if (tcsetattr(STDIN_FILENO, TCSANOW, &mode) != 0)
      throw std::runtime_error("设置终端输入失败");
    interactive_ = true;
  }
  pollfd input{STDIN_FILENO, POLLIN, 0};
  const int count = poll(&input, 1, 50);
  if (!Running() || count == 0) return 0;
  char key = 0;
  if (count < 0 || !(input.revents & POLLIN) ||
      read(STDIN_FILENO, &key, 1) != 1)
    throw std::runtime_error("读取键盘失败");
  return key;
}

// 显式实例化底盘示例使用的服务。
template std::shared_ptr<srv::CancelDocking::Response>
ChassisClient::Call<srv::CancelDocking>(const std::string&,
                                        const srv::CancelDocking::Request&,
                                        const int&);
template std::shared_ptr<srv::ClearChassisFaults::Response>
ChassisClient::Call<srv::ClearChassisFaults>(
    const std::string&, const srv::ClearChassisFaults::Request&, const int&);
template std::shared_ptr<srv::Estop::Response> ChassisClient::Call<srv::Estop>(
    const std::string&, const srv::Estop::Request&, const int&);
template std::shared_ptr<srv::GetChassisBasePose::Response>
ChassisClient::Call<srv::GetChassisBasePose>(
    const std::string&, const srv::GetChassisBasePose::Request&, const int&);
template std::shared_ptr<srv::GetChassisBaseVelocity::Response>
ChassisClient::Call<srv::GetChassisBaseVelocity>(
    const std::string&, const srv::GetChassisBaseVelocity::Request&,
    const int&);
template std::shared_ptr<srv::GetChassisControlPeriod::Response>
ChassisClient::Call<srv::GetChassisControlPeriod>(
    const std::string&, const srv::GetChassisControlPeriod::Request&,
    const int&);
template std::shared_ptr<srv::GetChassisMapInfo::Response>
ChassisClient::Call<srv::GetChassisMapInfo>(
    const std::string&, const srv::GetChassisMapInfo::Request&, const int&);
template std::shared_ptr<srv::GetChassisMaxBaseAngularAccel::Response>
ChassisClient::Call<srv::GetChassisMaxBaseAngularAccel>(
    const std::string&, const srv::GetChassisMaxBaseAngularAccel::Request&,
    const int&);
template std::shared_ptr<srv::GetChassisMaxBaseAngularSpeed::Response>
ChassisClient::Call<srv::GetChassisMaxBaseAngularSpeed>(
    const std::string&, const srv::GetChassisMaxBaseAngularSpeed::Request&,
    const int&);
template std::shared_ptr<srv::GetChassisMaxBaseLinearAccel::Response>
ChassisClient::Call<srv::GetChassisMaxBaseLinearAccel>(
    const std::string&, const srv::GetChassisMaxBaseLinearAccel::Request&,
    const int&);
template std::shared_ptr<srv::GetChassisMaxBaseLinearSpeed::Response>
ChassisClient::Call<srv::GetChassisMaxBaseLinearSpeed>(
    const std::string&, const srv::GetChassisMaxBaseLinearSpeed::Request&,
    const int&);
template std::shared_ptr<srv::GetChassisSteeringJointNames::Response>
ChassisClient::Call<srv::GetChassisSteeringJointNames>(
    const std::string&, const srv::GetChassisSteeringJointNames::Request&,
    const int&);
template std::shared_ptr<srv::GetChassisWheelCount::Response>
ChassisClient::Call<srv::GetChassisWheelCount>(
    const std::string&, const srv::GetChassisWheelCount::Request&, const int&);
template std::shared_ptr<srv::GetChassisWheelJointNames::Response>
ChassisClient::Call<srv::GetChassisWheelJointNames>(
    const std::string&, const srv::GetChassisWheelJointNames::Request&,
    const int&);
template std::shared_ptr<srv::GetChassisWheelPositions::Response>
ChassisClient::Call<srv::GetChassisWheelPositions>(
    const std::string&, const srv::GetChassisWheelPositions::Request&,
    const int&);
template std::shared_ptr<srv::GetChassisWheelRadius::Response>
ChassisClient::Call<srv::GetChassisWheelRadius>(
    const std::string&, const srv::GetChassisWheelRadius::Request&, const int&);
template std::shared_ptr<srv::GetChassisWheelSpeeds::Response>
ChassisClient::Call<srv::GetChassisWheelSpeeds>(
    const std::string&, const srv::GetChassisWheelSpeeds::Request&, const int&);
template std::shared_ptr<srv::GetDockingState::Response>
ChassisClient::Call<srv::GetDockingState>(const std::string&,
                                          const srv::GetDockingState::Request&,
                                          const int&);
template std::shared_ptr<srv::GetNavigationStatus::Response>
ChassisClient::Call<srv::GetNavigationStatus>(
    const std::string&, const srv::GetNavigationStatus::Request&, const int&);
template std::shared_ptr<srv::GetRobotDomainId::Response>
ChassisClient::Call<srv::GetRobotDomainId>(
    const std::string&, const srv::GetRobotDomainId::Request&, const int&);
template std::shared_ptr<srv::GetRobotName::Response>
ChassisClient::Call<srv::GetRobotName>(const std::string&,
                                       const srv::GetRobotName::Request&,
                                       const int&);
template std::shared_ptr<srv::GetRobotState::Response>
ChassisClient::Call<srv::GetRobotState>(const std::string&,
                                        const srv::GetRobotState::Request&,
                                        const int&);
template std::shared_ptr<srv::GetSafetyState::Response>
ChassisClient::Call<srv::GetSafetyState>(const std::string&,
                                         const srv::GetSafetyState::Request&,
                                         const int&);
template std::shared_ptr<srv::GetSlamMapList::Response>
ChassisClient::Call<srv::GetSlamMapList>(const std::string&,
                                         const srv::GetSlamMapList::Request&,
                                         const int&);
template std::shared_ptr<srv::GetSlamMode::Response>
ChassisClient::Call<srv::GetSlamMode>(const std::string&,
                                      const srv::GetSlamMode::Request&,
                                      const int&);
template std::shared_ptr<srv::GetUltrasonicRadarData::Response>
ChassisClient::Call<srv::GetUltrasonicRadarData>(
    const std::string&, const srv::GetUltrasonicRadarData::Request&,
    const int&);
template std::shared_ptr<srv::LoadMap::Response>
ChassisClient::Call<srv::LoadMap>(const std::string&,
                                  const srv::LoadMap::Request&, const int&);
template std::shared_ptr<srv::MoveHolonomicInMap::Response>
ChassisClient::Call<srv::MoveHolonomicInMap>(
    const std::string&, const srv::MoveHolonomicInMap::Request&, const int&);
template std::shared_ptr<srv::PowerOff::Response>
ChassisClient::Call<srv::PowerOff>(const std::string&,
                                   const srv::PowerOff::Request&, const int&);
template std::shared_ptr<srv::PowerOn::Response>
ChassisClient::Call<srv::PowerOn>(const std::string&,
                                  const srv::PowerOn::Request&, const int&);
template std::shared_ptr<srv::SaveSlamMap::Response>
ChassisClient::Call<srv::SaveSlamMap>(const std::string&,
                                      const srv::SaveSlamMap::Request&,
                                      const int&);
template std::shared_ptr<srv::SetChassisMaxBaseAngularAccel::Response>
ChassisClient::Call<srv::SetChassisMaxBaseAngularAccel>(
    const std::string&, const srv::SetChassisMaxBaseAngularAccel::Request&,
    const int&);
template std::shared_ptr<srv::SetChassisMaxBaseAngularSpeed::Response>
ChassisClient::Call<srv::SetChassisMaxBaseAngularSpeed>(
    const std::string&, const srv::SetChassisMaxBaseAngularSpeed::Request&,
    const int&);
template std::shared_ptr<srv::SetChassisMaxBaseLinearAccel::Response>
ChassisClient::Call<srv::SetChassisMaxBaseLinearAccel>(
    const std::string&, const srv::SetChassisMaxBaseLinearAccel::Request&,
    const int&);
template std::shared_ptr<srv::SetChassisMaxBaseLinearSpeed::Response>
ChassisClient::Call<srv::SetChassisMaxBaseLinearSpeed>(
    const std::string&, const srv::SetChassisMaxBaseLinearSpeed::Request&,
    const int&);
template std::shared_ptr<srv::SetRobotDomainId::Response>
ChassisClient::Call<srv::SetRobotDomainId>(
    const std::string&, const srv::SetRobotDomainId::Request&, const int&);
template std::shared_ptr<srv::SetSlamMode::Response>
ChassisClient::Call<srv::SetSlamMode>(const std::string&,
                                      const srv::SetSlamMode::Request&,
                                      const int&);
template std::shared_ptr<srv::SpeedAckermann::Response>
ChassisClient::Call<srv::SpeedAckermann>(const std::string&,
                                         const srv::SpeedAckermann::Request&,
                                         const int&);
template std::shared_ptr<srv::SpeedHolonomic::Response>
ChassisClient::Call<srv::SpeedHolonomic>(const std::string&,
                                         const srv::SpeedHolonomic::Request&,
                                         const int&);
template std::shared_ptr<srv::SpeedTranslate::Response>
ChassisClient::Call<srv::SpeedTranslate>(const std::string&,
                                         const srv::SpeedTranslate::Request&,
                                         const int&);
template std::shared_ptr<srv::StartDocking::Response>
ChassisClient::Call<srv::StartDocking>(const std::string&,
                                       const srv::StartDocking::Request&,
                                       const int&);
template std::shared_ptr<srv::StopChassisMotion::Response>
ChassisClient::Call<srv::StopChassisMotion>(
    const std::string&, const srv::StopChassisMotion::Request&, const int&);
