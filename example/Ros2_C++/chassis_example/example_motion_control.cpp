/** @brief 设置运动限制，依次控制底盘平移、转向和全向移动。 */
#include <chrono>
#include <exception>
#include <iostream>
#include <modi_system_msgs/srv/set_chassis_max_base_angular_accel.hpp>
#include <modi_system_msgs/srv/set_chassis_max_base_angular_speed.hpp>
#include <modi_system_msgs/srv/set_chassis_max_base_linear_accel.hpp>
#include <modi_system_msgs/srv/set_chassis_max_base_linear_speed.hpp>
#include <modi_system_msgs/srv/speed_ackermann.hpp>
#include <modi_system_msgs/srv/speed_holonomic.hpp>
#include <modi_system_msgs/srv/speed_translate.hpp>
#include <thread>

#include "chassis_client.hpp"

int main(int argc, char** argv) try {
  ChassisClient client(argc, argv, "modi_chassis_motion_control");
  client.PowerOn();
  {
    srv::SetChassisMaxBaseLinearSpeed::Request req;
    req.value = 0.3;
    client.Call<srv::SetChassisMaxBaseLinearSpeed>(
        "Model/SetMaxBaseLinearSpeed", req);
  }
  {
    srv::SetChassisMaxBaseAngularSpeed::Request req;
    req.value = 0.6;
    client.Call<srv::SetChassisMaxBaseAngularSpeed>(
        "Model/SetMaxBaseAngularSpeed", req);
  }
  {
    srv::SetChassisMaxBaseLinearAccel::Request req;
    req.value = 0.8;
    client.Call<srv::SetChassisMaxBaseLinearAccel>(
        "Model/SetMaxBaseLinearAccel", req);
  }
  {
    srv::SetChassisMaxBaseAngularAccel::Request req;
    req.value = 1.2;
    client.Call<srv::SetChassisMaxBaseAngularAccel>(
        "Model/SetMaxBaseAngularAccel", req);
  }
  {
    srv::SpeedTranslate::Request req;
    req.vx = 0.2;
    req.vy = 0.0;

    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (client.Running() && std::chrono::steady_clock::now() < end) {
      client.Call<srv::SpeedTranslate>("Motion/SpeedTranslate", req);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    client.Stop();
    if (!client.Running()) return 0;
  }
  {
    srv::SpeedAckermann::Request req;
    req.vx = 0.15;
    req.vz = 0.3;

    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (client.Running() && std::chrono::steady_clock::now() < end) {
      client.Call<srv::SpeedAckermann>("Motion/SpeedAckermann", req);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    client.Stop();
    if (!client.Running()) return 0;
  }
  {
    srv::SpeedHolonomic::Request req;
    req.vx = 0.15;
    req.vy = 0.1;
    req.wz = 0.2;

    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (client.Running() && std::chrono::steady_clock::now() < end) {
      client.Call<srv::SpeedHolonomic>("Motion/SpeedHolonomic", req);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    client.Stop();
    if (!client.Running()) return 0;
  }

  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
