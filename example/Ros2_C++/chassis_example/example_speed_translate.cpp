/** @brief 上电后周期发送速度目标约三秒，停车并下电。 */
#include <chrono>
#include <exception>
#include <iostream>
#include <modi_system_msgs/srv/set_chassis_max_base_linear_speed.hpp>
#include <modi_system_msgs/srv/speed_translate.hpp>
#include <thread>

#include "chassis_client.hpp"

int main(int argc, char** argv) try {
  ChassisClient client(argc, argv, "modi_chassis_speed_translate");
  client.PowerOn();
  {
    srv::SetChassisMaxBaseLinearSpeed::Request req;
    req.value = 0.2;
    client.Call<srv::SetChassisMaxBaseLinearSpeed>(
        "Model/SetMaxBaseLinearSpeed", req);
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

  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
