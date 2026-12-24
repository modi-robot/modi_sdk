#include <unistd.h>
/** @brief 在交互终端控制底盘，按空格停车，Esc 退出。 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <iostream>
#include <modi_system_msgs/srv/get_chassis_max_base_angular_speed.hpp>
#include <modi_system_msgs/srv/get_chassis_max_base_linear_speed.hpp>
#include <modi_system_msgs/srv/speed_ackermann.hpp>
#include <modi_system_msgs/srv/speed_translate.hpp>
#include <stdexcept>
#include <string>

#include "chassis_client.hpp"

int main(int argc, char** argv) try {
  ChassisClient client(argc, argv, "modi_chassis_keyboard_control");

  if (!isatty(STDIN_FILENO)) throw std::runtime_error("需要交互式终端");
  const auto linear = client
                          .Call<srv::GetChassisMaxBaseLinearSpeed>(
                              "Model/GetMaxBaseLinearSpeed")
                          ->value;
  const auto angular = client
                           .Call<srv::GetChassisMaxBaseAngularSpeed>(
                               "Model/GetMaxBaseAngularSpeed")
                           ->value;
  if (!std::isfinite(linear) || !std::isfinite(angular) || linear <= 0 ||
      angular <= 0)
    throw std::runtime_error("无效速度上限");
  client.PowerOn();
  bool turn = false, moving = false;
  int scale = 6;
  auto last = std::chrono::steady_clock::now();
  std::cout << "w/s 前后 a/d 左右 q/e/z/c 斜向 m 切换模式 +/- 调速 空格或 x "
               "停车 Esc 退出\n";
  while (client.Running()) {
    char key = client.ReadKey();
    if (key == 27) break;
    if (key == 'm') {
      turn = !turn;
      std::cout << (turn ? "阿克曼" : "平移") << std::endl;
    }
    if (key == '+' || key == '=') scale = std::min(10, scale + 1);
    if (key == '-') scale = std::max(1, scale - 1);
    auto now = std::chrono::steady_clock::now();
    if (!key && now - last < std::chrono::milliseconds(150)) continue;
    if (!key || std::string("wsadqezc").find(key) == std::string::npos) {
      if (moving) client.Stop();
      moving = false;
      continue;
    }
    const int x = std::string("wqe").find(key) != std::string::npos   ? 1
                  : std::string("szc").find(key) != std::string::npos ? -1
                                                                      : 0;
    const int y = std::string("aqz").find(key) != std::string::npos   ? 1
                  : std::string("dec").find(key) != std::string::npos ? -1
                                                                      : 0;
    const double ratio = scale / 10.0;
    if (turn) {
      srv::SpeedAckermann::Request req;
      req.vx = x * linear * ratio;
      req.vz = y * angular * ratio;
      client.Call<srv::SpeedAckermann>("Motion/SpeedAckermann", req);
    } else {
      srv::SpeedTranslate::Request req;
      req.vx = x * linear * ratio / std::hypot(x, y);
      req.vy = y * linear * ratio / std::hypot(x, y);
      client.Call<srv::SpeedTranslate>("Motion/SpeedTranslate", req);
    }
    moving = true;
    last = now;
  }
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
