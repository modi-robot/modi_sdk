/** @brief 连续查看底盘实际速度、地图位姿、导航和轮组状态。 */
#include <chrono>
#include <exception>
#include <iostream>
#include <modi_system_msgs/srv/get_chassis_base_pose.hpp>
#include <modi_system_msgs/srv/get_chassis_base_velocity.hpp>
#include <modi_system_msgs/srv/get_chassis_wheel_positions.hpp>
#include <modi_system_msgs/srv/get_chassis_wheel_speeds.hpp>
#include <modi_system_msgs/srv/get_navigation_status.hpp>
#include <modi_system_msgs/srv/get_robot_state.hpp>
#include <modi_system_msgs/srv/get_safety_state.hpp>
#include <thread>

#include "chassis_client.hpp"

int main(int argc, char** argv) try {
  ChassisClient client(argc, argv, "modi_chassis_robot_state");

  while (client.Running()) {
    auto v = client.Call<srv::GetChassisBaseVelocity>("State/GetBaseVelocity");
    auto pose = client.Call<srv::GetChassisBasePose>("State/GetBasePose");
    auto pos =
        client.Call<srv::GetChassisWheelPositions>("State/GetWheelPositions");
    auto speed =
        client.Call<srv::GetChassisWheelSpeeds>("State/GetWheelSpeeds");
    std::cout << "速度 " << v->linear_x << ' ' << v->linear_y << ' '
              << v->angular_z;
    if (pose->valid)
      std::cout << " 位姿 " << pose->x << ' ' << pose->y << ' ' << pose->yaw;
    std::cout
        << " 导航状态 "
        << client.Call<srv::GetNavigationStatus>("State/GetNavigationStatus")
               ->value
        << " 底盘状态 "
        << client.Call<srv::GetRobotState>("Manager/GetChassisState")->state
        << " 安全状态 "
        << client.Call<srv::GetSafetyState>("Manager/GetSafetyState")->state
        << "\n轮角(rad)";
    for (double x : pos->wheel_positions) std::cout << ' ' << x;
    std::cout << " 轮速(rad/s)";
    for (double x : speed->wheel_speeds) std::cout << ' ' << x;
    std::cout << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
