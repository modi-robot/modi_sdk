/** @brief 查询底盘型号、轮组、周期和运动限制。 */
#include <exception>
#include <iostream>
#include <modi_system_msgs/srv/get_chassis_control_period.hpp>
#include <modi_system_msgs/srv/get_chassis_max_base_angular_accel.hpp>
#include <modi_system_msgs/srv/get_chassis_max_base_angular_speed.hpp>
#include <modi_system_msgs/srv/get_chassis_max_base_linear_accel.hpp>
#include <modi_system_msgs/srv/get_chassis_max_base_linear_speed.hpp>
#include <modi_system_msgs/srv/get_chassis_steering_joint_names.hpp>
#include <modi_system_msgs/srv/get_chassis_wheel_count.hpp>
#include <modi_system_msgs/srv/get_chassis_wheel_joint_names.hpp>
#include <modi_system_msgs/srv/get_chassis_wheel_radius.hpp>
#include <modi_system_msgs/srv/get_robot_name.hpp>

#include "chassis_client.hpp"

int main(int argc, char** argv) try {
  ChassisClient client(argc, argv, "modi_chassis_robot_model");

  std::cout
      << "型号 " << client.Call<srv::GetRobotName>("Model/GetRobotName")->name
      << " 轮数 "
      << client.Call<srv::GetChassisWheelCount>("Model/GetWheelCount")->value
      << " 轮半径(m) "
      << client.Call<srv::GetChassisWheelRadius>("Model/GetWheelRadius")->value
      << " 控制周期(s) "
      << client.Call<srv::GetChassisControlPeriod>("Model/GetControlPeriod")
             ->value
      << '\n';
  auto wheels =
      client.Call<srv::GetChassisWheelJointNames>("Model/GetWheelJointNames");
  auto steering = client.Call<srv::GetChassisSteeringJointNames>(
      "Model/GetSteeringJointNames");
  for (const auto& name : wheels->names) std::cout << "轮关节 " << name << '\n';
  for (const auto& name : steering->names)
    std::cout << "转向关节 " << name << '\n';
  std::cout << "LinearSpeed "
            << client
                   .Call<srv::GetChassisMaxBaseLinearSpeed>(
                       "Model/GetMaxBaseLinearSpeed")
                   ->value
            << std::endl;
  std::cout << "AngularSpeed "
            << client
                   .Call<srv::GetChassisMaxBaseAngularSpeed>(
                       "Model/GetMaxBaseAngularSpeed")
                   ->value
            << std::endl;
  std::cout << "LinearAccel "
            << client
                   .Call<srv::GetChassisMaxBaseLinearAccel>(
                       "Model/GetMaxBaseLinearAccel")
                   ->value
            << std::endl;
  std::cout << "AngularAccel "
            << client
                   .Call<srv::GetChassisMaxBaseAngularAccel>(
                       "Model/GetMaxBaseAngularAccel")
                   ->value
            << std::endl;

  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
