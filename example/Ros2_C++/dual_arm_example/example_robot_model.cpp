/**
 * @file example_robot_model.cpp
 * @brief 读取双臂模型的自由度、关节及末端限制、工具偏移和控制周期。
 */

#include <iostream>
#include <stdexcept>

#include "dual_arm_client.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_acceleration_limits.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_current_limits.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_dof.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_limits.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_names.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_velocity_limits.hpp"
#include "modi_system_msgs/srv/get_all_joint_dof.hpp"
#include "modi_system_msgs/srv/get_all_joint_names.hpp"
#include "modi_system_msgs/srv/get_arm_names.hpp"
#include "modi_system_msgs/srv/get_control_period.hpp"
#include "modi_system_msgs/srv/get_end_effector_names.hpp"
#include "modi_system_msgs/srv/get_end_effector_velocity_limits.hpp"
#include "modi_system_msgs/srv/get_tcp_offset.hpp"

int main(int argc, char** argv) {
  try {
    DualArmClient client(argc, argv, "modi_dual_arm_model_example", false);
    const auto& args = client.args();
    if (!args.empty() && args.front() != "--tools")
      throw std::invalid_argument(
          "工具名称用 --tools 指定，顺序与末端名称一致");

    const auto all_dof =
        client.Call<srv::GetAllJointDOF>("Model/GetAllJointDOF");
    const auto active_dof =
        client.Call<srv::GetActuatorJointDOF>("Model/GetActuatorJointDOF");
    const auto all =
        client.Call<srv::GetAllJointNames>("Model/GetAllJointNames");
    const auto active =
        client.Call<srv::GetActuatorJointNames>("Model/GetActuatorJointNames");
    std::cout << "全部关节自由度 " << all_dof->value << "，关节名称";
    for (const auto& name : all->names) std::cout << ' ' << name;
    std::cout << "\n驱动关节自由度 " << active_dof->value << "，关节名称";
    for (const auto& name : active->names) std::cout << ' ' << name;
    std::cout << '\n';

    const auto position = client.Call<srv::GetActuatorJointLimits>(
        "Model/GetActuatorJointLimits");
    const auto velocity = client.Call<srv::GetActuatorJointVelocityLimits>(
        "Model/GetActuatorJointVelocityLimits");
    const auto current = client.Call<srv::GetActuatorJointCurrentLimits>(
        "Model/GetActuatorJointCurrentLimits");
    const auto acceleration =
        client.Call<srv::GetActuatorJointAccelerationLimits>(
            "Model/GetActuatorJointAccelerationLimits");
    std::cout
        << "关节 下限(rad) 上限(rad) 速度(rad/s) 电流(A) 加速度(rad/s²)\n";
    for (std::size_t i = 0; i < active->names.size(); ++i) {
      std::cout << active->names[i] << ' ' << position->lower_limits.at(i)
                << ' ' << position->upper_limits.at(i) << ' '
                << velocity->limits.at(i) << ' ' << current->limits.at(i) << ' '
                << acceleration->limits.at(i) << '\n';
    }

    /// 速度限制按机械臂返回，工具偏移按末端查询。
    const auto arms = client.Call<srv::GetArmNames>("Model/GetArmNames");
    const auto speeds = client.Call<srv::GetEndEffectorVelocityLimits>(
        "Model/GetEndEffectorVelocityLimits");
    for (std::size_t i = 0; i < arms->names.size(); ++i) {
      std::cout << arms->names[i] << " 最大平移速度(m/s) "
                << speeds->translation_limits.at(i) << " 最大旋转速度(rad/s) "
                << speeds->rotation_limits.at(i) << '\n';
    }
    const auto ends =
        client.Call<srv::GetEndEffectorNames>("Model/GetEndEffectorNames");
    if (!args.empty() && args.size() != ends->names.size() + 1)
      throw std::invalid_argument("--tools 的工具数量须与末端数量一致");
    for (std::size_t i = 0; i < ends->names.size(); ++i) {
      srv::GetTcpOffset::Request request;
      request.end_effector_name = ends->names[i];
      /// System 要求提供工具名。未指定时采用 Scope 默认配置。
      request.tool_name = args.empty() ? ends->names[i] + "_tool" : args[i + 1];
      if (request.tool_name.empty())
        throw std::invalid_argument("工具名称不能为空");
      const auto offset =
          client.Call<srv::GetTcpOffset>("Model/GetTcpOffset", request);
      std::cout << request.end_effector_name << " 工具 " << request.tool_name
                << " 偏移(xyz/rpy)";
      for (const auto& value : offset->result_pose.data)
        std::cout << ' ' << value;
      std::cout << '\n';
    }
    const auto period =
        client.Call<srv::GetControlPeriod>("Model/GetControlPeriod");
    std::cout << "控制周期(s) " << period->value << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
