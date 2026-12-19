/**
 * @file example_algorithm.cpp
 * @brief 以当前关节位置计算双臂正解、逆解和静止时的重力力矩，不下发运动。
 */

#include <iostream>
#include <stdexcept>

#include "dual_arm_client.hpp"
#include "modi_system_msgs/srv/fk_pos_solver.hpp"
#include "modi_system_msgs/srv/get_actuator_joint_positions.hpp"
#include "modi_system_msgs/srv/get_end_effector_names.hpp"
#include "modi_system_msgs/srv/id_solver.hpp"
#include "modi_system_msgs/srv/solve_ik_pos.hpp"

int main(int argc, char** argv) {
  try {
    DualArmClient client(argc, argv, "modi_dual_arm_algorithm_example", false);
    if (!client.args().empty())
      throw std::invalid_argument("算法示例无需额外参数");
    const auto ends =
        client.Call<srv::GetEndEffectorNames>("Model/GetEndEffectorNames");
    const auto positions = client.Call<srv::GetActuatorJointPositions>(
        "State/GetActuatorJointPositions");
    const auto& reference = positions->values;
    if (reference.empty()) throw std::runtime_error("未读到关节位置");
    std::cout << "当前关节位置(rad)";
    for (const auto& value : reference) std::cout << ' ' << value;
    std::cout << '\n';

    srv::FkPosSolver::Request fk;
    fk.joint_positions = reference;
    const auto poses = client.Call<srv::FkPosSolver>("Algo/FkPosSolver", fk);
    if (poses->result_poses.size() != ends->names.size() ||
        ends->names.size() < 2) {
      throw std::runtime_error("双臂末端数量与正解结果不符，请检查机器人模型");
    }
    for (std::size_t i = 0; i < ends->names.size(); ++i) {
      std::cout << ends->names[i] << " 正解(xyz/rpy)";
      for (const auto& value : poses->result_poses[i].data)
        std::cout << ' ' << value;
      std::cout << '\n';
    }

    /// 与 SDK 的默认逆解选项一致，不指定臂角。
    srv::SolveIkPos::Request ik;
    ik.ref_joint_positions = reference;
    ik.target_poses = poses->result_poses;
    ik.has_arm_angle = false;
    ik.max_position_error = 0.001;
    ik.max_orientation_error = 0.0873;
    ik.max_iterations = 100;
    const auto joints =
        client.Call<srv::SolveIkPos>("Algo/SolveIkPos", ik, 5000, false);
    if (joints->error_code == 0) {
      std::cout << "逆解关节位置(rad)";
      for (const auto& value : joints->result_joint_positions)
        std::cout << ' ' << value;
      std::cout << "\n逆解臂角(rad)";
      for (const auto& value : joints->psi_selected) std::cout << ' ' << value;
      std::cout << '\n';
    } else {
      std::cerr << "逆解失败 " << joints->error_code << ' ' << joints->message
                << '\n';
    }

    /// 逆动力学只用当前关节位置，不依赖逆解成功。
    srv::IdSolver::Request dynamics;
    dynamics.joint_positions = reference;
    dynamics.joint_velocities.assign(reference.size(), 0.0);
    dynamics.joint_accelerations.assign(reference.size(), 0.0);
    const auto torques = client.Call<srv::IdSolver>("Algo/IdSolver", dynamics);
    std::cout << "重力力矩(N·m)";
    for (const auto& value : torques->result_joint_torques)
      std::cout << ' ' << value;
    std::cout << '\n';
    return joints->error_code == 0 ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
