"""以当前关节位置计算双臂正解、逆解和静止时的重力力矩，不下发运动。"""

import sys

from modi_system_msgs import srv

from dual_arm_client import DualArmClient


def main() -> int:
    with DualArmClient("modi_dual_arm_algorithm_example", False) as client:
        if client.args:
            raise ValueError("算法示例无需额外参数")
        ends = client.call(srv.GetEndEffectorNames, "Model/GetEndEffectorNames")
        reference = client.call(
            srv.GetActuatorJointPositions, "State/GetActuatorJointPositions"
        ).values
        if not reference:
            raise RuntimeError("未读到关节位置")
        print("当前关节位置(rad)", *reference)

        fk = srv.FkPosSolver.Request(joint_positions=reference)
        poses = client.call(srv.FkPosSolver, "Algo/FkPosSolver", fk).result_poses
        if len(poses) != len(ends.names) or len(ends.names) < 2:
            raise RuntimeError("双臂末端数量与正解结果不符，请检查机器人模型")
        for name, pose in zip(ends.names, poses):
            print(name, "正解(xyz/rpy)", *pose.data)

        # 与 SDK 的默认逆解选项一致，不指定臂角。
        ik = srv.SolveIkPos.Request(
            ref_joint_positions=reference,
            target_poses=poses,
            has_arm_angle=False,
            max_position_error=0.001,
            max_orientation_error=0.0873,
            max_iterations=100,
        )
        joints = client.call(srv.SolveIkPos, "Algo/SolveIkPos", ik, 5000, False)
        if joints.error_code == 0:
            print("逆解关节位置(rad)", *joints.result_joint_positions)
            print("逆解臂角(rad)", *joints.psi_selected)
        else:
            print("逆解失败", joints.error_code, joints.message, file=sys.stderr)

        # 逆动力学只用当前关节位置，不依赖逆解成功。
        dynamics = srv.IdSolver.Request(
            joint_positions=reference,
            joint_velocities=[0.0] * len(reference),
            joint_accelerations=[0.0] * len(reference),
        )
        torques = client.call(srv.IdSolver, "Algo/IdSolver", dynamics)
        print("重力力矩(N·m)", *torques.result_joint_torques)
        return int(joints.error_code != 0)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
