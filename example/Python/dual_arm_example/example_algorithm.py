"""在当前关节角处计算正解、逆解和静态重力力矩。"""

from py_modi_sdk import IkSolveOptions

from dual_arm_client import DualArmClient, checked


def main():
    with DualArmClient() as client:
        q = client.state.get_actuator_joint_positions()
        if not q:
            raise RuntimeError("没有关节反馈")
        poses = checked(client.algo.fk_pos_solver(q))
        print("正解", poses)
        joints, angles = checked(client.algo.solve_ik_pos(q, poses, IkSolveOptions()))
        print("逆解", joints, "臂角", angles)
        zero = [0.0] * len(q)
        print("重力力矩(N·m)", checked(client.algo.id_solver(q, zero, zero)))


if __name__ == "__main__":
    main()
