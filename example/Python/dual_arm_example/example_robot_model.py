"""读取关节拓扑、执行器限位、末端与 TCP 偏移。"""

from dual_arm_client import DualArmClient, checked


def main():
    with DualArmClient("--tools") as client:
        model = client.model
        print("机型", model.get_robot_name(), "机械臂", model.get_arm_names())
        print("全部关节", model.get_all_joint_dof(), model.get_all_joint_names())
        print("驱动关节", model.get_actuator_joint_dof(), model.get_actuator_joint_names())
        print("关节上下限(rad)", checked(model.get_actuator_joint_limits()))
        print("速度上限", checked(model.get_actuator_joint_velocity_limits()))
        print("加速度上限", checked(model.get_actuator_joint_acceleration_limits()))
        print("电流上限", checked(model.get_actuator_joint_current_limits()))
        print("控制周期(s)", model.get_control_period())
        names = model.get_end_effector_names()
        tools = client.args.tools or [name + "_tool" for name in names]
        for name, tool in zip(names, tools):
            code, pose = model.get_tcp_offset(name, tool)
            print(name, tool, "TCP", pose if code == 0 else f"查询失败 {code}")


if __name__ == "__main__":
    main()
