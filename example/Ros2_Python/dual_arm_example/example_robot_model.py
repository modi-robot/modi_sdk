"""读取双臂模型的自由度、关节及末端限制、工具偏移和控制周期。可用 --tools 按末端顺序指定工具名。"""

import sys

from modi_system_msgs import srv

from dual_arm_client import DualArmClient


def main() -> int:
    with DualArmClient("modi_dual_arm_model_example", False) as client:
        if client.args and client.args[0] != "--tools":
            raise ValueError("工具名称用 --tools 指定，顺序与末端名称一致")
        all_dof = client.call(srv.GetAllJointDOF, "Model/GetAllJointDOF")
        active_dof = client.call(srv.GetActuatorJointDOF, "Model/GetActuatorJointDOF")
        all_names = client.call(srv.GetAllJointNames, "Model/GetAllJointNames").names
        names = client.call(srv.GetActuatorJointNames, "Model/GetActuatorJointNames").names
        print("全部关节自由度", all_dof.value, "关节名称", *all_names)
        print("驱动关节自由度", active_dof.value, "关节名称", *names)

        position = client.call(srv.GetActuatorJointLimits, "Model/GetActuatorJointLimits")
        velocity = client.call(
            srv.GetActuatorJointVelocityLimits, "Model/GetActuatorJointVelocityLimits"
        )
        current = client.call(
            srv.GetActuatorJointCurrentLimits, "Model/GetActuatorJointCurrentLimits"
        )
        acceleration = client.call(
            srv.GetActuatorJointAccelerationLimits, "Model/GetActuatorJointAccelerationLimits"
        )
        print("关节 下限(rad) 上限(rad) 速度(rad/s) 电流(A) 加速度(rad/s²)")
        for i, name in enumerate(names):
            print(name, position.lower_limits[i], position.upper_limits[i],
                  velocity.limits[i], current.limits[i], acceleration.limits[i])

        # 速度限制按机械臂返回，工具偏移按末端查询。
        arms = client.call(srv.GetArmNames, "Model/GetArmNames")
        speeds = client.call(
            srv.GetEndEffectorVelocityLimits, "Model/GetEndEffectorVelocityLimits"
        )
        for i, arm in enumerate(arms.names):
            print(arm, "最大平移速度(m/s)", speeds.translation_limits[i],
                  "最大旋转速度(rad/s)", speeds.rotation_limits[i])

        ends = client.call(srv.GetEndEffectorNames, "Model/GetEndEffectorNames")
        if client.args and len(client.args) != len(ends.names) + 1:
            raise ValueError("--tools 的工具数量须与末端数量一致")
        for i, name in enumerate(ends.names):
            # System 要求提供工具名。未指定时采用 Scope 默认配置。
            tool = client.args[i + 1] if client.args else name + "_tool"
            if not tool:
                raise ValueError("工具名称不能为空")
            request = srv.GetTcpOffset.Request(end_effector_name=name, tool_name=tool)
            offset = client.call(srv.GetTcpOffset, "Model/GetTcpOffset", request)
            print(name, "工具", tool, "偏移(xyz/rpy)", *offset.result_pose.data)
        print("控制周期(s)", client.call(srv.GetControlPeriod, "Model/GetControlPeriod").value)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
