"""读取底盘型号、轮关节名称、数量和模型参数。"""

import sys

from chassis_client import ChassisClient, checked


def main():
    with ChassisClient("modi_chassis_robot_model") as client:
        model = client.model
        print("底盘型号", checked(model.get_chassis_name()))
        print("轮数", checked(model.get_wheel_count()), "轮关节", checked(model.get_wheel_joint_names()))
        print("转向关节", checked(model.get_steering_joint_names()))
        print("轮半径(m)", checked(model.get_wheel_radius()))
        print("控制周期(s)", checked(model.get_control_period()))
        print("线速度与角速度上限", checked(client.model.get_max_base_linear_speed()), checked(client.model.get_max_base_angular_speed()))
        print("线加速度与角加速度上限", checked(model.get_max_base_linear_accel()),
              checked(model.get_max_base_angular_accel()))
        print("轮组安装位姿", checked(model.get_wheel_mount_poses()))


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
