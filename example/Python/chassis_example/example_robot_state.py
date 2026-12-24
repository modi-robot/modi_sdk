"""读取底盘状态、速度、位姿、导航和轮组反馈。"""

import sys

from chassis_client import ChassisClient, checked


def main():
    with ChassisClient("modi_chassis_robot_state") as client:
        state = client.state
        print("底盘状态", checked(client.manager.get_chassis_state()).name,
              "安全状态", checked(client.manager.get_safety_state()).name)
        velocity = checked(state.get_base_velocity())
        print("速度", velocity.linear_x, velocity.linear_y, velocity.angular_z)
        pose = checked(client.state.get_base_pose())
        print("基座位姿", (pose.x, pose.y, pose.yaw) if pose.valid else "暂无有效基座位姿")
        print("导航状态", checked(state.get_navigation_status()).name)
        print("轮毂角度(rad)", checked(state.get_wheel_positions()))
        print("轮速(rad/s)", checked(state.get_wheel_speeds()))


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
