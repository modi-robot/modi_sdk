"""读取机械臂名称、关节实际位置、世界系 TCP 位姿和 System 状态。"""

import argparse
import re
from math import degrees

from py_modi_sdk import RobotClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_id", help="System 配置中的 robot_id")
    parser.add_argument("domain_id", type=int, help="DDS 域号（0～232）")
    args = parser.parse_args()
    if not re.fullmatch(r"[a-zA-Z0-9_]{1,64}", args.robot_id):
        parser.error("设备 ID 应为 1～64 个字母、数字或下划线")
    if not 0 <= args.domain_id <= 232:
        parser.error("domain_id 必须是 0～232 的整数")

    config = RobotClient.Config()
    config.target_robot_id = args.robot_id
    config.domain_id = args.domain_id
    client = RobotClient(config)
    if not client.start():
        raise SystemExit("SDK 启动失败")

    try:
        robot = client.robot()
        arm_names = robot.model().get_arm_names()
        if not arm_names:
            raise SystemExit("未读取到机械臂列表，请确认 System、robot_id 和 DDS 域")
        positions = robot.state().get_actuator_joint_positions()
        if not positions:
            raise SystemExit("未读取到关节实际位置")

        manager = robot.manager()
        code, robot_state = manager.get_robot_state()
        if code != 0:
            raise SystemExit(f"读取整机状态失败，错误码 {code}")
        code, safety_state = manager.get_safety_state()
        if code != 0:
            raise SystemExit(f"读取安全状态失败，错误码 {code}")

        print("机械臂", "、".join(arm_names))
        print(f"整机状态 {robot_state.name}，安全状态 {safety_state.name}")
        print(f"关节实际位置（共 {len(positions)} 个，按 SDK 关节顺序）")
        for index, position in enumerate(positions, start=1):
            print(f"  {index:2d}  {degrees(position):8.3f}°")
        poses = robot.state().get_end_effector_poses()
        if not poses:
            print("未读取到 TCP 位姿")
        for index, pose in enumerate(poses):
            print(f"世界系 TCP[{index}] xyzRPY（m、rad）", *pose)
    finally:
        client.stop()


if __name__ == "__main__":
    main()
