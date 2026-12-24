"""读取指定机械臂或全部机械臂的夹爪实际开度。"""

import argparse
import re
from time import sleep

from py_modi_sdk import RobotClient

PDO_TIMEOUT = -402010


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_id", help="System 配置中的 robot_id")
    parser.add_argument("domain_id", type=int, help="DDS 域号（0～232）")
    parser.add_argument("--arm", help="机械臂名称，省略时读取所有机械臂")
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
        arm_names = [args.arm] if args.arm else robot.model().get_arm_names()
        if not arm_names:
            raise SystemExit("未读取到机械臂列表，请确认 System、robot_id 和 DDS 域")

        gripper = robot.eef()
        failed = False
        for arm_name in arm_names:
            code, opening = gripper.get_tool_gripper_opening(arm_name)
            # 首次读取可能刚登记轮询，给夹爪留一点时间返回反馈。
            for _ in range(5):
                if code != PDO_TIMEOUT:
                    break
                sleep(0.1)
                code, opening = gripper.get_tool_gripper_opening(arm_name)
            if code == 0:
                print(f"{arm_name} 实际开度 {opening / 10:.1f}%（原始值 {opening}）")
            else:
                failed = True
                print(f"{arm_name} 读取夹爪开度失败，错误码 {code}")
        if failed:
            raise SystemExit(1)
    finally:
        client.stop()


if __name__ == "__main__":
    main()
