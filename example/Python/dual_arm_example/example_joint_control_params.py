"""读取指定关节的控制环参数。"""

import argparse
import re

from py_modi_sdk import RobotClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_id", help="System 配置中的 robot_id")
    parser.add_argument("domain_id", type=int, help="DDS 域号（0～232）")
    parser.add_argument("joint_name", nargs="?", help="目标关节名称，默认读取第一个执行关节")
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
        joint_name = args.joint_name
        if joint_name is None:
            names = robot.model().get_actuator_joint_names()
            if not names:
                raise SystemExit("未读取到关节列表，请确认机器人 ID 和域号")
            joint_name = names[0]
        code, params = robot.manager().get_joint_control_params(joint_name)
        if code != 0:
            raise SystemExit(f"读取 {joint_name} 控制参数失败，错误码 {code}")

        print(f"{joint_name} 控制参数（协议原始值）")
        for param in sorted(params, key=int):
            print(f"  {param.name:36s} {params[param]}")
    finally:
        client.stop()


if __name__ == "__main__":
    main()
