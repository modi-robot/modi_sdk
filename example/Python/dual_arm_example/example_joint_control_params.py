"""读取指定关节的控制环参数。"""

import argparse

from modi_sdk import RobotClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_id", help="System 配置中的 robot_id")
    parser.add_argument("joint_name", help="目标关节名称，例如 L_joint1")
    parser.add_argument("--domain-id", type=int, default=0, help="DDS 域编号")
    args = parser.parse_args()

    config = RobotClient.Config()
    config.target_robot_id = args.robot_id
    config.domain_id = args.domain_id
    client = RobotClient(config)
    if not client.start():
        raise SystemExit("SDK 启动失败")

    try:
        manager = client.robot().manager()
        code, params = manager.get_joint_control_params(args.joint_name)
        if code != 0:
            raise SystemExit(f"读取 {args.joint_name} 控制参数失败，错误码 {code}")

        print(f"{args.joint_name} 控制参数（协议原始值）")
        for param in sorted(params, key=int):
            print(f"  {param.name:36s} {params[param]}")
    finally:
        client.stop()


if __name__ == "__main__":
    main()
