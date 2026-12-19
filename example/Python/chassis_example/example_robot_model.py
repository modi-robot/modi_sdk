"""读取移动底盘型号、轮关节名称及数量。"""

import argparse

from modi_sdk import RobotClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("chassis_id", help="System 配置中的 chassis_id")
    parser.add_argument("--domain-id", type=int, default=0, help="DDS 域编号")
    args = parser.parse_args()

    config = RobotClient.Config()
    config.target_robot_id = args.chassis_id
    config.domain_id = args.domain_id
    client = RobotClient(config)
    if not client.start():
        raise SystemExit("SDK 启动失败")

    try:
        model = client.chassis().model()
        name = model.get_robot_name()
        if not name:
            raise SystemExit("未读取到底盘型号，请确认 System、chassis_id 和 DDS 域")
        wheel_count = model.get_wheel_count()
        if wheel_count < 0:
            raise SystemExit(f"读取轮关节数量失败，错误码 {wheel_count}")
        wheel_names = model.get_wheel_joint_names()
        if len(wheel_names) != wheel_count:
            raise SystemExit(f"返回 {len(wheel_names)} 个轮关节名，预期 {wheel_count} 个")

        print(f"底盘型号 {name}")
        print(f"轮关节（{wheel_count} 个）", "、".join(wheel_names) or "无")
    finally:
        client.stop()


if __name__ == "__main__":
    main()
