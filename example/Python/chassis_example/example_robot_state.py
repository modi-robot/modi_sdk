"""读取移动底盘运行状态、位姿、轮毂角度和轮速。"""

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
        chassis = client.chassis()
        manager = chassis.manager()
        code, chassis_state = manager.get_chassis_state()
        if code != 0:
            raise SystemExit(f"读取底盘状态失败，错误码 {code}，请确认 System、chassis_id 和 DDS 域")
        code, safety_state = manager.get_safety_state()
        if code != 0:
            raise SystemExit(f"读取安全状态失败，错误码 {code}")

        state = chassis.state()
        pose = state.get_base_pose()
        positions = state.get_wheel_positions()
        speeds = state.get_wheel_speeds()
        print(f"底盘状态 {chassis_state.name}，安全状态 {safety_state.name}")
        if pose.valid:
            print(f"基座位姿 x={pose.x:.3f} m，y={pose.y:.3f} m，偏航={pose.yaw:.3f} rad")
        else:
            print("暂无有效基座位姿")
        print("轮毂角度（rad）", positions or "无有效数据")
        print("轮毂速度（rad/s）", speeds or "无有效数据")
    finally:
        client.stop()


if __name__ == "__main__":
    main()
