"""预览或发送一组关节点到点运动目标。"""

import argparse
from math import degrees, isfinite, radians

from modi_sdk import RobotClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_id", help="System 配置中的 robot_id")
    parser.add_argument("--domain-id", type=int, default=0, help="DDS 域编号")
    parser.add_argument(
        "--target-deg", nargs="+", type=float, required=True,
        help="按模型关节顺序填写所有目标角度，单位 °",
    )
    parser.add_argument("--velocity-deg", type=float, default=10.0, help="速度，单位 °/s")
    parser.add_argument("--acceleration-deg", type=float, default=20.0, help="加速度，单位 °/s²")
    parser.add_argument("--execute", action="store_true", help="发送运动目标，默认只预览")
    args = parser.parse_args()

    if not all(isfinite(value) for value in args.target_deg):
        parser.error("目标角度必须是有限数值")
    if not all(
        isfinite(value) and value > 0
        for value in (args.velocity_deg, args.acceleration_deg)
    ):
        parser.error("速度和加速度必须是有限正数")

    config = RobotClient.Config()
    config.target_robot_id = args.robot_id
    config.domain_id = args.domain_id
    client = RobotClient(config)
    if not client.start():
        raise SystemExit("SDK 启动失败")

    try:
        robot = client.robot()
        joint_names = robot.model().get_actuator_joint_names()
        if not joint_names:
            raise SystemExit("未读取到关节列表，请确认 System、robot_id 和 DDS 域")
        if len(args.target_deg) != len(joint_names):
            raise SystemExit(
                f"需要 {len(joint_names)} 个目标角度，顺序为 {'、'.join(joint_names)}"
            )

        positions = robot.state().get_actuator_joint_positions()
        if len(positions) != len(joint_names):
            raise SystemExit("未读取到全部关节的实际位置")

        for name, actual, target in zip(joint_names, positions, args.target_deg):
            print(f"  {name:12s} {degrees(actual):8.3f}° → {target:8.3f}°")
        print(f"速度 {args.velocity_deg:g} °/s，加速度 {args.acceleration_deg:g} °/s²")
        if not args.execute:
            print("预览完成。加 --execute 才会发送运动目标。")
            return

        code = robot.motion().move_joint(
            [radians(value) for value in args.target_deg],
            radians(args.velocity_deg),
            radians(args.acceleration_deg),
            blocked=False,
        )
        if code != 0:
            raise SystemExit(f"运动请求失败，错误码 {code}")
        print("System 已受理运动请求，实际到位请查看关节反馈。")
    finally:
        client.stop()


if __name__ == "__main__":
    main()
