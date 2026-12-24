"""默认向机器人发送关节运动目标。使用 --preview 只查看目标和当前角度。"""

import argparse
import re
from math import degrees, isfinite, radians

from py_modi_sdk import RobotClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_id", help="System 配置中的 robot_id")
    parser.add_argument("domain_id", type=int, help="DDS 域号（0～232）")
    parser.add_argument(
        "--target-deg", nargs="+", type=float,
        help="按模型关节顺序填写所有目标角度，单位 °，默认使用当前实测关节位置",
    )
    parser.add_argument("--velocity-deg", type=float, default=10.0, help="速度，单位 °/s")
    parser.add_argument("--acceleration-deg", type=float, default=20.0, help="加速度，单位 °/s²")
    parser.add_argument("--preview", action="store_true", help="只预览，不发送运动目标")
    args = parser.parse_args()
    if not re.fullmatch(r"[a-zA-Z0-9_]{1,64}", args.robot_id):
        parser.error("设备 ID 应为 1～64 个字母、数字或下划线")
    if not 0 <= args.domain_id <= 232:
        parser.error("domain_id 必须是 0～232 的整数")

    if args.target_deg is not None and not all(map(isfinite, args.target_deg)):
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
        if args.target_deg is not None and len(args.target_deg) != len(joint_names):
            raise SystemExit(
                f"需要 {len(joint_names)} 个目标角度，顺序为 {'、'.join(joint_names)}"
            )

        positions = robot.state().get_actuator_joint_positions()
        if len(positions) != len(joint_names) or not all(map(isfinite, positions)):
            raise SystemExit("未读取到全部关节的实际位置")

        if args.target_deg is None:
            targets = list(positions)
            print("使用当前实测关节位置作为目标。")
        else:
            targets = [radians(value) for value in args.target_deg]
        for name, actual, target in zip(joint_names, positions, targets):
            print(f"  {name:12s} {degrees(actual):8.3f}° → {degrees(target):8.3f}°")
        print(f"速度 {args.velocity_deg:g} °/s，加速度 {args.acceleration_deg:g} °/s²")
        if args.preview:
            print("预览完成，未发送运动目标。")
            return

        code = robot.motion().move_joint(
            targets,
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
