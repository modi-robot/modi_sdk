"""通过 MODI Python SDK 持续读取未裁剪原始点云，每秒打印一次各雷达摘要。"""

import argparse
import math
import re
import sys
import threading
import time


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("chassis_id", help="System 配置中的 chassis_id")
    parser.add_argument("domain_id", type=int, help="DDS 域号（0～232）")
    parser.add_argument("--timeout", type=float, default=5.0, help="等待首条点云消息的时间，单位秒")
    args = parser.parse_args()
    if not re.fullmatch(r"[a-zA-Z0-9_]{1,64}", args.chassis_id):
        parser.error("设备 ID 应为 1～64 个字母、数字或下划线")
    if not 0 <= args.domain_id <= 232:
        parser.error("domain_id 必须是 0～232 的整数")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout 必须为有限正数")

    from py_modi_sdk import RobotClient

    received = threading.Event()
    next_print = 0.0

    def on_cloud(cloud):
        nonlocal next_print
        received.set()
        now = time.monotonic()
        if now < next_print:
            return
        next_print = now + 1.0
        for frame in cloud.frames:
            print(
                f"lidar_point_cloud: frame_id={frame.frame_id} "
                f"timestamp_ns={frame.timestamp_ns} points={len(frame.points)}",
                flush=True,
            )
            # frame.points 是完整只读点集，可按索引或遍历读取点的
            # x、y、z、intensity、offset_ms；回调中避免逐点打印或耗时处理。

    config = RobotClient.Config()
    config.target_robot_id = args.chassis_id
    config.domain_id = args.domain_id
    client = RobotClient(config)
    try:
        result = client.register_lidar_point_cloud(on_cloud)
        if result != 0:
            print(f"原始点云订阅注册失败：{result}", file=sys.stderr)
            return 1
        if not client.start():
            print("SDK 启动失败", file=sys.stderr)
            return 1
        print("等待原始点云，按 Ctrl+C 退出", flush=True)
        if not received.wait(args.timeout):
            print("等待首条点云消息超时，请检查 chassis_id、DDS 域和 System", file=sys.stderr)
            return 1
        while True:
            time.sleep(0.2)
    except KeyboardInterrupt:
        return 0
    finally:
        # 在主线程停止，允许 SDK 完成正在执行的回调。
        client.stop()


if __name__ == "__main__":
    raise SystemExit(main())
