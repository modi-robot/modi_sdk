"""通过 ROS 2 持续接收原始雷达点云，每秒最多打印一次摘要。"""

import argparse
import math
import re
import time


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("chassis_id", help="底盘的 system.chassis_id")
    parser.add_argument("domain_id", type=int, help="DDS 域号（0～232）")
    parser.add_argument("--timeout", type=float, default=5.0, help="首条消息等待时间，单位秒")
    args = parser.parse_args()
    if not re.fullmatch(r"[a-zA-Z0-9_]{1,64}", args.chassis_id):
        parser.error("设备 ID 应为 1～64 个字母、数字或下划线")
    if not 0 <= args.domain_id <= 232:
        parser.error("domain_id 必须是 0～232 的整数")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout 必须为有限正数")

    # 先检查命令行，再加载 ROS 环境和自定义消息，便于单独查看帮助。
    import rclpy
    from rclpy.exceptions import InvalidTopicNameException
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.validate_full_topic_name import validate_full_topic_name

    topic = f"/{args.chassis_id}/Chassis/State/LidarPointCloud"
    try:
        validate_full_topic_name(topic)
    except InvalidTopicNameException as failure:
        parser.error(str(failure))

    from modi_system_msgs.msg import LidarPointCloud

    rclpy.init(args=[], domain_id=args.domain_id)
    node = None
    executor = None
    try:
        node = rclpy.create_node("modi_chassis_lidar_point_cloud_example")
        executor = SingleThreadedExecutor(context=node.context)
        executor.add_node(node)
        received = False
        last_print_at = None

        def on_point_cloud(message: LidarPointCloud) -> None:
            nonlocal received, last_print_at
            received = True
            now = time.monotonic()
            if last_print_at is not None and now - last_print_at < 1.0:
                return
            last_print_at = now

            parts = [f"原始雷达点云 frames={len(message.frames)}"]
            for slot, frame in enumerate(message.frames):
                summary = (
                    f"[{slot}] frame_id={frame.frame_id} "
                    f"timestamp_ns={frame.timestamp_ns} points={len(frame.points)}"
                )
                # 完整点集可直接遍历 frame.points；不复制或积累历史点云。
                if frame.points:
                    point = frame.points[0]
                    summary += (
                        f" first=(x={point.x}, y={point.y}, z={point.z}, "
                        f"intensity={point.intensity}, offset_ms={point.offset_ms})"
                    )
                parts.append(summary)
            node.get_logger().info(" | ".join(parts))

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        subscription = node.create_subscription(LidarPointCloud, topic, on_point_cloud, qos)
        node.get_logger().info(f"持续接收原始点云 {subscription.topic_name}，按 Ctrl+C 退出")
        deadline = time.monotonic() + args.timeout
        while rclpy.ok():
            if not received:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    node.get_logger().error(f"等待 {topic} 首条消息超时")
                    return 1
                executor.spin_once(timeout_sec=min(remaining, 0.1))
            else:
                executor.spin_once(timeout_sec=0.1)
        return 130
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
