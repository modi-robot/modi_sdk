"""通过 ROS 2 订阅一帧底盘电池荷电状态。"""

import argparse
import math
import re
import time

import rclpy
from modi_system_msgs.msg import BatterySoc
from rclpy.exceptions import InvalidTopicNameException
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.validate_full_topic_name import validate_full_topic_name


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("chassis_id", help="底盘的 system.chassis_id")
    parser.add_argument("domain_id", type=int, help="DDS 域号（0～232）")
    parser.add_argument("--timeout", type=float, default=5.0, help="等待时间，单位秒")
    args = parser.parse_args()
    if not re.fullmatch(r"[a-zA-Z0-9_]{1,64}", args.chassis_id):
        parser.error("设备 ID 应为 1～64 个字母、数字或下划线")
    if not 0 <= args.domain_id <= 232:
        parser.error("domain_id 必须是 0～232 的整数")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout 必须为有限正数")

    topic = f"/{args.chassis_id}/Chassis/State/BatterySoc"
    try:
        validate_full_topic_name(topic)
    except InvalidTopicNameException as failure:
        parser.error(str(failure))

    rclpy.init(args=[], domain_id=args.domain_id)
    node = None
    try:
        node = rclpy.create_node("modi_chassis_battery_example")
        received: list[BatterySoc] = []
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        node.create_subscription(BatterySoc, topic, received.append, qos)
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and not received:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                node.get_logger().error(f"等待 {topic} 数据超时")
                return 1
            rclpy.spin_once(node, timeout_sec=remaining)
        if not received:
            return 130
        percentages = list(received[0].battery_soc)
        print(f"底盘电池荷电状态（%，按 battery.id 排列）{percentages}")
        return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
