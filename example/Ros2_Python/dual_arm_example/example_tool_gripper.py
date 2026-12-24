"""通过 ROS 2 订阅一帧各臂夹爪状态。"""

import argparse
import math
import re

import rclpy
from modi_system_msgs.msg import ToolGripperStateArray
from rclpy.exceptions import InvalidTopicNameException
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from rclpy.validate_full_topic_name import validate_full_topic_name


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_id", help="机械臂的 system.robot_id")
    parser.add_argument("domain_id", type=int, help="DDS 域号（0～232）")
    parser.add_argument("--timeout", type=float, default=5.0, help="等待时间，单位秒")
    args = parser.parse_args()
    if not re.fullmatch(r"[a-zA-Z0-9_]{1,64}", args.robot_id):
        parser.error("设备 ID 应为 1～64 个字母、数字或下划线")
    if not 0 <= args.domain_id <= 232:
        parser.error("domain_id 必须是 0～232 的整数")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout 必须为有限正数")

    topic = f"/{args.robot_id}/Robot/Eef/ToolGripperState"
    try:
        validate_full_topic_name(topic)
    except InvalidTopicNameException as failure:
        parser.error(str(failure))

    rclpy.init(args=[], domain_id=args.domain_id)
    node = None
    try:
        node = rclpy.create_node("modi_tool_gripper_example")
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        sample = Future()
        node.create_subscription(ToolGripperStateArray, topic, sample.set_result, qos)
        rclpy.spin_until_future_complete(node, sample, timeout_sec=args.timeout)
        if not sample.done():
            node.get_logger().error(f"等待 {topic} 数据超时")
            return 1
        message = sample.result()
        count = len(message.arm_names)
        if any(len(values) != count for values in (
            message.openings, message.temperatures_c, message.statuses,
            message.fault_codes, message.error_codes,
        )):
            node.get_logger().error("夹爪反馈数组长度不一致")
            return 1

        print(f"夹爪反馈[{count} 项]")
        for i, arm in enumerate(message.arm_names):
            if message.error_codes[i] != 0:
                print(f"[{arm}] 读取失败，错误码={message.error_codes[i]}")
                continue
            print(
                f"[{arm}] 开度={message.openings[i] / 10:.1f}% "
                f"温度={message.temperatures_c[i]}℃ 状态={message.statuses[i]} "
                f"故障码=0x{message.fault_codes[i]:04X}"
            )
        return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
