"""通过 ROS 2 订阅一帧关节紧急报文。"""

import argparse
import math

import rclpy
from modi_system_msgs.msg import JointEmcyCodeArray
from rclpy.exceptions import InvalidTopicNameException
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from rclpy.validate_full_topic_name import validate_full_topic_name


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_id", help="机械臂的 system.robot_id")
    parser.add_argument("--domain-id", type=int, help="DDS domain，默认使用 ROS_DOMAIN_ID")
    parser.add_argument("--timeout", type=float, default=5.0, help="等待时间，单位秒")
    args = parser.parse_args()
    if args.domain_id is not None and not 0 <= args.domain_id <= 232:
        parser.error("--domain-id 必须在 0～232")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout 必须为有限正数")

    topic = f"/{args.robot_id}/Robot/State/JointEmcyCode"
    try:
        validate_full_topic_name(topic)
    except InvalidTopicNameException as failure:
        parser.error(str(failure))

    rclpy.init(args=[], domain_id=args.domain_id)
    node = None
    try:
        node = rclpy.create_node("modi_joint_emcy_example")
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        sample = Future()
        node.create_subscription(JointEmcyCodeArray, topic, sample.set_result, qos)
        rclpy.spin_until_future_complete(node, sample, timeout_sec=args.timeout)
        if not sample.done():
            node.get_logger().error(f"等待 {topic} 数据超时")
            return 1
        message = sample.result()
        codes = " ".join(f"0x{code:04X}" for code in message.values)
        print(f"关节紧急报文[{len(message.values)} 项]：{codes}")
        return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
