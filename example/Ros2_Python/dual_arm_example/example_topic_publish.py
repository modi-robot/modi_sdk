"""按双臂顺序发布方向相反的浮动基座横滚角，--once 只运行一个五秒周期。"""

import sys
import time

from modi_system_msgs import msg, srv
from rclpy.qos import QoSProfile, ReliabilityPolicy

from dual_arm_client import DualArmClient


def main():
    with DualArmClient("modi_dual_arm_topic_publish", True) as client:
        once = client.args == ["--once"]
        if client.args and not once:
            raise ValueError("仅支持 --once")
        if len(client.call(srv.GetArmNames, "Model/GetArmNames").names) != 2:
            raise RuntimeError("此示例需要双臂模型")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        publisher = client.node.create_publisher(msg.PoseArray, "Robot/Model/SetFbasePose", qos)
        deadline = time.monotonic() + 5
        while client.running() and not publisher.get_subscription_count():
            if time.monotonic() >= deadline:
                raise TimeoutError("等待浮动基座订阅超时")
            time.sleep(0.01)
        frames = msg.PoseArray(poses=[msg.Pose(data=[0.0] * 6) for _ in range(2)])
        print("发布双臂浮动基座横滚角，幅度 ±1.57 rad，周期 5 秒")
        start = time.monotonic()
        while client.running():
            ms = int((time.monotonic() - start) * 1000)
            done = once and ms >= 5000
            phase = 0.0 if done else (ms % 5000) / 5000.0
            roll = 1.57 * (1.0 - abs(2.0 * phase - 1.0))
            frames.poses[0].data[3] = roll
            frames.poses[1].data[3] = -roll
            publisher.publish(frames)
            if done:
                break
            time.sleep(max(0.0, start + (ms + 1) / 1000.0 - time.monotonic()))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, RuntimeError, TimeoutError) as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
