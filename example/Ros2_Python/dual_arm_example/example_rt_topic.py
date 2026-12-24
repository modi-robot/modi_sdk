"""订阅七路反馈，默认驱动双臂首轴交替偏移。--read-only 持续只读，--once 只读一次。"""

import sys
import time

import rclpy
from modi_system_msgs import msg, srv
from rclpy.qos import QoSProfile, ReliabilityPolicy

from dual_arm_client import DualArmClient


def main():
    with DualArmClient("modi_dual_arm_rt_topic") as client:
        if any(arg not in ("--once", "--read-only") for arg in client.args):
            raise ValueError("仅支持 --once 和 --read-only")
        once = "--once" in client.args
        read_only = once or "--read-only" in client.args
        topics = {
            "State/ControlMode": msg.ControlModeArray,
            "State/JointPositions": msg.JointPositions,
            "State/JointVelocities": msg.JointVelocities,
            "State/JointTorques": msg.JointTorques,
            "State/EndEffectorPoses": msg.PoseArray,
            "State/EndEffectorWrenches": msg.WrenchArray,
            "Motion/PlannerStatus": msg.PlannerStatus,
        }
        latest = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for path, message_type in topics.items():
            client.node.create_subscription(
                message_type, "Robot/" + path,
                lambda value, name=path: latest.update({name: value}), qos)
        if not read_only:
            client.require_ready()
            seed = list(client.call(srv.GetActuatorJointPositions,
                                    "State/GetActuatorJointPositions").values)
            if len(seed) != 14:
                raise ValueError("需要 14 个关节位置")
        offset = False
        last = time.monotonic()
        while client.running():
            rclpy.spin_once(client.node, timeout_sec=0.01)
            elapsed = time.monotonic() - last
            if elapsed > 5:
                raise TimeoutError(f"未在 5 秒内收到全部七路状态，缺少 {topics.keys() - latest.keys()}")
            if elapsed < 0.5 or len(latest) != len(topics):
                continue
            last = time.monotonic()
            for path in topics:
                label = "世界系 TCP（m、rad）" if path == "State/EndEffectorPoses" else path
                print(label, latest[path], flush=True)
            planner = latest["Motion/PlannerStatus"]
            latest.clear()
            if not read_only:
                if planner.status < 0 or planner.error_code:
                    raise RuntimeError("规划异常，停止切换目标")
                if planner.status in (0, 2):
                    target = seed.copy()
                    if offset:
                        target[0] += 0.25
                        target[7] -= 0.25
                    request = srv.MoveJoint.Request(joint_positions=target,
                                                    velocity=0.01, acceleration=0.1)
                    client.call(srv.MoveJoint, "Motion/MoveJoint", request)
                    offset = not offset
            if once:
                break


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError, TimeoutError) as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
