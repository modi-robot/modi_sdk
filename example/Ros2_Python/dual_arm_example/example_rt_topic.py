"""订阅七路反馈，--once 打印一次，--execute 允许双臂首轴交替偏移。"""

import sys
import time

import rclpy
from modi_system_msgs import msg, srv
from rclpy.qos import QoSProfile, ReliabilityPolicy

from dual_arm_client import DualArmClient


def main():
    with DualArmClient("modi_dual_arm_rt_topic", False) as client:
        once = client.args == ["--once"]
        if client.args and not once:
            raise ValueError("仅支持 --once 和 --execute")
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
        if client.execute:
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
                print(path, latest[path], flush=True)
            planner = latest["Motion/PlannerStatus"]
            latest.clear()
            if client.execute:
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
