"""双臂到达预设位置后，以 10 Hz 在固定中心附近采样。先使用最新关节位置求逆解，再将通过限位检查的结果发给 FollowJoint。"""

import math
import random
import sys
import time

import rclpy
from modi_system_msgs import msg, srv
from rclpy.qos import QoSProfile, ReliabilityPolicy

from dual_arm_client import DualArmClient


def main() -> int:
    with DualArmClient("modi_follow_joint", True) as client:
        once = client.args == ["--once"]
        if client.args and not once:
            raise ValueError("仅支持可选参数 --once")
        client.require_ready()
        preset = [math.radians(x) for x in (0, -30, 0, -90, 0, 30, 0, 0, 30, 0, 90, 0, -30, 0)]
        names = client.call(srv.GetActuatorJointNames, "Model/GetActuatorJointNames").names
        current = client.call(srv.GetActuatorJointPositions, "State/GetActuatorJointPositions").values
        limits = client.call(srv.GetActuatorJointLimits, "Model/GetActuatorJointLimits")
        lower, upper = limits.lower_limits, limits.upper_limits
        ends = client.call(srv.GetEndEffectorNames, "Model/GetEndEffectorNames").names
        if len(ends) != 2 or not all(len(q) == 14 for q in (names, current, lower, upper)):
            raise RuntimeError("需要两条七轴机械臂、两个末端和完整的关节限位")
        margin = math.radians(3)
        for name, position, goal, low, high in zip(names, current, preset, lower, upper):
            if (not all(math.isfinite(v) for v in (low, high, position))
                    or not low + margin <= position <= high - margin
                    or not low + margin <= goal <= high - margin):
                raise RuntimeError(f"{name} 的当前或预设位置超出安全范围")
        client.move_joint(preset, 0.2, 0.5)
        center = client.call(srv.GetEndEffectorPoses, "State/GetEndEffectorPoses").poses
        if len(center) != 2 or any(
            len(p.data) != 6 or not all(map(math.isfinite, p.data)) for p in center
        ):
            raise RuntimeError("需要两个有效的末端位姿")

        period = 0.1
        planning_failed = -303003
        reference = []
        received = 0.0

        def receive(sample):
            nonlocal reference, received
            reference = list(sample.joint_positions)
            received = time.monotonic()

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        client.node.create_subscription(msg.JointPositions, "Robot/State/JointPositions", receive, qos)
        deadline = time.monotonic() + 5.0
        while client.running() and not reference and time.monotonic() < deadline:
            rclpy.spin_once(client.node, timeout_sec=0.01)
        if not reference:
            raise RuntimeError("未收到实测关节位置")
        ik = srv.SolveIkPos.Request(
            max_position_error=0.0005, max_orientation_error=math.radians(0.1), max_iterations=100
        )
        follow = srv.FollowJoint.Request(velocity=0.15, acceleration=0.5)
        cycles = accepted = skipped = overruns = last_error = 0
        next_update = report = time.monotonic()
        print("开始 10 Hz 双臂跟随，Ctrl+C 停止")
        while client.running():
            targets = []
            for pose in center:
                data = [v + random.uniform(-0.05, 0.05) for v in pose.data[:3]]
                data.extend(v + math.radians(random.uniform(-15, 15)) for v in pose.data[3:])
                targets.append(msg.Pose(data=data))
            cycles += 1
            valid = (len(reference) == 14 and time.monotonic() - received <= period
                     and all(map(math.isfinite, reference)))
            if valid:
                ik.ref_joint_positions = reference
                ik.target_poses = targets
                solution = client.call(srv.SolveIkPos, "Algo/SolveIkPos", ik, 5000, False)
                last_error = solution.error_code
                q = solution.result_joint_positions
                valid = (last_error == 0 and len(q) == 14 and all(
                    math.isfinite(v) and low + margin <= v <= high - margin
                    for v, low, high in zip(q, lower, upper)
                ))
                if valid:
                    follow.joint_positions = q
            if not client.running():
                break
            if valid:
                response = client.call(srv.FollowJoint, "Motion/FollowJoint", follow, 5000, False)
                last_error = response.error_code
                if last_error not in (0, planning_failed):
                    raise RuntimeError(f"FollowJoint 失败，错误码={last_error}")
            if valid and last_error == 0:
                accepted += 1
            else:
                skipped += 1
            now = time.monotonic()
            elapsed = now - report
            if elapsed >= 1.0 or once:
                if client.call(srv.GetPlannerStatus, "Motion/GetPlannerStatus").status == -1:
                    raise RuntimeError("跟随规划状态异常")
                rate = "" if once else f"{cycles / elapsed:.2f} Hz，"
                print(f"{rate}接受={accepted}，跳过={skipped}，周期超时={overruns}，最近错误码={last_error}")
                if once:
                    break
                cycles = accepted = skipped = overruns = 0
                report = now
            next_update += period
            if time.monotonic() > next_update:
                overruns += 1
                next_update = time.monotonic()
            # 等待下一个周期时持续接收关节位置，不复用过期的逆解参考值。
            while client.running() and time.monotonic() < next_update:
                rclpy.spin_once(client.node, timeout_sec=max(0.0, next_update - time.monotonic()))
        client.stop()
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (RuntimeError, ValueError, TimeoutError) as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
