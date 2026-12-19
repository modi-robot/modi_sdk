"""双臂回零后每 5 ms 发布一次 ServoJoint，全关节同步在 ±30° 之间往复。"""

import math
import sys
import time

import rclpy
from modi_system_msgs import msg, srv
from rclpy.qos import QoSProfile, ReliabilityPolicy

from dual_arm_client import DualArmClient


def main() -> int:
    with DualArmClient("modi_servo_joint", True) as client:
        once = client.args == ["--once"]
        if client.args and not once:
            raise ValueError("仅支持可选参数 --once")
        client.require_ready()
        names = client.call(srv.GetActuatorJointNames, "Model/GetActuatorJointNames").names
        limits = client.call(srv.GetActuatorJointLimits, "Model/GetActuatorJointLimits")
        if not names or not len(names) == len(limits.lower_limits) == len(limits.upper_limits):
            raise RuntimeError("关节名称或限位不完整")
        limit = math.radians(30)
        for name, low, high in zip(names, limits.lower_limits, limits.upper_limits):
            if not math.isfinite(low) or not math.isfinite(high) or low > -limit or high < limit:
                raise RuntimeError(f"{name} 不支持 ±30° 的运动范围")

        period = 0.005
        step = math.radians(0.01)
        zero = [0.0] * len(names)
        client.move_joint(zero, 0.1, 0.5, 0.1)
        command = msg.ServoJointCommand(target_joints=zero, period=period)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        publisher = client.node.create_publisher(msg.ServoJointCommand, "Robot/Motion/ServoJoint", qos)
        active = started = False
        safety_at = robot_at = planner_at = -math.inf

        # 不在 5 ms 的发布循环中同步等待服务响应。
        def on_safety(state):
            nonlocal safety_at
            if state.state != 0:
                raise RuntimeError("安全状态异常")
            safety_at = time.monotonic()

        def on_robot(state):
            nonlocal robot_at
            if state.state != 3:
                raise RuntimeError("机器人未运行")
            robot_at = time.monotonic()

        def on_planner(state):
            nonlocal planner_at, active
            if state.status == -1:
                raise RuntimeError(f"伺服规划异常，错误码={state.error_code}")
            if started and state.status == 1:
                active = True
            planner_at = time.monotonic()

        safety = client.node.create_subscription(msg.SafetyState, "Robot/Manager/SafetyState", on_safety, qos)
        robot = client.node.create_subscription(msg.RobotState, "Robot/Manager/RobotState", on_robot, qos)
        planner = client.node.create_subscription(msg.PlannerStatus, "Robot/Motion/PlannerStatus", on_planner, qos)
        steps, direction = 0, 1
        next_update = time.monotonic()
        deadline = next_update + 10.0
        print("关节伺服，每 5 ms 步进 0.01°，Ctrl+C 停止")
        try:
            while client.running():
                now = time.monotonic()
                if not active and now >= deadline:
                    raise RuntimeError("等待伺服就绪超时")
                ready = (publisher.get_subscription_count() > 0
                         and now - min(safety_at, robot_at, planner_at) <= 0.3)
                if started and not ready:
                    raise RuntimeError("伺服连接中断或反馈超时")
                if ready:
                    command.target_joints = [steps * step] * len(names)
                    publisher.publish(command)
                    started = True
                    # 先发零位，确认伺服规划开始后再步进。端点保持一周期。
                    if active:
                        if once and steps:
                            break
                        if steps == direction * 3000:
                            direction = -direction
                        else:
                            steps += direction
                next_update += period
                if time.monotonic() > next_update:
                    next_update = time.monotonic() + period
                while client.running() and time.monotonic() < next_update:
                    rclpy.spin_once(client.node, timeout_sec=max(0.0, next_update - time.monotonic()))
        finally:
            client.node.destroy_publisher(publisher)
            for subscription in (planner, robot, safety):
                client.node.destroy_subscription(subscription)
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
