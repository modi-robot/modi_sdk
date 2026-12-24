"""双臂定位后开启笛卡尔阻抗，通过 ServoLine 跟踪平移和旋转目标。"""

import math
import sys
import time

import rclpy
from modi_system_msgs import msg, srv
from rclpy.qos import QoSProfile, ReliabilityPolicy

from dual_arm_client import DualArmClient


def main() -> int:
    with DualArmClient("modi_impedance_pose_tracking") as client:
        once = client.args == ["--once"]
        if client.args and not once:
            raise ValueError("仅支持可选参数 --once")
        client.require_ready()
        names = client.call(srv.GetArmNames, "Model/GetArmNames").names
        period = client.call(srv.GetControlPeriod, "Model/GetControlPeriod").value
        allowed_order = (["left", "right"], ["modi_dm3_l", "modi_dm3_r"],
                         ["modi_coarm7_l", "modi_coarm7_r"])
        if not 1e-9 <= period <= 0.1 or names not in allowed_order:
            raise RuntimeError("请检查控制周期和双臂顺序，预设要求先左臂、后右臂")

        preset = [math.radians(x) for x in (0, -30, 0, -90, 0, 30, 0, 0, 30, 0, 90, 0, -30, 0)]
        current = client.call(srv.GetActuatorJointPositions, "State/GetActuatorJointPositions").values
        if len(current) != 14 or not all(map(math.isfinite, current)):
            raise RuntimeError("需要两条七轴机械臂的有效反馈")
        if any(abs(q - goal) > math.radians(0.5) for q, goal in zip(current, preset)):
            client.move_joint(preset, 0.1, 0.2)
        # 反馈已经是世界系 TCP 位姿，直接作为伺服起点。
        tcp_center = client.call(srv.GetEndEffectorPoses, "State/GetEndEffectorPoses").poses
        if len(tcp_center) != 2 or any(
            len(p.data) != 6 or not all(map(math.isfinite, p.data)) for p in tcp_center
        ):
            raise RuntimeError("需要两个有效的TCP 位姿")

        # 平移刚度单位 N/m，旋转刚度单位 Nm/rad。
        stiffness = [500.0, 500.0, 500.0, 5.0, 5.0, 5.0]
        damping = [2 * math.sqrt(v) for v in stiffness]
        params = srv.SetCartesianFcParams.Request(
            stiffnesses=[msg.DoubleArray(data=stiffness) for _ in names],
            damps=[msg.DoubleArray(data=damping) for _ in names],
        )
        if not client.running():
            return 0
        client.call(srv.SetCartesianFcParams, "Force/SetCartesianFcParams", params)
        if not client.running():
            return 0
        impedance = 2
        safety_at = robot_at = mode_at = -math.inf
        start = None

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

        def on_mode(state):
            nonlocal mode_at
            if list(state.modes) == [impedance, impedance]:
                mode_at = time.monotonic()
            elif start is not None:
                raise RuntimeError("双臂退出笛卡尔阻抗模式")
            else:
                mode_at = -math.inf

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        publisher = None
        subscriptions = []
        try:
            client.call(srv.FcEnable, "Force/FcEnable", srv.FcEnable.Request(controller_type=impedance))
            command = msg.ServoLineCommand(
                target_poses=[msg.Pose(data=list(p.data)) for p in tcp_center], period=period
            )
            publisher = client.node.create_publisher(msg.ServoLineCommand, "Robot/Motion/ServoLine", qos)
            for message, topic, callback in (
                (msg.SafetyState, "Robot/Manager/SafetyState", on_safety),
                (msg.RobotState, "Robot/Manager/RobotState", on_robot),
                (msg.ControlModeArray, "Robot/State/ControlMode", on_mode),
            ):
                subscriptions.append(client.node.create_subscription(message, topic, callback, qos))

            next_update = time.monotonic()
            deadline = next_update + 5.0
            print("等待双臂进入阻抗模式，Ctrl+C 停止")
            while client.running():
                now = time.monotonic()
                ready = (publisher.get_subscription_count() > 0
                         and now - min(safety_at, robot_at, mode_at) <= 0.3)
                if not ready and (start is not None or now >= deadline):
                    raise RuntimeError("阻抗反馈超时或伺服话题未连接")
                if ready:
                    if start is None:
                        start = now
                    elapsed = now - start
                    t = min(elapsed, 6.5) if once else elapsed % 6.5
                    # 四段平滑过渡，依次平移、转动、平移返回、姿态复原。
                    blend = []
                    for offset in (0.0, 1.75, 3.5, 5.0):
                        u = min(1.0, max(0.0, (t - offset) / 1.5))
                        blend.append(u ** 3 * (10 + u * (-15 + 6 * u)))
                    dy = 0.05 * (blend[0] - blend[2])
                    yaw = math.radians(30) * (blend[1] - blend[3])
                    for pose, origin, sign in zip(command.target_poses, tcp_center, (1, -1)):
                        pose.data[1] = origin.data[1] + sign * dy
                        pose.data[5] = origin.data[5] + sign * yaw
                    publisher.publish(command)
                    if once and elapsed >= 6.5:
                        break
                next_update += period
                if time.monotonic() > next_update:
                    next_update = time.monotonic() + period
                while client.running() and time.monotonic() < next_update:
                    rclpy.spin_once(client.node, timeout_sec=max(0.0, next_update - time.monotonic()))
        finally:
            # 先停止发布。即便启用应答超时或只有一臂成功，也请求退出力控。
            if publisher is not None:
                client.node.destroy_publisher(publisher)
            for subscription in subscriptions:
                client.node.destroy_subscription(subscription)
            client.call(srv.FcDisable, "Force/FcDisable")
            if list(client.call(srv.GetControlMode, "State/GetControlMode").modes) != [5, 5]:
                raise RuntimeError("未确认两臂恢复位置控制")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (RuntimeError, ValueError, TimeoutError) as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
