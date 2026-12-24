"""启用双臂笛卡尔阻抗控制，沿 Y 轴平移并绕 Z 轴转动，退出后关闭力控。"""

import math
import time

from py_modi_sdk import ControllerType, ControlMode

from dual_arm_client import DualArmClient, PRESET, checked


def main():
    with DualArmClient("--once") as client:
        client.ready(ordered=True)
        period = client.model.get_control_period()
        if not 1e-9 <= period <= 0.1:
            raise RuntimeError("控制周期无效")
        client.move_joint(PRESET, 0.1, 0.2)
        # 反馈已经是世界系 TCP 位姿，直接作为伺服起点。
        tcp_center = client.poses()
        stiffness = [500.0] * 3 + [5.0] * 3
        damping = [2 * math.sqrt(v) for v in stiffness]
        checked(client.force.set_cartesian_fc_params([damping] * 2, [stiffness] * 2))
        if not client.active:
            return
        try:
            checked(client.force.fc_enable(ControllerType.CARTESIAN_IMPEDANCE))
            deadline = time.monotonic() + 5
            while client.active and client.state.get_control_mode() != [ControlMode.CARTESIAN_IMPEDANCE] * 2:
                if time.monotonic() >= deadline:
                    raise TimeoutError("未进入阻抗模式")
                time.sleep(0.02)
            origin = time.monotonic()
            while client.active:
                now = time.monotonic()
                t = min(now - origin, 6.5) if client.args.once else (now - origin) % 6.5
                blend = []
                for offset in (0.0, 1.75, 3.5, 5.0):
                    u = min(1.0, max(0.0, (t - offset) / 1.5))
                    blend.append(u ** 3 * (10 + u * (-15 + 6 * u)))
                target = [list(pose) for pose in tcp_center]
                for pose, sign in zip(target, (1, -1)):
                    pose[1] += sign * 0.05 * (blend[0] - blend[2])
                    pose[5] += sign * math.radians(30) * (blend[1] - blend[3])
                client.send(client.motion.servo_line, target, period)
                if client.args.once and t >= 6.5:
                    break
                time.sleep(max(0, now + period - time.monotonic()))
        finally:
            try:
                if client.pending:
                    checked(client.motion.stop_motion())
                    client.pending = False
            finally:
                checked(client.force.fc_disable())


if __name__ == "__main__":
    main()
