"""固定末端位姿，左右臂角相对各自中心反向运动 30°。"""

import math

from py_modi_sdk import ArmAngleDirection, ArmAngleOptions

from dual_arm_client import PRESET, DualArmClient


def main():
    with DualArmClient("--once") as client:
        client.ready(ordered=True)
        for step in range(2):
            center = client.state.get_current_arm_angles()
            if len(center) != 2 or not all(map(math.isfinite, center)):
                raise RuntimeError("当前控制器未提供两条臂的有效臂角")
            if step == 0:
                client.move_joint(PRESET, 0.15, 0.2)
        poses = client.poses()
        options = ArmAngleOptions()
        options.arm_angle_directions = [ArmAngleDirection.SHORTEST] * 2
        options.arm_angle_velocities = [0.2] * 2
        options.arm_angle_accelerations = [0.4] * 2
        while client.active:
            for offset in (math.pi / 6, -math.pi / 6):
                options.arm_angles = [center[0] + offset, center[1] - offset]
                client.send(client.motion.move_line, poses, 0.02, 0.05, options)
                client.wait()
            if client.args.once:
                break


if __name__ == "__main__":
    main()
