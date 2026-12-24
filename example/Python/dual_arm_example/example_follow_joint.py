"""以 10 Hz 采样末端位姿，经逆解后进行关节跟随。"""

import math
import random
import time

from py_modi_sdk import IkSolveOptions

from dual_arm_client import PRESET, DualArmClient, checked


def main():
    with DualArmClient("--once") as client:
        client.ready(ordered=True)
        lower, upper = checked(client.model.get_actuator_joint_limits())
        margin = math.radians(3)
        for joints in (client.state.get_actuator_joint_positions(), PRESET):
            if not (len(joints) == len(lower) == len(upper) == 14 and all(
                    lo + margin <= q <= hi - margin for q, lo, hi in zip(joints, lower, upper))):
                raise RuntimeError("关节数据无效或距限位不足 3°")
        client.move_joint(PRESET, 0.2, 0.5)
        center = client.poses()
        options = IkSolveOptions()
        options.max_position_error = 0.0005
        options.max_orientation_error = math.radians(0.1)
        while client.active:
            start = time.monotonic()
            target = [[v + random.uniform(-limit, limit) for v, limit in
                       zip(pose, [0.05] * 3 + [math.radians(15)] * 3)] for pose in center]
            current = client.state.get_actuator_joint_positions()
            if len(current) != 14 or not all(map(math.isfinite, current)):
                raise RuntimeError("关节反馈无效")
            code, joints, _ = client.algo.solve_ik_pos(current, target, options)
            if code == 0 and len(joints) == len(current) and all(
                    lo + margin <= q <= hi - margin for q, lo, hi in zip(joints, lower, upper)):
                client.send(client.motion.follow_joint, joints, 0.15, 0.5)
            elif code not in (0, -305002):
                raise RuntimeError(f"逆解请求失败 {code}")
            else:
                print("跳过无解或接近限位的目标")
            time.sleep(max(0, start + 0.1 - time.monotonic()))
            if client.args.once:
                break


if __name__ == "__main__":
    main()
