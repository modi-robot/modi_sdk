"""以 10 Hz 采样末端位姿，直接发送双臂位姿跟随目标。"""

import math
import random
import time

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
        while client.active:
            start = time.monotonic()
            target = [[v + random.uniform(-limit, limit) for v, limit in
                       zip(pose, [0.05] * 3 + [math.radians(15)] * 3)] for pose in center]
            if not client.active:
                break
            client.pending = True
            code = client.motion.follow_pose(target, 0.15, 0.5)
            if code in (-303003, -305002):
                print("跳过逆解或规划失败的目标", code)
            elif code:
                raise RuntimeError(f"位姿跟随失败 {code}")
            time.sleep(max(0, start + 0.1 - time.monotonic()))
            if client.args.once:
                break


if __name__ == "__main__":
    main()
