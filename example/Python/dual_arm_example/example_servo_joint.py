"""双臂回零后，以 5 ms 为目标周期，每步 0.01° 在 ±30° 内往返。"""

import math
import time

from dual_arm_client import DualArmClient, checked


def main():
    with DualArmClient("--once") as client:
        client.ready(ordered=True)
        lower, upper = checked(client.model.get_actuator_joint_limits())
        limit = math.radians(30)
        if not (len(lower) == len(upper) == 14 and all(
                math.isfinite(lo) and math.isfinite(hi) and lo <= -limit and hi >= limit
                for lo, hi in zip(lower, upper))):
            raise RuntimeError("示例目标超出关节限位")
        client.move_joint([0.0] * 14, 0.1, 0.5)
        step, direction = 0, 1
        period = 0.005
        while client.active:
            start = time.monotonic()
            target = [math.radians(0.01 * step)] * 14
            client.send(client.motion.servo_joint, target, period)
            time.sleep(max(0, start + period - time.monotonic()))
            if client.args.once and step:
                break
            if abs(step) == 3000:
                direction = -direction
            step += direction


if __name__ == "__main__":
    main()
