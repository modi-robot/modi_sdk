"""发布反向横滚的双臂基座位姿。--once 发布一个 5 秒周期。"""

import time

from dual_arm_client import DualArmClient, checked


def main():
    session = DualArmClient("--once")
    start = time.monotonic()

    def poses():
        t = ((time.monotonic() - start) % 5) / 5
        roll = 1.57 * (1 - abs(2 * t - 1))
        return [[0.0, 0.0, 0.0, sign * roll, 0.0, 0.0] for sign in (1, -1)]

    checked(session.client.register_fbase_pose_publisher(poses))
    with session:
        while session.active and (not session.args.once or time.monotonic() - start < 5):
            time.sleep(0.02)


if __name__ == "__main__":
    main()
