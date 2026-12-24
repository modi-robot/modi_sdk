"""订阅关节位置、速度和力矩，默认交替移动两臂首轴。--once 和 --read-only 仅读取。"""

import time
from collections import deque

from dual_arm_client import DualArmClient, checked


def main():
    session = DualArmClient("--once", "--read-only")
    latest = deque(maxlen=1)

    def receive(positions, velocities, torques):
        latest.append((time.monotonic(), positions, velocities, torques))

    checked(session.client.register_joint_state(receive))
    with session as client:
        read_only = client.args.once or client.args.read_only
        if not read_only:
            client.ready(ordered=True)
        deadline = time.monotonic() + 5
        origin = None
        offset = True
        while client.active:
            if not latest:
                if time.monotonic() > deadline:
                    raise TimeoutError("等待关节话题超时")
                time.sleep(0.01)
                continue
            stamp, q, velocities, torques = latest[-1]
            if time.monotonic() - stamp > 0.5:
                raise RuntimeError("关节反馈超时")
            print("位置", q, "速度", velocities, "力矩", torques)
            if client.args.once:
                return
            if not read_only:
                if len(q) != 14:
                    raise RuntimeError("需要 14 个关节")
                if origin is None:
                    origin = q[:]
                target = origin[:]
                if offset:
                    target[0] += 0.25
                    target[7] -= 0.25
                client.move_joint(target, 0.01, 0.1)
                offset = not offset
            time.sleep(0.5)


if __name__ == "__main__":
    main()
