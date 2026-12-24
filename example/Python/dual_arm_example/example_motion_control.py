"""双臂运动至预备位，再执行直线往返和空间圆弧。"""

import math
from copy import deepcopy

from dual_arm_client import PRESET, DualArmClient


def main():
    with DualArmClient("--once") as client:
        client.ready(ordered=True)
        while client.active:
            client.move_joint(PRESET)
            start = client.poses()
            for distance in (0.1, 0.0):
                poses = deepcopy(start)
                poses[0][1] += distance
                poses[1][1] -= distance
                client.send(client.motion.move_line, poses, 0.05, 0.1)
                client.wait()
            via1, via2 = deepcopy(start), deepcopy(start)
            for arm, sign in enumerate((-1, 1)):
                for via, up in ((via1, 1), (via2, -1)):
                    via[arm][1] += sign * 1.5 * 0.05
                    via[arm][2] += up * math.sqrt(3) * 0.05 / 2
            client.send(client.motion.move_circle, via1, via2, [math.tau, -math.tau], 0.05, 0.1)
            client.wait()
            if client.args.once:
                break


if __name__ == "__main__":
    main()
