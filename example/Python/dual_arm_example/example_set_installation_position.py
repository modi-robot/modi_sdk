"""修改双臂安装高度和横滚角，再沿 Z 轴往返。安装参数不会自动恢复。"""

import math
from copy import deepcopy

from dual_arm_client import DualArmClient, checked


def main():
    with DualArmClient("--once") as client:
        client.ready(ordered=True)
        bases = client.state.get_fbase_position()
        if len(bases) != 2 or not all(len(p) == 6 and all(map(math.isfinite, p)) for p in bases):
            raise RuntimeError("安装位姿无效")
        for pose in bases:
            pose[2:4] = [0.5, math.pi / 2]
        if not client.active:
            return
        checked(client.model.set_installation_position(bases))
        while client.active:
            start = client.poses()
            for dz in (-0.1, 0.0):
                poses = deepcopy(start)
                for pose in poses:
                    pose[2] += dz
                client.send(client.motion.move_line, poses, 0.1, 0.1)
                client.wait()
            if client.args.once:
                break


if __name__ == "__main__":
    main()
