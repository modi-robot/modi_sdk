"""用原生服务让双臂到达预备姿态、沿 Y 轴镜像往返并在 YZ 平面画圆。"""

import math
import sys
from copy import deepcopy

from modi_system_msgs import srv

from dual_arm_client import DualArmClient


def main() -> None:
    with DualArmClient("modi_dual_arm_motion_control", True) as client:
        if client.args and client.args != ["--once"]:
            raise ValueError("可选参数为 --once，指定后只执行一轮")
        client.require_ready()
        preset = [math.radians(x) for x in (0, -30, 0, -90, 0, 30, 0, 0, 30, 0, 90, 0, -30, 0)]
        while client.running():
            print("双臂移动到预备姿态")
            client.move_joint(preset, 0.2, 0.2)
            for step in range(3):
                if not client.running():
                    return
                poses = client.call(srv.GetEndEffectorPoses, "State/GetEndEffectorPoses").poses
                if len(poses) != 2 or any(
                    len(p.data) != 6 or not all(map(math.isfinite, p.data)) for p in poses
                ):
                    raise RuntimeError("需要双臂各一组有效的 xyzRPY 末端位姿")
                if step < 2:
                    if step == 0:
                        start_y = [p.data[1] for p in poses]
                        poses[0].data[1] += 0.1
                        poses[1].data[1] -= 0.1
                        print("双臂沿 Y 轴镜像移动 0.1 m")
                    else:
                        for pose, y in zip(poses, start_y):
                            pose.data[1] = y
                        print("双臂返回原 Y 坐标")
                    request = srv.MoveLine.Request(target_poses=poses, velocity=0.05, acceleration=0.1)
                    client.call(srv.MoveLine, "Motion/MoveLine", request)
                else:
                    # 分别构造 120°、240° 途经点，左右臂按相反方向画圆。
                    radius = 0.05
                    via1, via2 = deepcopy(poses), deepcopy(poses)
                    for arm, dy in enumerate((-1.5 * radius, 1.5 * radius)):
                        via1[arm].data[1] += dy
                        via2[arm].data[1] += dy
                        via1[arm].data[2] += math.sqrt(3) * radius / 2
                        via2[arm].data[2] -= math.sqrt(3) * radius / 2
                    request = srv.MoveCircle.Request(
                        via_point1=via1, via_point2=via2, alpha=[math.tau, -math.tau],
                        velocity=0.05, acceleration=0.1,
                    )
                    print("双臂在 YZ 平面镜像画圆")
                    client.call(srv.MoveCircle, "Motion/MoveCircle", request)
                client.wait_idle()
            if "--once" in client.args:
                break


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
