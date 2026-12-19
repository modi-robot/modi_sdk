"""设置双臂安装位姿，再沿 Z 轴往返。运行前须确认示例位姿与实际安装相符。"""

import math
import sys
from copy import deepcopy

from modi_system_msgs import srv

from dual_arm_client import DualArmClient


def main() -> None:
    with DualArmClient("modi_dual_arm_installation_position", True) as client:
        if client.args and client.args != ["--once"]:
            raise ValueError("可选参数为 --once，指定后只执行一轮")
        client.require_ready()
        bases = client.call(srv.GetFbasePosition, "State/GetFbasePosition").result_poses
        if len(bases) != 2 or any(
            len(p.data) != 6 or not all(map(math.isfinite, p.data)) for p in bases
        ):
            raise RuntimeError("需要双臂各一组有效的 xyzRPY 安装位姿")
        for pose in bases:
            pose.data[2] = 0.5
            pose.data[3] = math.pi / 2
        installation = srv.SetInstallationPosition.Request(poses=bases)
        # 后端等待配置任务最长 30 秒，额外留出传输时间。
        client.call(srv.SetInstallationPosition, "Model/SetInstallationPosition",
                    installation, timeout_ms=35000)
        print("已将双臂安装高度设为 0.5 m、横滚角设为 90°，退出时不会恢复原值")

        while client.running():
            start = client.call(srv.GetEndEffectorPoses, "State/GetEndEffectorPoses").poses
            if len(start) != 2 or any(
                len(p.data) != 6 or not all(map(math.isfinite, p.data)) for p in start
            ):
                raise RuntimeError("需要双臂各一组有效的 xyzRPY 末端位姿")
            for dz in (-0.1, 0.0):
                if not client.running():
                    return
                targets = deepcopy(start)
                for pose in targets:
                    pose.data[2] += dz
                request = srv.MoveLine.Request(target_poses=targets, velocity=0.1, acceleration=0.1)
                client.call(srv.MoveLine, "Motion/MoveLine", request)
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
