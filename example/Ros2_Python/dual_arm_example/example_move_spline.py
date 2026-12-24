"""一次提交八个双臂样条路点，每圈结束后回到预备关节构型。"""

import argparse
import math
import sys
import time

from modi_system_msgs import msg, srv

from dual_arm_client import DualArmClient

# 每行依次为左右末端相对预备姿态的 xyzRPY 偏移量（m、rad），末行回到起点。
OFFSETS = (
    (-0.06, 0, 0, 0, 0.0174532925199, -0.0174532925199, -0.06, -0, 0, 0, -0.0174532925199, 0.0174532925199),
    (-0.11, 0.03, 0.075, 0.0174532925199, 0.0523598775598, -0.0698131700798, -0.11, -0.03, 0.075, 0.0174532925199, -0.0523598775598, 0.0698131700798),
    (-0.09, 0.1, 0.055, 0.0349065850399, 0.12217304764, -0.13962634016, -0.09, -0.1, 0.055, 0.0349065850399, -0.12217304764, 0.13962634016),
    (-0.035, 0.145, -0.03, 0.0523598775598, 0.174532925199, -0.174532925199, -0.035, -0.145, -0.03, 0.0523598775598, -0.174532925199, 0.174532925199),
    (0.005, 0.105, -0.075, 0.0349065850399, 0.12217304764, -0.10471975512, 0.005, -0.105, -0.075, 0.0349065850399, -0.12217304764, 0.10471975512),
    (-0.065, 0.07, -0.02, 0, 0.0523598775598, 0, -0.065, -0.07, -0.02, 0, -0.0523598775598, -0),
    (-0.06, 0.025, 0.015, -0.0174532925199, 0.0174532925199, 0.0523598775598, -0.06, -0.025, 0.015, -0.0174532925199, -0.0174532925199, -0.0523598775598),
    (0, 0, 0, 0, 0, 0, 0, -0, 0, 0, -0, -0),
)


def main() -> None:
    with DualArmClient("modi_dual_arm_move_spline") as client:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("--once", action="store_true", help="仅执行一圈")
        args = parser.parse_args(client.args)
        names = client.call(srv.GetArmNames, "Model/GetArmNames").names
        if list(names) not in (["left", "right"], ["modi_dm3_l", "modi_dm3_r"],
                                ["modi_coarm7_l", "modi_coarm7_r"]):
            raise RuntimeError("需要确认左右臂顺序")
        client.require_ready()
        if len(client.call(srv.GetEndEffectorNames, "Model/GetEndEffectorNames").names) != 2:
            raise RuntimeError("需要两个末端")
        preset = [math.radians(x) for x in (0, -30, 0, -90, 0, 30, 0, 0, 30, 0, 90, 0, -30, 0)]
        joints = client.call(srv.GetActuatorJointPositions, "State/GetActuatorJointPositions").values
        if len(joints) != len(preset):
            raise RuntimeError("需要双臂各七个关节")
        if not all(abs(a - b) <= math.radians(0.1) for a, b in zip(joints, preset)):
            client.move_joint(preset, 0.2, 0.2, 0.1)
        poses = client.call(srv.GetEndEffectorPoses, "State/GetEndEffectorPoses").poses
        if len(poses) != 2 or any(
            len(p.data) != 6 or not all(map(math.isfinite, p.data)) for p in poses
        ):
            raise RuntimeError("需要双臂各一组有效的 xyzRPY 末端位姿")
        origin = [value for p in poses for value in p.data]
        path = srv.MoveSpline.Request(
            waypoints=[
                msg.DoubleArray(data=[value + dv for value, dv in zip(origin, offset)])
                for offset in OFFSETS
            ],
            velocity=0.1, acceleration=0.8,
        )
        lap = 0
        while client.running():
            lap += 1
            client.call(srv.MoveSpline, "Motion/MoveSpline", path)
            print(f"第 {lap} 圈已提交 {len(path.waypoints)} 个样条路点")
            # 路径起终点相同，必须看到本轮进入规划后再接受完成状态。
            started = False
            deadline = time.monotonic() + 90
            while client.running():
                if time.monotonic() >= deadline:
                    raise TimeoutError("等待本圈路点运动完成超时")
                status = client.call(srv.GetPlannerStatus, "Motion/GetPlannerStatus").status
                if status < 0:
                    raise RuntimeError("路点运动规划失败")
                started |= status == 1
                if started and status == 2:
                    break
                time.sleep(0.02)
            if not client.running():
                return
            client.move_joint(preset, 0.2, 0.2, 0.1)
            if args.once:
                break


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
