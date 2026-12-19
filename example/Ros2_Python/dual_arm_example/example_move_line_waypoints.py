"""一次提交六个双臂笛卡尔路点，每圈结束后回到预备关节构型。"""

import argparse
import math
import sys
import time

from modi_system_msgs import msg, srv

from dual_arm_client import DualArmClient

# 每行依次为左右末端相对预备姿态的 xyzRPY 偏移量（m、rad），末行回到起点。
OFFSETS = (
    (0.0060, 0.0840, 0.0720, 0.0400, -0.0250, 0.0550,
     -0.0720, -0.0480, 0.0690, -0.0575, 0.0200, -0.0500),
    (-0.0600, 0.1410, 0.0150, -0.0400, 0.0325, -0.0500,
      0.0210, -0.1110, -0.0570, 0.0275, -0.0350, 0.0300),
    (0.0150, 0.0570, -0.0840, 0.0300, 0.0500, -0.0300,
     -0.0600, -0.1350, 0.0330, 0.0500, 0.0300, 0.0750),
    (-0.0810, 0.0270, 0.0630, -0.0575, -0.0350, 0.0725,
     0.0150, -0.0618, 0.0810, -0.0450, 0.0150, -0.0625),
    (-0.0510, 0.1110, -0.0630, 0.0475, -0.0450, 0.0450,
     -0.0750, -0.0270, -0.0750, 0.0250, -0.0425, -0.0500),
    (0.0,) * 12,
)


def main() -> None:
    with DualArmClient("modi_dual_arm_move_line_waypoints", True) as client:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("--once", action="store_true", help="仅执行一圈")
        parser.add_argument("--blend-radius", type=float, default=0.005, help="圆角半径，单位 m")
        args = parser.parse_args(client.args)
        if not math.isfinite(args.blend_radius) or args.blend_radius < 0:
            parser.error("圆角半径必须为有限的非负数，单位 m")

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
        path = srv.MoveLineWaypoints.Request(
            waypoints=[
                msg.DoubleArray(data=[value + dv for value, dv in zip(origin, offset)])
                for offset in OFFSETS
            ],
            velocity=0.1, acceleration=0.8, blend_radius=args.blend_radius,
        )
        lap = 0
        while client.running():
            lap += 1
            client.call(srv.MoveLineWaypoints, "Motion/MoveLineWaypoints", path)
            print(f"第 {lap} 圈已提交 {len(path.waypoints)} 个双臂路点，圆角半径 {args.blend_radius * 1000} mm")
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
