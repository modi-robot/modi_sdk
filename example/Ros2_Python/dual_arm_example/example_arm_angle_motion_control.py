"""固定两个末端，令左右臂的臂角以各自的实测值为中心反向往返 30°。"""

import math
import sys

from modi_system_msgs import srv

from dual_arm_client import DualArmClient


def main() -> None:
    with DualArmClient("modi_dual_arm_angle_motion", True) as client:
        if client.args and client.args != ["--once"]:
            raise ValueError("可选参数为 --once，指定后只执行一轮")
        client.require_ready()
        preset = [math.radians(x) for x in (0, -30, 0, -90, 0, 30, 0, 0, 30, 0, 90, 0, -30, 0)]
        # 先验证双臂臂角接口可用，再移动到起点并记录中心臂角。
        for step in range(2):
            center = client.call(srv.GetCurrentArmAngles, "State/GetCurrentArmAngles").arm_angles
            if len(center) != 2 or not all(map(math.isfinite, center)):
                raise RuntimeError("未读到两个有效臂角，请确认 System 支持双臂臂角控制")
            if step == 0:
                client.move_joint(preset, 0.15, 0.2)
        poses = client.call(srv.GetEndEffectorPoses, "State/GetEndEffectorPoses").poses
        if len(poses) != 2 or any(
            len(p.data) != 6 or not all(map(math.isfinite, p.data)) for p in poses
        ):
            raise RuntimeError("需要双臂各一组有效的 xyzRPY 末端位姿")
        request = srv.MoveLine.Request(
            target_poses=poses, velocity=0.02, acceleration=0.05, has_arm_angles=True,
            arm_angle_directions=[0, 0],  # 两臂均沿最短路径改变臂角。
            arm_angle_velocities=[0.2, 0.2], arm_angle_accelerations=[0.4, 0.4],
        )
        while client.running():
            for offset in (math.pi / 6, -math.pi / 6):
                if not client.running():
                    return
                request.arm_angles = [center[0] + offset, center[1] - offset]
                print("保持末端不动，目标臂角（rad）", list(request.arm_angles))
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
