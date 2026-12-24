"""读取底盘状态、速度、位姿、导航和轮组反馈。"""

import sys
import time

from modi_system_msgs import srv

from chassis_client import ChassisClient


def main():
    with ChassisClient("modi_chassis_robot_state") as client:
        while client.active:
            print("底盘状态", client.call(srv.GetRobotState, "Manager/GetChassisState").state, "安全状态", client.call(srv.GetSafetyState, "Manager/GetSafetyState").state)
            v = client.call(srv.GetChassisBaseVelocity, "State/GetBaseVelocity")
            print("速度", v.linear_x, v.linear_y, v.angular_z)
            pose = client.call(srv.GetChassisBasePose, "State/GetBasePose")
            print("位姿", (pose.x, pose.y, pose.yaw) if pose.valid else "暂无有效位姿", "导航", client.call(srv.GetNavigationStatus, "State/GetNavigationStatus").value)
            print("轮毂角度", client.call(srv.GetChassisWheelPositions, "State/GetWheelPositions").wheel_positions)
            print("轮速", client.call(srv.GetChassisWheelSpeeds, "State/GetWheelSpeeds").wheel_speeds)
            time.sleep(0.5)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
