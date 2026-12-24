"""查询型号、轮关节、周期和运动上限。"""

import sys

from modi_system_msgs import srv

from chassis_client import ChassisClient


def main():
    with ChassisClient("modi_chassis_robot_model") as client:
        print("底盘型号", client.call(srv.GetRobotName, "Model/GetRobotName").name)
        print("轮数", client.call(srv.GetChassisWheelCount, "Model/GetWheelCount").value)
        print("轮关节", client.call(srv.GetChassisWheelJointNames, "Model/GetWheelJointNames").names)
        print("转向关节", client.call(srv.GetChassisSteeringJointNames, "Model/GetSteeringJointNames").names)
        print("轮半径(m)", client.call(srv.GetChassisWheelRadius, "Model/GetWheelRadius").value)
        print("控制周期(s)", client.call(srv.GetChassisControlPeriod, "Model/GetControlPeriod").value)
        print("线速度与角速度上限", client.call(srv.GetChassisMaxBaseLinearSpeed, "Model/GetMaxBaseLinearSpeed").value, client.call(srv.GetChassisMaxBaseAngularSpeed, "Model/GetMaxBaseAngularSpeed").value)
        print("线加速度上限", client.call(srv.GetChassisMaxBaseLinearAccel, "Model/GetMaxBaseLinearAccel").value)
        print("角加速度上限", client.call(srv.GetChassisMaxBaseAngularAccel, "Model/GetMaxBaseAngularAccel").value)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
