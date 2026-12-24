"""实际驱动底盘，每种速度目标持续约 3 秒，退出时停车并下电。"""

import sys
import time

from modi_system_msgs import srv

from chassis_client import ChassisClient


def main():
    with ChassisClient("modi_chassis_motion_control") as client:
        client.power_on()
        client.call(srv.SetChassisMaxBaseLinearSpeed, "Model/SetMaxBaseLinearSpeed", value=0.3)
        client.call(srv.SetChassisMaxBaseAngularSpeed, "Model/SetMaxBaseAngularSpeed", value=0.6)
        client.call(srv.SetChassisMaxBaseLinearAccel, "Model/SetMaxBaseLinearAccel", value=0.8)
        client.call(srv.SetChassisMaxBaseAngularAccel, "Model/SetMaxBaseAngularAccel", value=1.2)
        vx, vy = 0.2, 0.0
        end = time.monotonic() + 3
        while client.active and time.monotonic() < end:
            client.call(srv.SpeedTranslate, "Motion/SpeedTranslate", vx=vx, vy=vy)
            time.sleep(0.1)
        client.stop()
        vx, wz = 0.15, 0.3
        end = time.monotonic() + 3
        while client.active and time.monotonic() < end:
            client.call(srv.SpeedAckermann, "Motion/SpeedAckermann", vx=vx, vz=wz)
            time.sleep(0.1)
        client.stop()
        vx, vy, wz = 0.15, 0.1, 0.2
        end = time.monotonic() + 3
        while client.active and time.monotonic() < end:
            client.call(srv.SpeedHolonomic, "Motion/SpeedHolonomic", vx=vx, vy=vy, wz=wz)
            time.sleep(0.1)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
