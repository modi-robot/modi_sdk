"""实际驱动底盘，每种速度目标持续约 3 秒，退出时停车并下电。"""

import sys
import time

from modi_system_msgs import srv

from chassis_client import ChassisClient


def main():
    with ChassisClient("modi_chassis_speed_translate") as client:
        client.power_on()
        client.call(srv.SetChassisMaxBaseLinearSpeed, "Model/SetMaxBaseLinearSpeed", value=0.2)
        vx, vy = 0.2, 0.0
        end = time.monotonic() + 3
        while client.active and time.monotonic() < end:
            client.call(srv.SpeedTranslate, "Motion/SpeedTranslate", vx=vx, vy=vy)
            time.sleep(0.1)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
