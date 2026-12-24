"""实际驱动底盘，每种速度目标持续约 3 秒，退出时停车并下电。"""

import sys
import time

from chassis_client import ChassisClient, checked


def main():
    with ChassisClient("modi_chassis_speed_holonomic") as client:
        client.power_on()
        vx, vy, wz = 0.1, 0.1, 0.15
        end = time.monotonic() + 3
        while client.active and time.monotonic() < end:
            checked(client.motion.set_holonomic_velocity(vx, vy, wz))
            time.sleep(0.1)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
