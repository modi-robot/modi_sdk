"""实际驱动底盘，每种速度目标持续约 3 秒，退出时停车并下电。"""

import sys
import time

from chassis_client import ChassisClient, checked


def main():
    with ChassisClient("modi_chassis_motion_control") as client:
        client.power_on()
        checked(client.model.set_max_base_linear_speed(0.3))
        checked(client.model.set_max_base_angular_speed(0.6))
        checked(client.model.set_max_base_linear_accel(0.8))
        checked(client.model.set_max_base_angular_accel(1.2))
        vx, vy = 0.2, 0.0
        end = time.monotonic() + 3
        while client.active and time.monotonic() < end:
            checked(client.motion.set_translation_velocity(vx, vy))
            time.sleep(0.1)
        client.stop()
        vx, wz = 0.15, 0.3
        end = time.monotonic() + 3
        while client.active and time.monotonic() < end:
            checked(client.motion.set_ackermann_velocity(vx, wz))
            time.sleep(0.1)
        client.stop()
        vx, vy, wz = 0.15, 0.1, 0.2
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
