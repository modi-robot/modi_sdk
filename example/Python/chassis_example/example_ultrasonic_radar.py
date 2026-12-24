"""每 200 ms 查询八路超声波距离，单位为米。"""

import sys
import time

from chassis_client import ChassisClient, checked


def main():
    with ChassisClient("modi_chassis_ultrasonic_radar") as client:
        while client.active:
            data = checked(client.state.get_ultrasonic_radar_data())
            print([getattr(data, f"distance_{i}") for i in range(1, 9)])
            time.sleep(0.2)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
