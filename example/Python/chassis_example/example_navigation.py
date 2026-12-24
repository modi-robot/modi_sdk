"""在当前定位有效时导航至地图坐标 (0.5, 0, 0)。"""

import sys

from chassis_client import ChassisClient


def main():
    with ChassisClient("modi_chassis_navigation") as client:
        client.power_on(motion=False)
        client.navigate(0.5)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
