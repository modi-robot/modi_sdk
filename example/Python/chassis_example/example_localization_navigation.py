"""在指定或当前地图上启动定位，再导航至地图原点。"""

import sys

from chassis_client import ChassisClient, checked


def main():
    with ChassisClient("modi_chassis_localization_navigation", "[地图名称]") as client:
        if len(client.args) > 1 or (client.args and (not client.args[0] or client.args[0].startswith("-"))):
            raise ValueError("请提供有效的地图名称")
        name = client.args[0] if client.args else checked(client.slam.get_current_map_info()).name
        if not name:
            raise ValueError("没有可用的当前地图")
        client.power_on(motion=False)
        client.localize(name)
        client.navigate(0.0)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
