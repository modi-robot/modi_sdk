"""在指定或当前地图上启动定位，再导航至地图原点。"""

import sys

from modi_system_msgs import srv

from chassis_client import ChassisClient


def main():
    with ChassisClient("modi_chassis_localization_navigation", "[地图名称]") as client:
        if len(client.args) > 1 or (client.args and (not client.args[0] or client.args[0].startswith("-"))):
            raise ValueError("请提供有效的地图名称")
        name = client.args[0] if client.args else client.call(srv.GetChassisMapInfo, "Model/GetMapInfo").map_name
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
