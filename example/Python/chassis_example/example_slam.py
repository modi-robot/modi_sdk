"""建图并在 Ctrl+C 时保存，或按地图名称启动定位。"""

import sys
import time

from py_modi_sdk import SlamMode

from chassis_client import ChassisClient, checked


def main():
    with ChassisClient("modi_chassis_slam", "[mapping|localization] [地图名称]") as client:
        mode = client.args[0] if client.args else "mapping"
        name = client.args[1] if len(client.args) > 1 else ""
        if (len(client.args) > 2 or mode not in ("mapping", "localization")
                or (len(client.args) == 2 and (not name or name.startswith("-")))):
            raise ValueError("请指定 mapping 或 localization 及可选地图名称")
        print("可用地图", checked(client.slam.get_map_list()))
        if mode == "mapping":
            name = name or f"modi_map_{int(time.time())}"
            checked(client.slam.set_slam_mode(SlamMode.MAPPING))
        else:
            client.localize(name)
            name = checked(client.slam.get_current_map_info()).name
        print(mode, name, "按 Ctrl+C 结束")
        while client.active:
            if checked(client.slam.get_slam_mode()).name.lower() != mode:
                raise RuntimeError("当前 SLAM 模式已改变")
            time.sleep(0.5)
        if mode == "mapping":
            checked(client.slam.save_mapping(name))
            print("已保存地图", name)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
