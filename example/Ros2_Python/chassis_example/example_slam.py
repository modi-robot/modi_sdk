"""建图并在 Ctrl+C 时保存，或按地图名称启动定位。"""

import sys
import time

from modi_system_msgs import srv

from chassis_client import ChassisClient


def main():
    with ChassisClient("modi_chassis_slam", "[mapping|localization] [地图名称]") as client:
        mode = client.args[0] if client.args else "mapping"
        name = client.args[1] if len(client.args) > 1 else ""
        if (len(client.args) > 2 or mode not in ("mapping", "localization")
                or (len(client.args) == 2 and (not name or name.startswith("-")))):
            raise ValueError("请指定 mapping 或 localization 及可选地图名称")
        print("可用地图", client.call(srv.GetSlamMapList, "Manager/GetMapList").maps)
        if mode == "mapping":
            name = name or f"modi_map_{int(time.time())}"
            client.call(srv.SetSlamMode, "Manager/SetSlamMode", mode="mapping", timeout=35.0)
        else:
            client.localize(name)
            name = client.call(srv.GetChassisMapInfo, "Model/GetMapInfo").map_name
        print(mode, name, "按 Ctrl+C 结束")
        while client.active:
            if client.call(srv.GetSlamMode, "Manager/GetSlamMode").mode != mode:
                raise RuntimeError("当前 SLAM 模式已改变")
            time.sleep(0.5)
        if mode == "mapping":
            client.call(srv.SaveSlamMap, "Manager/SaveMapping", map_name=name, timeout=35.0)
            print("已保存地图", name)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
