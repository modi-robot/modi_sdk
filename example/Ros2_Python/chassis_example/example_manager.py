"""读取域号并演示上下电，或选择软件急停、设置域号。"""

import sys

from modi_system_msgs import srv

from chassis_client import ChassisClient


def main():
    with ChassisClient("modi_chassis_manager", "[estop-on|estop-off|set-domain 新域号]") as client:
        if not client.args:
            print("域号", client.call(srv.GetRobotDomainId, "Manager/GetRobotDomainId").domain_id)
            client.power_on(motion=False)
        elif client.args in (["estop-on"], ["estop-off"]):
            trigger = client.args[0] == "estop-on"
            client.call(srv.Estop, "Manager/Estop", trigger=trigger)
        elif len(client.args) == 2 and client.args[0] == "set-domain":
            domain = int(client.args[1])
            if not 0 <= domain <= 232:
                raise ValueError("新域号应为 0～232")
            client.call(srv.SetRobotDomainId, "Manager/SetRobotDomainId", domain_id=domain)
        else:
            raise ValueError("管理参数无效")


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
