"""读取域号并演示上下电，或选择软件急停、设置域号。"""

import sys

from chassis_client import ChassisClient, checked


def main():
    with ChassisClient("modi_chassis_manager", "[estop-on|estop-off|set-domain 新域号]") as client:
        if not client.args:
            print("域号", checked(client.manager.get_domain_id()))
            client.power_on(motion=False)
        elif client.args in (["estop-on"], ["estop-off"]):
            trigger = client.args[0] == "estop-on"
            checked(client.manager.estop(trigger))
        elif len(client.args) == 2 and client.args[0] == "set-domain":
            domain = int(client.args[1])
            if not 0 <= domain <= 232:
                raise ValueError("新域号应为 0～232")
            checked(client.manager.set_domain_id(domain))
        else:
            raise ValueError("管理参数无效")


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
