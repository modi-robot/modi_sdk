"""按电池舱配置顺序读取电池在位、充电状态和电池数据。"""

import argparse
from math import isfinite

from modi_sdk import RobotClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("chassis_id", help="System 配置中的 chassis_id")
    parser.add_argument("--domain-id", type=int, default=0, help="DDS 域编号")
    args = parser.parse_args()

    config = RobotClient.Config()
    config.target_robot_id = args.chassis_id
    config.domain_id = args.domain_id
    client = RobotClient(config)
    if not client.start():
        raise SystemExit("SDK 启动失败")

    try:
        state = client.chassis().state()
        present = state.has_battery()
        if not present:
            raise SystemExit("未读取到电池舱信息，请确认底盘连接及电池舱配置")
        print("电池在位", "、".join("在位" if value else "不在位" for value in present))
        charging = state.get_battery_charging_states()
        print("充电状态", "、".join(value.name for value in charging) or "无有效数据")

        for label, unit, values in (
            ("电量", "%", state.get_battery_soc()),
            ("电压", " V", state.get_battery_voltages()),
            ("电流", " A", state.get_battery_currents()),
            ("温度", " °C", state.get_battery_temperatures()),
        ):
            readings = [
                f"{value:.2f}{unit}" if isfinite(value) else "无有效数据"
                for value in values
            ]
            print(label, "、".join(readings) or "无有效数据")
    finally:
        client.stop()


if __name__ == "__main__":
    main()
