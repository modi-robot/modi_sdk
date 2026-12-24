"""按舱位输出电池在位、充电状态、电量及诊断信息。"""

import sys

from chassis_client import ChassisClient, checked


def main():
    with ChassisClient("modi_chassis_battery_state") as client:
        state = client.state
        print("电池在位", checked(state.has_battery()))
        print("充电状态", [v.name for v in checked(state.get_battery_charging_states())])
        print("电量(%)", checked(state.get_battery_soc()))
        print("电压(V)", checked(state.get_battery_voltages()))
        print("电流(A)", checked(state.get_battery_currents()))
        print("温度(℃)", checked(state.get_battery_temperatures()))
        print("电池故障位和警告位", checked(state.get_battery_error_bits()), checked(state.get_battery_warning_bits()))
        print("充电器故障码", checked(state.get_charger_fault_code()))


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
