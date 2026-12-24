"""控制自动回充，退出前请求结束本次会话。"""

import sys

from modi_system_msgs import srv

from chassis_client import ChassisClient


def main():
    with ChassisClient("modi_chassis_docking_session") as client:
        print("s 回充 x 取消 p 查看状态 q 退出")
        pending = False
        try:
            while client.active:
                key = client.key()
                if key in ("q", "\x1b") or not client.active:
                    break
                if key == "s":
                    pending = True
                    client.call(srv.StartDocking, "Motion/StartDocking")
                if key == "x":
                    client.call(srv.CancelDocking, "Motion/CancelDocking")
                if key == "p":
                    state = client.call(srv.GetDockingState, "Motion/GetDockingState")
                    print(state.state, "active", state.active, "task_error_code", state.task_error_code)
                    pending = pending and state.active
        finally:
            if pending:
                client.close_docking()


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
