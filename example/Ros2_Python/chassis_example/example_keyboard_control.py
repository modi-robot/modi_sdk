"""用键盘控制底盘，空格或 x 停车，Esc 退出。"""

import math
import sys
import time

from modi_system_msgs import srv

from chassis_client import ChassisClient


def main():
    with ChassisClient("modi_chassis_keyboard_control") as client:
        if not sys.stdin.isatty():
            raise RuntimeError("需要交互式终端")
        linear, angular = client.call(srv.GetChassisMaxBaseLinearSpeed, "Model/GetMaxBaseLinearSpeed").value, client.call(srv.GetChassisMaxBaseAngularSpeed, "Model/GetMaxBaseAngularSpeed").value
        if not all(math.isfinite(v) and v > 0 for v in (linear, angular)):
            raise RuntimeError("无效速度上限")
        client.power_on()
        turn = moving = False
        scale = 6
        last = 0.0
        print("w/s 前后 a/d 左右 q/e/z/c 斜向 m 切换模式 +/- 调速 空格或 x 停车 Esc 退出")
        while client.active:
            key = client.key()
            if key == "\x1b" or not client.active:
                break
            if key == "m":
                turn = not turn
                print("阿克曼" if turn else "平移")
            if key in ("+", "=", "-"):
                scale = max(1, min(10, scale + (-1 if key == "-" else 1)))
            if not key and time.monotonic() - last < 0.15:
                continue
            if not key or key not in "wasdqezc":
                if moving:
                    client.stop()
                moving = False
                continue
            x = int(key in "wqe") - int(key in "szc")
            y = int(key in "aqz") - int(key in "dec")
            vx = x * linear * scale / 10
            if turn:
                wz = y * angular * scale / 10
                client.call(srv.SpeedAckermann, "Motion/SpeedAckermann", vx=vx, vz=wz)
            else:
                vx /= math.hypot(x, y)
                vy = y * linear * scale / 10 / math.hypot(x, y)
                client.call(srv.SpeedTranslate, "Motion/SpeedTranslate", vx=vx, vy=vy)
            last = time.monotonic()
            moving = True


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
