"""在主线程管理底盘连接、输入和退出时的停机请求。"""

import argparse
import math
import os
import re
import select
import signal
import sys
import termios
import time
import tty
from contextlib import ExitStack

from py_modi_sdk import ChassisBasePose, RobotClient, SlamMode


def checked(result):
    """先检查错误码，再返回输出数据。"""
    code, *values = result if isinstance(result, tuple) else (result,)
    if code:
        raise RuntimeError(f"底盘请求失败，错误码 {code}")
    if len(values) == 1:
        return values[0]
    return values


class ChassisClient:
    """每个示例创建一个客户端，按相反顺序释放本次使用的资源。"""

    def __init__(self, name, options=""):
        parser = argparse.ArgumentParser(description=sys.modules["__main__"].__doc__,
                                         epilog=options, allow_abbrev=False)
        parser.add_argument("chassis_id")
        parser.add_argument("domain_id", type=int)
        args, self.args = parser.parse_known_args()
        if self.args and not options:
            parser.error("只需要底盘 ID 和域号")
        if not re.fullmatch(r"[a-zA-Z0-9_]{1,64}", args.chassis_id):
            parser.error("底盘 ID 应为 1～64 个字母、数字或下划线")
        if not 0 <= args.domain_id <= 232:
            parser.error("DDS 域号应为 0～232")
        self.active = True
        self.stack = ExitStack()
        self._interactive = False

        config = RobotClient.Config()
        config.target_robot_id = args.chassis_id
        config.domain_id = args.domain_id
        client = RobotClient(config)
        if not client.start():
            client.stop()
            raise RuntimeError("SDK 启动失败")
        self.stack.callback(client.stop)
        chassis = client.chassis()
        self.state = chassis.state()
        self.manager = chassis.manager()
        self.model = chassis.model()
        self.motion = chassis.motion()
        self.slam = chassis.slam()

    def __enter__(self):
        for sig in (signal.SIGINT, signal.SIGTERM):
            self.stack.callback(signal.signal, sig, signal.signal(sig, self._interrupt))
        return self

    def _interrupt(self, *_):
        self.active = False

    def __exit__(self, *args):
        self.stack.close()

    def key(self):
        fd = sys.stdin.fileno()
        if not self._interactive:
            if not os.isatty(fd):
                raise RuntimeError("需要交互式终端")
            saved = termios.tcgetattr(fd)
            tty.setcbreak(fd)
            self.stack.callback(termios.tcsetattr, fd, termios.TCSANOW, saved)
            self._interactive = True
        if not select.select([fd], [], [], 0.05)[0]:
            return ""
        data = os.read(fd, 1)
        if not data:
            raise RuntimeError("终端输入已关闭")
        return data.decode("ascii", errors="ignore").lower()

    def power_on(self, motion=True):
        checked(self.manager.clear_faults())
        if checked(self.manager.get_safety_state()).value != 0 or not self.active:
            raise RuntimeError("安全状态异常或退出中")
        self.stack.callback(self.power_off)
        checked(self.manager.power_on())
        if motion:
            self.stack.callback(self.stop)

    def power_off(self):
        checked(self.manager.power_off())

    def stop(self):
        checked(self.motion.stop_motion())

    def close_docking(self):
        checked(self.manager.cancel_docking())
        deadline = time.monotonic() + 10
        while checked(self.manager.get_docking_state()).active:
            if time.monotonic() >= deadline:
                raise TimeoutError("未确认回充会话结束")
            time.sleep(0.1)

    def localize(self, name):
        if not name:
            name = checked(self.slam.get_current_map_info()).name
        if not name or name.startswith("-"):
            raise ValueError("请提供控制器上的地图名称")
        checked(self.slam.load_map(name))
        self.stack.callback(self.idle)
        checked(self.slam.set_slam_mode(SlamMode.LOCALIZATION))

    def idle(self):
        checked(self.slam.set_slam_mode(SlamMode.IDLE))

    def navigate(self, x):
        deadline = time.monotonic() + 30
        while self.active and not checked(self.state.get_base_pose()).valid:
            if time.monotonic() >= deadline:
                raise TimeoutError("等待定位超时")
            time.sleep(0.1)
        if not self.active:
            return
        self.stack.callback(self.stop)
        target = ChassisBasePose()
        target.x, target.valid = x, True
        checked(self.motion.move_holonomic_in_map(target))
        deadline = time.monotonic() + 120
        while self.active and time.monotonic() < deadline:
            pose = checked(self.state.get_base_pose())
            status = checked(self.state.get_navigation_status()).value
            if not pose.valid or status not in (0, 1, 2):
                raise RuntimeError("定位或导航异常")
            if (status in (0, 2) and math.hypot(pose.x - x, pose.y) < 0.08
                    and abs(math.remainder(pose.yaw, math.tau)) < 0.08):
                print("到达目标")
                return
            time.sleep(0.1)
        raise RuntimeError("导航超时或中断")
