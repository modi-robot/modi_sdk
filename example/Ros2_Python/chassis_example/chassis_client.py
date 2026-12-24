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

import rclpy
from modi_system_msgs import msg, srv
from rclpy.signals import SignalHandlerOptions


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

        fields = list(srv.GetChassisWheelCount.Response.get_fields_and_field_types())
        if fields[-2:] != ["value", "error_code"]:
            raise RuntimeError("底盘服务字段顺序不匹配，请加载发布包配套的 modi_system_msgs")
        self.clients = {}
        rclpy.init(args=[], domain_id=args.domain_id, signal_handler_options=SignalHandlerOptions.NO)
        self.stack.callback(rclpy.try_shutdown)
        try:
            self.node = rclpy.create_node(name, namespace="/" + args.chassis_id)
            self.stack.callback(self.node.destroy_node)
        except Exception:
            self.stack.close()
            raise

    def call(self, service, path, timeout=5.0, **fields):
        if path not in self.clients:
            self.clients[path] = self.node.create_client(service, "Chassis/" + path)
        client = self.clients[path]
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"{path} 不可用，请核对底盘 ID 和域号")
        request = service.Request(**fields)
        request.request_id = f"{self.node.get_name()}-{time.monotonic_ns()}"
        if not self.active and (path.startswith("Motion/Speed") or path in
                                ("Manager/PowerOn", "Motion/StartDocking", "Motion/moveHolonomicInMap")):
            raise RuntimeError("已取消控制请求")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done():
            client.remove_pending_request(future)
            raise TimeoutError(f"{path} 等待响应超时，未重发")
        result = future.result()
        if result.error_code:
            raise RuntimeError(f"{path} 错误码 {result.error_code} {result.message}")
        return result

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
        self.call(srv.ClearChassisFaults, "Manager/ClearFaults")
        if self.call(srv.GetSafetyState, "Manager/GetSafetyState").state != 0 or not self.active:
            raise RuntimeError("安全状态异常或退出中")
        self.stack.callback(self.power_off)
        self.call(srv.PowerOn, "Manager/PowerOn")
        if motion:
            self.stack.callback(self.stop)

    def power_off(self):
        self.call(srv.PowerOff, "Manager/PowerOff")

    def stop(self):
        self.call(srv.StopChassisMotion, "Motion/StopMotion", acceleration=0.5)

    def close_docking(self):
        self.call(srv.CancelDocking, "Motion/CancelDocking")
        deadline = time.monotonic() + 10
        while self.call(srv.GetDockingState, "Motion/GetDockingState").active:
            if time.monotonic() >= deadline:
                raise TimeoutError("未确认回充会话结束")
            time.sleep(0.1)

    def localize(self, name):
        if not name:
            name = self.call(srv.GetChassisMapInfo, "Model/GetMapInfo").map_name
        if not name or name.startswith("-"):
            raise ValueError("请提供控制器上的地图名称")
        self.call(srv.LoadMap, "Model/LoadMap", map_name=name, timeout=35.0)
        self.stack.callback(self.idle)
        self.call(srv.SetSlamMode, "Manager/SetSlamMode", mode="localization", timeout=35.0)

    def idle(self):
        self.call(srv.SetSlamMode, "Manager/SetSlamMode", mode="idle", timeout=35.0)

    def navigate(self, x):
        deadline = time.monotonic() + 30
        while self.active and not self.call(srv.GetChassisBasePose, "State/GetBasePose").valid:
            if time.monotonic() >= deadline:
                raise TimeoutError("等待定位超时")
            time.sleep(0.1)
        if not self.active:
            return
        self.stack.callback(self.stop)
        target = msg.BasePose(x=x, valid=True)
        self.call(srv.MoveHolonomicInMap, "Motion/moveHolonomicInMap", target_poses=[target])
        deadline = time.monotonic() + 120
        while self.active and time.monotonic() < deadline:
            pose = self.call(srv.GetChassisBasePose, "State/GetBasePose")
            status = self.call(srv.GetNavigationStatus, "State/GetNavigationStatus").value
            if not pose.valid or status not in (0, 1, 2):
                raise RuntimeError("定位或导航异常")
            if (status in (0, 2) and math.hypot(pose.x - x, pose.y) < 0.08
                    and abs(math.remainder(pose.yaw, math.tau)) < 0.08):
                print("到达目标")
                return
            time.sleep(0.1)
        raise RuntimeError("导航超时或中断")
