"""双臂示例共用的原生 ROS 2 节点、同步服务调用和运动退出处理。"""

import argparse
import math
import signal
import sys
import time

import rclpy
from modi_system_msgs import srv
from rclpy.signals import SignalHandlerOptions


class DualArmClient:
    """由示例主线程驱动节点，调用服务时同时分发话题回调。"""

    def __init__(self, name: str, require_execution: bool):
        parser = argparse.ArgumentParser(description=sys.modules["__main__"].__doc__,
                                         allow_abbrev=False)
        parser.add_argument("robot_id", help="机器人的 system.robot_id")
        parser.add_argument("--domain-id", type=int, help="默认沿用 ROS_DOMAIN_ID")
        parser.add_argument("--execute", action="store_true", help="允许示例控制设备")
        options, self.args = parser.parse_known_args()
        if "/" in options.robot_id or not options.robot_id:
            parser.error("请传入机器人编号，不要包含斜杠")
        if options.domain_id is not None and not 0 <= options.domain_id <= 232:
            parser.error("--domain-id 必须为 0～232")
        if require_execution and not options.execute:
            parser.error("此示例会控制设备，请确认现场安全后显式传入 --execute")
        self.execute = options.execute
        self._interrupted = False
        self._motion_pending = False
        self._clients = {}
        rclpy.init(args=[], domain_id=options.domain_id,
                   signal_handler_options=SignalHandlerOptions.NO)
        try:
            self.node = rclpy.create_node(name, namespace="/" + options.robot_id)
        except Exception:
            rclpy.try_shutdown()
            raise

    def __enter__(self):
        # 保留通信上下文，收到信号后仍能请求停机、取消辨识和退出力控。
        self._previous = {sig: signal.signal(sig, self._interrupt)
                          for sig in (signal.SIGINT, signal.SIGTERM)}
        return self

    def _interrupt(self, *_):
        self._interrupted = True

    def __exit__(self, *_):
        try:
            if self._motion_pending and rclpy.ok():
                self.stop()
        except Exception as exc:
            print(f"未确认停止，请检查设备 {exc}", file=sys.stderr)
            raise
        finally:
            self.node.destroy_node()
            rclpy.try_shutdown()
            for sig, handler in self._previous.items():
                signal.signal(sig, handler)

    def running(self):
        return not self._interrupted and rclpy.ok()

    def call(self, service, path, req=None, timeout_ms=5000, check_error=True):
        """每个服务复用一个客户端，每次只发一次，超时不重发控制指令。"""
        if not hasattr(srv.GetFbasePosition.Response, "result_poses"):
            raise RuntimeError("请先重新编译并加载配套的 modi_system_msgs，旧服务定义与 System 不匹配")
        if path not in self._clients:
            self._clients[path] = self.node.create_client(service, "Robot/" + path)
        client = self._clients[path]
        timeout = timeout_ms / 1000.0
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"{path} 服务不可用，请检查机器人编号和 DDS 域")
        if req is None:
            req = service.Request()
        req.request_id = f"{self.node.get_name()}-{time.monotonic_ns()}"
        motion = path.startswith(("Motion/Move", "Motion/Follow"))
        writes = (motion or path.startswith(("Model/Set", "Force/Set"))
                  or path in ("Force/FcEnable", "Calibration/StartFrictionIdentification"))
        if writes and (not self.running() or not self.execute):
            raise RuntimeError(f"已取消控制请求 {path}")
        previous = self._motion_pending
        if motion:
            self._motion_pending = True
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError(f"{path} 等待响应超时或被中断，未重发")
        result = future.result()
        if result.error_code:
            if motion:
                self._motion_pending = previous
            if check_error:
                raise RuntimeError(f"{path} 错误码 {result.error_code} {result.message}")
        return result

    def require_ready(self):
        arms = self.call(srv.GetArmNames, "Model/GetArmNames").names
        positions = self.call(srv.GetActuatorJointPositions, "State/GetActuatorJointPositions")
        if len(arms) != 2 or len(positions.values) != 14:
            raise RuntimeError("需要两条七轴机械臂")
        if (self.call(srv.GetSafetyState, "Manager/GetSafetyState").state != 0
                or self.call(srv.GetRobotState, "Manager/GetRobotState").state != 3
                or list(self.call(srv.GetControlMode, "State/GetControlMode").modes) != [5, 5]):
            raise RuntimeError("双臂须已使能、安全正常并处于位置控制模式")
        if self.call(srv.GetPlannerStatus, "Motion/GetPlannerStatus").status not in (0, 2):
            raise RuntimeError("规划器忙或存在错误")

    def move_joint(self, q, velocity, acceleration, tolerance_deg=0.5):
        if len(q) != 14 or not all(map(math.isfinite, q)):
            raise ValueError("双臂目标须为 14 个有限关节角")
        req = srv.MoveJoint.Request(joint_positions=list(q), velocity=velocity,
                                    acceleration=acceleration)
        self.call(srv.MoveJoint, "Motion/MoveJoint", req)
        tolerance = math.radians(tolerance_deg)
        deadline = time.monotonic() + 120.0
        while self.running() and time.monotonic() < deadline:
            status = self.call(srv.GetPlannerStatus, "Motion/GetPlannerStatus").status
            if status < 0:
                raise RuntimeError("关节规划失败")
            if status in (0, 2):
                actual = self.call(srv.GetActuatorJointPositions,
                                   "State/GetActuatorJointPositions").values
                if len(actual) == len(q) and all(abs(a-b) <= tolerance for a, b in zip(q, actual)):
                    self._motion_pending = False
                    return
            time.sleep(0.02)
        raise RuntimeError("等待关节到位超时或被中断")

    def wait_idle(self):
        start_deadline = time.monotonic() + 10.0
        deadline = time.monotonic() + 120.0
        planning = False
        while self.running() and time.monotonic() < deadline:
            status = self.call(srv.GetPlannerStatus, "Motion/GetPlannerStatus").status
            if status < 0:
                raise RuntimeError("运动规划失败")
            planning |= status == 1
            # 首次查询可能仍是上一段的完成状态，短轨迹则可能在两次采样间完成。
            if not planning and time.monotonic() >= start_deadline and status != 2:
                raise RuntimeError("等待运动开始超时")
            if status == 2 and (planning or time.monotonic() >= start_deadline):
                self._motion_pending = False
                return
            time.sleep(0.01)
        raise RuntimeError("等待运动结束超时或被中断")

    def stop(self):
        self._motion_pending = False
        self.call(srv.StopMotion, "Motion/StopMotion", srv.StopMotion.Request(acceleration=8.0))
