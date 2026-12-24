"""双臂 SDK 示例的生命周期、状态核对与等待逻辑。"""

import argparse
import math
import re
import signal
import sys
import time

from py_modi_sdk import ControlMode, PlannerStatus, RobotClient, RobotState, SafetyState

PRESET = [math.radians(x) for x in (0, -30, 0, -90, 0, 30, 0, 0, 30, 0, 90, 0, -30, 0)]


def checked(result):
    """分离错误码和输出，保留多个输出的原始顺序。"""
    code, *values = result if isinstance(result, tuple) else (result,)
    if code:
        raise RuntimeError(f"SDK 请求失败，错误码 {code}")
    return values[0] if len(values) == 1 else values


class DualArmClient:
    """通过设备 ID 和域号建立一个 SDK 客户端。不会自动上电。"""

    def __init__(self, *flags):
        parser = argparse.ArgumentParser(description=sys.modules["__main__"].__doc__,
                                         allow_abbrev=False)
        parser.add_argument("robot_id")
        parser.add_argument("domain_id", type=int)
        for flag in flags:
            if flag == "--blend-radius":
                parser.add_argument(flag, type=float, default=0.005)
            elif flag == "--tools":
                parser.add_argument(flag, nargs=2)
            else:
                parser.add_argument(flag, action="store_true")
        self.args = parser.parse_args()
        if not re.fullmatch(r"[a-zA-Z0-9_]{1,64}", self.args.robot_id):
            parser.error("机器人 ID 无效")
        if not 0 <= self.args.domain_id <= 232:
            parser.error("DDS 域号应为 0～232")
        radius = getattr(self.args, "blend_radius", 0.0)
        if not math.isfinite(radius) or radius < 0:
            parser.error("圆角半径应为非负有限值")
        config = RobotClient.Config()
        config.target_robot_id = self.args.robot_id
        config.domain_id = self.args.domain_id
        self.client = RobotClient(config)
        self.active = True
        self.pending = False

    def __enter__(self):
        if not self.client.start():
            self.client.stop()
            raise RuntimeError("SDK 启动失败")
        robot = self.client.robot()
        self.model = robot.model()
        self.state = robot.state()
        self.manager = robot.manager()
        self.motion = robot.motion()
        self.algo = robot.algo()
        self.force = robot.force()
        self.calibration = robot.calibration()
        self.previous = {sig: signal.signal(sig, self._interrupt)
                         for sig in (signal.SIGINT, signal.SIGTERM)}
        return self

    def _interrupt(self, *_):
        self.active = False

    def __exit__(self, typ, error, traceback):
        try:
            if self.pending:
                checked(self.motion.stop_motion())
        finally:
            self.client.stop()
            for sig, handler in self.previous.items():
                signal.signal(sig, handler)
        if typ and issubclass(typ, (RuntimeError, ValueError, TimeoutError)):
            raise SystemExit(str(error))

    def ready(self, ordered=False):
        names = self.model.get_arm_names()
        if len(names) != 2 or len(self.state.get_actuator_joint_positions()) != 14:
            raise RuntimeError("需要两条七轴机械臂，请核对设备 ID 和域号")
        if ordered and names not in (["left", "right"], ["modi_dm3_l", "modi_dm3_r"],
                                     ["modi_coarm7_l", "modi_coarm7_r"]):
            raise RuntimeError("请确认左右臂顺序")
        if (checked(self.manager.get_safety_state()) != SafetyState.NORMAL
                or checked(self.manager.get_robot_state()) != RobotState.RUNNING
                or self.state.get_control_mode() != [ControlMode.POSITION_CONTROL] * 2
                or checked(self.motion.get_planner_status()) not in
                (PlannerStatus.IDLE, PlannerStatus.FINISHED)):
            raise RuntimeError("双臂须已使能、安全正常、位置控制且规划器空闲")

    def poses(self):
        """按末端顺序返回世界系 TCP 位姿，可直接用作笛卡尔运动目标。"""
        poses = self.state.get_end_effector_poses()
        if len(poses) != 2 or not all(len(p) == 6 and all(map(math.isfinite, p)) for p in poses):
            raise RuntimeError("需要两个有效的六维 TCP 位姿")
        return poses

    def send(self, method, *args):
        if not self.active:
            raise RuntimeError("已取消后续运动")
        self.pending = True
        checked(method(*args))

    def move_joint(self, target, velocity=0.2, acceleration=0.2):
        lower, upper = checked(self.model.get_actuator_joint_limits())
        if not (len(target) == len(lower) == len(upper) == 14 and
                all(math.isfinite(q) and lo <= q <= hi for q, lo, hi in zip(target, lower, upper))):
            raise ValueError("目标关节角无效或超限")
        self.send(self.motion.move_joint, target, velocity, acceleration)
        self.wait(target)

    def wait(self, target=None):
        deadline = time.monotonic() + 120
        started = False
        while self.active and time.monotonic() < deadline:
            status = checked(self.motion.get_planner_status())
            if status == PlannerStatus.ERROR:
                raise RuntimeError("规划失败")
            started |= status == PlannerStatus.PLANNING
            if status in (PlannerStatus.IDLE, PlannerStatus.FINISHED):
                if target is None:
                    reached = started
                else:
                    actual = self.state.get_actuator_joint_positions()
                    reached = len(actual) == len(target) and all(
                        abs(a - b) <= math.radians(0.1) for a, b in zip(actual, target))
                if reached:
                    self.pending = False
                    return
            time.sleep(0.02)
        raise RuntimeError("等待运动完成超时或被中断")
