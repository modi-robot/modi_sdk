"""默认订阅一帧关节位置，带 --full 时持续查询双臂关节、末端和规划状态。"""

import argparse
import math
import sys
import time

import rclpy
from modi_system_msgs import msg, srv
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from dual_arm_client import DualArmClient


def main() -> int:
    with DualArmClient("modi_dual_arm_state_example", False) as client:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("--full", action="store_true", help="持续查询完整状态")
        parser.add_argument("--timeout", type=float, default=5.0, help="首帧等待时间，单位秒")
        args = parser.parse_args(client.args)
        if not math.isfinite(args.timeout) or args.timeout <= 0:
            parser.error("--timeout 必须为有限正数")

        if not args.full:
            received: list[msg.JointPositions] = []
            qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            subscription = client.node.create_subscription(
                msg.JointPositions, "Robot/State/JointPositions", received.append, qos
            )
            deadline = time.monotonic() + args.timeout
            while client.running() and not received:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    client.node.get_logger().error(f"等待 {subscription.topic_name} 数据超时")
                    return 1
                rclpy.spin_once(client.node, timeout_sec=min(remaining, 0.1))
            if not received:
                return 130
            positions = list(received[0].joint_positions)
            print(f"双臂关节位置（rad，{len(positions)} 个关节）{positions}")
            return 0

        arms = client.call(srv.GetArmNames, "Model/GetArmNames").names
        while client.running():
            modes = client.call(srv.GetControlMode, "State/GetControlMode").modes
            if len(modes) != len(arms):
                raise RuntimeError("控制模式和机械臂数量不一致")
            for arm, mode in zip(arms, modes):
                print(arm, "控制模式", mode)

            positions = client.call(srv.GetActuatorJointPositions, "State/GetActuatorJointPositions")
            velocities = client.call(srv.GetActuatorJointVelocities, "State/GetActuatorJointVelocities")
            torques = client.call(srv.GetActuatorJointTorquesData, "State/GetActuatorJointTorquesData")
            print("关节位置(rad)", *positions.values)
            print("关节速度(rad/s)", *velocities.values)
            print("关节力矩(N·m)", *torques.values)

            poses = client.call(srv.GetEndEffectorPoses, "State/GetEndEffectorPoses")
            wrenches = client.call(srv.GetEndEffectorWrenchesData, "State/GetEndEffectorWrenchesData")
            for i, pose in enumerate(poses.poses):
                print(f"末端[{i}] 位姿(xyz/rpy)", *pose.data)
            for i, wrench in enumerate(wrenches.wrenches):
                print(f"末端[{i}] 力与力矩(N, N·m)", *wrench.data)
            planner = client.call(srv.GetPlannerStatus, "Motion/GetPlannerStatus")
            print("规划状态", planner.status, "\n---", flush=True)
            time.sleep(0.5)
        return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (KeyboardInterrupt, ExternalShutdownException):
        raise SystemExit(130)
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
