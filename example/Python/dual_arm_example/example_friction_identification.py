"""对两臂启动摩擦辨识，仅在指定 --write 时写入参数并核对结果。"""

import math
import time

from py_modi_sdk import CalibrationTaskStatus

from dual_arm_client import DualArmClient, checked


def wait(client, arm):
    deadline = time.monotonic() + 600
    while client.active and time.monotonic() < deadline:
        state = checked(client.calibration.get_calibration_status(arm))
        if state == CalibrationTaskStatus.SUCCEEDED:
            return
        if state in (CalibrationTaskStatus.CANCELLED, CalibrationTaskStatus.FAILED):
            raise RuntimeError(f"{arm} 辨识任务已取消或失败")
        time.sleep(0.1)
    raise RuntimeError("辨识被中断或超时")


def main():
    with DualArmClient("--write") as client:
        client.ready()
        arms = client.model.get_arm_names()
        if len(arms) != 2 or not client.active:
            raise RuntimeError("需要双臂名称")
        calibration = client.calibration
        try:
            checked(calibration.start_friction_identification(arms))
            for arm in arms:
                wait(client, arm)
        except Exception:
            calibration.cancel_calibration(arms[0])
            raise
        results = {}
        for arm in arms:
            params, residuals = checked(calibration.get_friction_identification_result(arm))
            if (not params or len(params) != len(residuals) or
                    any(len(row) != 5 or not all(map(math.isfinite, row)) for row in params)
                    or not all(0 <= v <= 65.535 for v in residuals)):
                raise RuntimeError("辨识结果无效")
            print(arm, "摩擦参数", params, "残差(A)", residuals)
            results[arm] = (params, residuals)
        if client.args.write:
            for arm, (params, residuals) in results.items():
                if not client.active:
                    break
                checked(client.model.set_joint_friction_params(arm, params))
                wait(client, arm)
                checked(client.model.set_collision_residuals(arm, residuals))
                print(arm, "回读", checked(client.model.get_joint_friction_params(arm)))


if __name__ == "__main__":
    main()
