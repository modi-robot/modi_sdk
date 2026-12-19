"""--execute 启动双臂摩擦辨识，额外指定 --write 才逐臂写入摩擦参数和碰撞残差。"""

import math
import sys
import time

from modi_system_msgs import srv

from dual_arm_client import DualArmClient


def wait_for_calibration(client: DualArmClient, arm: str) -> None:
    """每 100 毫秒查询一次，服务错误和任务执行错误分别处理。"""
    running, succeeded = 1, 2
    query = srv.GetCalibrationStatus.Request(arm_name=arm)
    try:
        while client.running():
            state = client.call(srv.GetCalibrationStatus, "Calibration/GetCalibrationStatus", query)
            if state.status != running:
                break
            if state.operation_error_code != 0:
                raise RuntimeError(f"{arm} 运行时操作错误码 {state.operation_error_code}")
            time.sleep(0.1)
        else:
            raise KeyboardInterrupt
    except (Exception, KeyboardInterrupt):
        # 双臂共享辨识任务，取消任一臂会停止整组。写入时只取消当前臂。
        try:
            cancel = srv.CancelCalibration.Request(arm_name=arm)
            client.call(srv.CancelCalibration, "Calibration/CancelCalibration", cancel)
        except Exception as error:
            print("取消请求失败", error, file=sys.stderr)
        raise

    if state.status != succeeded or state.operation_error_code != 0:
        raise RuntimeError(
            f"{arm} 任务未成功，状态 {state.status}，操作错误码 {state.operation_error_code}"
        )


def main() -> int:
    with DualArmClient("modi_dual_arm_friction_example", True) as client:
        write = client.args == ["--write"]
        if client.args and not write:
            raise ValueError("辨识只支持附加 --write 写回结果")
        client.require_ready()
        arms = client.call(srv.GetArmNames, "Model/GetArmNames").names
        if len(arms) != 2 or not all(arms) or arms[0] == arms[1]:
            raise RuntimeError("需要两个不同的机械臂名称")

        if not client.running():
            raise KeyboardInterrupt
        start = srv.StartFrictionIdentification.Request(arm_names=arms)
        client.call(srv.StartFrictionIdentification, "Calibration/StartFrictionIdentification", start)
        for arm in arms:
            wait_for_calibration(client, arm)
        # 两侧的辨识结果都通过校验后才允许写入。
        results = {}
        for arm in arms:
            request = srv.GetFrictionIdentificationResult.Request(arm_name=arm)
            result = client.call(
                srv.GetFrictionIdentificationResult,
                "Calibration/GetFrictionIdentificationResult",
                request,
            )
            params, residuals = result.identified_params, result.residuals_a
            if not params or len(params) != len(residuals):
                raise RuntimeError(f"{arm} 辨识结果数量异常")
            print(arm, "[Fs, Fc, vs, p, B] 残差(A)")
            for row, residual in zip(params, residuals):
                if len(row.data) != 5 or not all(map(math.isfinite, row.data)):
                    raise RuntimeError(f"{arm} 摩擦参数异常")
                if not 0 <= residual <= 65.535:
                    raise RuntimeError(f"{arm} 碰撞残差异常")
                print(*row.data, residual)
            results[arm] = result
        if not write:
            return 0
        for arm, result in results.items():
            # 每次写入的响应仅表示已受理，需等待本次任务完成。
            if not client.running():
                raise KeyboardInterrupt
            params = srv.SetJointFrictionParams.Request(
                arm_name=arm, params=result.identified_params
            )
            client.call(srv.SetJointFrictionParams, "Model/SetJointFrictionParams", params)
            wait_for_calibration(client, arm)
            if not client.running():
                raise KeyboardInterrupt
            residuals = srv.SetCollisionResiduals.Request(
                arm_name=arm, residuals_a=result.residuals_a
            )
            client.call(srv.SetCollisionResiduals, "Model/SetCollisionResiduals", residuals)
            wait_for_calibration(client, arm)
            read = srv.GetJointFrictionParams.Request(arm_name=arm)
            actual = client.call(srv.GetJointFrictionParams, "Model/GetJointFrictionParams", read)
            if len(actual.params) != len(result.identified_params):
                raise RuntimeError(f"{arm} 回读数量不符")
            print(arm, "写入后回读 [Fs, Fc, vs, p, B]")
            for row in actual.params:
                if len(row.data) != 5:
                    raise RuntimeError(f"{arm} 回读参数维度不符")
                print(*row.data)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
