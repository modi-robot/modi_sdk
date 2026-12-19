/**
 * @file example_friction_identification.cpp
 * @brief --execute 启动双臂摩擦辨识，额外指定 --write
 * 才逐臂写入摩擦参数和碰撞残差。
 */

#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "dual_arm_client.hpp"
#include "modi_system_msgs/srv/cancel_calibration.hpp"
#include "modi_system_msgs/srv/get_arm_names.hpp"
#include "modi_system_msgs/srv/get_calibration_status.hpp"
#include "modi_system_msgs/srv/get_friction_identification_result.hpp"
#include "modi_system_msgs/srv/get_joint_friction_params.hpp"
#include "modi_system_msgs/srv/set_collision_residuals.hpp"
#include "modi_system_msgs/srv/set_joint_friction_params.hpp"
#include "modi_system_msgs/srv/start_friction_identification.hpp"

int main(int argc, char** argv) {
  constexpr int kRunning = 1;
  constexpr int kSucceeded = 2;
  try {
    DualArmClient client(argc, argv, "modi_dual_arm_friction_example", true);
    const bool write =
        client.args().size() == 1 && client.args().front() == "--write";
    if (!client.args().empty() && !write)
      throw std::invalid_argument("辨识只支持附加 --write 写回结果");
    client.RequireReady();
    const auto arms = client.Call<srv::GetArmNames>("Model/GetArmNames")->names;
    if (arms.size() != 2 || arms[0].empty() || arms[1].empty() ||
        arms[0] == arms[1]) {
      throw std::runtime_error("需要两个不同的机械臂名称");
    }

    /// 双臂共享辨识任务，取消任一臂会停止整组。写入时只取消当前臂。
    std::string active_arm;
    try {
      if (!client.Running()) throw std::runtime_error("取消启动辨识");
      srv::StartFrictionIdentification::Request start;
      start.arm_names = arms;
      client.Call<srv::StartFrictionIdentification>(
          "Calibration/StartFrictionIdentification", start);
      active_arm = arms.front();
      for (const auto& arm : arms) {
        srv::GetCalibrationStatus::Request query;
        query.arm_name = arm;
        while (true) {
          if (!client.Running()) throw std::runtime_error("中断辨识");
          const auto state = client.Call<srv::GetCalibrationStatus>(
              "Calibration/GetCalibrationStatus", query);
          if (state->status == kSucceeded && state->operation_error_code == 0)
            break;
          if (state->status != kRunning || state->operation_error_code != 0) {
            if (state->status != kRunning) active_arm.clear();
            throw std::runtime_error(
                arm + " 辨识未成功，状态 " + std::to_string(state->status) +
                "，操作错误码 " + std::to_string(state->operation_error_code));
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
      }
      active_arm.clear();

      /// 先校验两侧结果，避免一侧数据无效时已经开始写入另一侧。
      std::vector<srv::GetFrictionIdentificationResult::Response::SharedPtr>
          results;
      for (const auto& arm : arms) {
        srv::GetFrictionIdentificationResult::Request request;
        request.arm_name = arm;
        const auto result = client.Call<srv::GetFrictionIdentificationResult>(
            "Calibration/GetFrictionIdentificationResult", request);
        if (result->identified_params.empty() ||
            result->identified_params.size() != result->residuals_a.size()) {
          throw std::runtime_error(arm + " 辨识结果数量异常");
        }
        std::cout << arm << " [Fs, Fc, vs, p, B] 残差(A)\n";
        for (std::size_t i = 0; i < result->identified_params.size(); ++i) {
          const auto& row = result->identified_params[i].data;
          const auto residual = result->residuals_a[i];
          if (row.size() != 5 || !std::isfinite(residual) || residual < 0 ||
              residual > 65.535) {
            throw std::runtime_error(arm + " 摩擦参数维度或碰撞残差异常");
          }
          for (const auto& value : row) {
            if (!std::isfinite(value))
              throw std::runtime_error(arm + " 摩擦参数非有限数");
            std::cout << value << ' ';
          }
          std::cout << residual << '\n';
        }
        results.push_back(result);
      }
      if (!write) return 0;

      for (std::size_t i = 0; i < arms.size(); ++i) {
        const auto& arm = arms[i];
        const auto& result = results[i];
        srv::GetCalibrationStatus::Request query;
        query.arm_name = arm;
        /// 写入请求返回仅表示已受理。确认本次写入成功后才允许下一次写入。
        for (int stage = 0; stage < 2; ++stage) {
          if (!client.Running()) throw std::runtime_error("中断写入");
          if (stage == 0) {
            srv::SetJointFrictionParams::Request request;
            request.arm_name = arm;
            request.params = result->identified_params;
            client.Call<srv::SetJointFrictionParams>(
                "Model/SetJointFrictionParams", request);
          } else {
            srv::SetCollisionResiduals::Request request;
            request.arm_name = arm;
            request.residuals_a = result->residuals_a;
            client.Call<srv::SetCollisionResiduals>(
                "Model/SetCollisionResiduals", request);
          }
          active_arm = arm;
          while (true) {
            if (!client.Running()) throw std::runtime_error("中断写入");
            const auto state = client.Call<srv::GetCalibrationStatus>(
                "Calibration/GetCalibrationStatus", query);
            if (state->status == kSucceeded && state->operation_error_code == 0)
              break;
            if (state->status != kRunning || state->operation_error_code != 0) {
              if (state->status != kRunning) active_arm.clear();
              throw std::runtime_error(
                  arm + " 写入未成功，状态 " + std::to_string(state->status) +
                  "，操作错误码 " +
                  std::to_string(state->operation_error_code));
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          }
          active_arm.clear();
        }
        srv::GetJointFrictionParams::Request read;
        read.arm_name = arm;
        const auto actual = client.Call<srv::GetJointFrictionParams>(
            "Model/GetJointFrictionParams", read);
        if (actual->params.size() != result->identified_params.size())
          throw std::runtime_error(arm + " 回读数量不符");
        std::cout << arm << " 写入后回读 [Fs, Fc, vs, p, B]\n";
        for (const auto& row : actual->params) {
          if (row.data.size() != 5)
            throw std::runtime_error(arm + " 回读参数维度不符");
          for (const auto& value : row.data) std::cout << value << ' ';
          std::cout << '\n';
        }
      }
    } catch (...) {
      if (!active_arm.empty()) {
        try {
          srv::CancelCalibration::Request cancel;
          cancel.arm_name = active_arm;
          client.Call<srv::CancelCalibration>("Calibration/CancelCalibration",
                                              cancel);
        } catch (const std::exception& error) {
          std::cerr << "取消请求失败 " << error.what() << '\n';
        }
      }
      throw;
    }
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
