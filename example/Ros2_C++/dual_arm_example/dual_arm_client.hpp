/**
 * @class DualArmClient
 * @brief 管理双臂示例的原生 ROS 2 节点、服务请求和运动退出流程。
 * @details 每个示例独占一个节点，复用已经发现的服务。使用相对名称，
 * 由 ROS 命名空间选择机器人。只有显式指定 --execute 才能执行运动。
 * @par 线程约束
 * 在示例主线程中调用。同步等待服务响应时会处理订阅回调，请勿在回调中调用服务。
 */
#ifndef MODI_SDK_EXAMPLE_ROS2_DUAL_ARM_CLIENT_HPP_
#define MODI_SDK_EXAMPLE_ROS2_DUAL_ARM_CLIENT_HPP_

#include <memory>
#include <modi_system_msgs/msg/pose.hpp>
#include <modi_system_msgs/srv/get_arm_names.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace srv = modi_system_msgs::srv;
namespace msg = modi_system_msgs::msg;

class DualArmClient {
 public:
  /**
   * @brief 解析命名空间和执行选项，创建节点。
   * @param[in] argc 命令行参数数量。
   * @param[in] argv 命令行参数。
   * @param[in] name 节点名称。
   * @param[in] require_execution 是否必须显式传入 --execute。
   */
  DualArmClient(const int& argc, char** argv, const std::string& name,
                const bool& require_execution);

  /** @brief 对仍在执行的示例运动尝试请求停止，再释放节点。 */
  ~DualArmClient();

  DualArmClient(const DualArmClient&) = delete;
  DualArmClient& operator=(const DualArmClient&) = delete;

  /**
   * @brief 等待服务就绪，发送一次请求并处理响应，超时不重发。
   * @param[in] path 相对于 Robot 的服务路径。
   * @param[in] request 业务参数，请求标识由本类填写。
   * @param[in] timeout_ms 等待发现和等待响应各自的超时时间，单位毫秒。
   * @param[in] check_error 是否在服务返回非零错误码时抛出异常。
   * @return 与本次请求匹配的响应，通信失败时抛出异常。
   */
  template <typename Service>
  std::shared_ptr<typename Service::Response> Call(
      const std::string& path,
      const typename Service::Request& request = typename Service::Request{},
      const int& timeout_ms = 5000, const bool& check_error = true);

  /** @brief 检查双臂、使能、安全、位置控制和规划状态，不主动上电。 */
  void RequireReady();

  /**
   * @brief 发送关节运动，等待规划结束并核对实际关节位置。
   * @param[in] q 按执行关节顺序排列的目标角度，单位弧度。
   * @param[in] velocity 速度，单位弧度每秒。
   * @param[in] acceleration 加速度，单位弧度每二次方秒。
   * @param[in] tolerance_deg 各关节到位容差，单位度。
   */
  void MoveJoint(const std::vector<double>& q, const double& velocity,
                 const double& acceleration, const double& tolerance_deg = 0.5);

  /** @brief 等待本轮规划结束，超时、出错或收到中断时抛出异常。 */
  void WaitIdle();

  /** @brief 请求停止整机运动，失败时抛出异常。 */
  void Stop();

  /** @return 是否尚未收到退出信号且 ROS 仍在运行。 */
  bool Running() const;

  /** @return 用于创建发布者和订阅者的示例节点。 */
  rclcpp::Node::SharedPtr node() const;

  /** @return 去除 ROS 参数和 --execute 后的示例参数。 */
  const std::vector<std::string>& args() const;

  /** @return 用户是否明确要求执行控制指令。 */
  bool execute() const;

 private:
  /// @brief 示例节点，命名空间与机器人编号一致。
  rclcpp::Node::SharedPtr node_;

  /// @brief 按服务路径复用连接，跟随循环无需每次重新发现服务。
  std::unordered_map<std::string, rclcpp::ClientBase::SharedPtr> clients_;

  /// @brief 留给具体示例解析的参数。
  std::vector<std::string> args_;

  /// @brief 只有用户明确选择执行时才为真。
  bool execute_{false};

  /// @brief 本进程已发起运动但尚未确认结束，退出时尝试停止。
  bool motion_pending_{false};
};

#endif
