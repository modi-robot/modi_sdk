/**
 * @class ChassisClient
 * @brief 为底盘示例管理原生 ROS 2 服务、终端输入和退出清理。
 * @details 每个进程独占节点。运动结束或发生异常时停止本次运动并请求下电。
 * @par 线程约束
 * 只在示例主线程中使用，信号处理仅通知主线程退出。
 */
#ifndef MODI_SDK_EXAMPLE_ROS2_CHASSIS_CLIENT_HPP_
#define MODI_SDK_EXAMPLE_ROS2_CHASSIS_CLIENT_HPP_

#include <termios.h>

#include <memory>
#include <modi_system_msgs/srv/get_chassis_base_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <unordered_map>

namespace srv = modi_system_msgs::srv;

class ChassisClient {
 public:

  /**
   * @brief 读取底盘 ID 和域号，初始化 ROS 2 节点。
   * @param[in] argc 参数数量。
   * @param[in] argv 参数数组。
   * @param[in] name 节点名称。
   * @param[in] options 可选参数提示，空字符串时只接受两个参数。
   */
  ChassisClient(const int& argc, char** argv, const std::string& name,
                const std::string& options = "");

  /** @brief 退出前恢复终端，停止本次运动、定位和回充会话。 */
  ~ChassisClient();

  ChassisClient(const ChassisClient&) = delete;
  ChassisClient& operator=(const ChassisClient&) = delete;

  /**
   * @brief 在底盘命名空间内发送一次请求，超时或错误时抛出异常。
   * @param[in] path 相对 Chassis 的路径。
   * @param[in] request 服务请求。
   * @param[in] timeout_ms 发现和应答各自的超时时间，单位毫秒。
   * @return 对应的服务应答。
   */
  template <typename Service>
  std::shared_ptr<typename Service::Response> Call(
      const std::string& path,
      const typename Service::Request& request = typename Service::Request{},
      const int& timeout_ms = 5000);

  /** @return 是否可以继续执行。 */
  bool Running() const;

  /** @brief 清故障，核实安全状态后上电。 */
  void PowerOn();

  /** @brief 以 0.5 m/s² 减速度请求停车。 */
  void Stop();

  /**
   * @brief 在地图中执行一次全向导航并检查终点位置。
   * @param[in] x 地图坐标系目标横坐标，单位米，纵坐标和偏航角为零。
   */
  void Navigate(const double& x);

  /** @return 读取一个按键，等待 50 ms 后无输入返回零。 */
  char ReadKey();

 private:

  /// @brief 当前底盘的 ROS 2 节点。
  rclcpp::Node::SharedPtr node_;

  /// @brief 按服务名复用连接。
  std::unordered_map<std::string, rclcpp::ClientBase::SharedPtr> clients_;

  /// @brief 发送过上电请求，退出时需要下电。
  bool powered_{false};

  /// @brief 本次会话已请求运动。
  bool moving_{false};

  /// @brief 本次会话已请求定位。
  bool localizing_{false};

  /// @brief 本次会话已请求回充。
  bool docking_{false};

  /// @brief 已修改终端输入设置。
  bool interactive_{false};

  /// @brief 交互前保存的终端属性。
  termios previous_{};
};

#endif
