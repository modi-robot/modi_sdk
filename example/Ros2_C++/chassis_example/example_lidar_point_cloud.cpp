/**
 * @file example_lidar_point_cloud.cpp
 * @brief 持续接收各雷达未裁剪点云，并按秒输出帧和首点摘要。
 */

#include <charconv>
#include <chrono>
#include <cstddef>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>

#include "modi_system_msgs/msg/lidar_point_cloud.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
  const bool help = argc > 1 && (std::string_view(argv[1]) == "--help" ||
                                 std::string_view(argv[1]) == "-h");
  if (argc != 3 || help) {
    (help ? std::cout : std::cerr)
        << "用法 " << argv[0] << " <chassis_id> <domain_id>\n";
    return help ? 0 : 2;
  }
  const std::string device_id(argv[1]);
  const std::string_view domain(argv[2]);
  int domain_id = 0;
  const auto end = domain.data() + domain.size();
  const auto parsed = std::from_chars(domain.data(), end, domain_id);
  if (device_id.empty() || device_id.size() > 64 ||
      device_id.find_first_not_of(
          "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") !=
          std::string::npos ||
      parsed.ec != std::errc{} || parsed.ptr != end || domain_id < 0 ||
      domain_id > 232) {
    std::cerr
        << "设备 ID 应为 1～64 个字母、数字或下划线，域号应为 0～232 的整数\n";
    return 2;
  }
  rclcpp::InitOptions options;
  options.set_domain_id(domain_id);
  rclcpp::init(0, nullptr, options);
  auto node = std::make_shared<rclcpp::Node>(
      "modi_chassis_lidar_point_cloud_example", "/" + device_id);
  auto last_print_at = std::chrono::steady_clock::time_point{};
  const auto subscription =
      node->create_subscription<modi_system_msgs::msg::LidarPointCloud>(
          "Chassis/State/LidarPointCloud", rclcpp::SensorDataQoS().keep_last(1),
          [logger = node->get_logger(), &last_print_at](
              const modi_system_msgs::msg::LidarPointCloud& message) {
            const auto now = std::chrono::steady_clock::now();
            if (last_print_at != std::chrono::steady_clock::time_point{} &&
                now - last_print_at < std::chrono::seconds(1))
              return;
            last_print_at = now;

            std::ostringstream summary;
            summary << "原始雷达点云 frames=" << message.frames.size();
            for (std::size_t slot = 0; slot < message.frames.size(); ++slot) {
              const auto& frame = message.frames[slot];
              summary << " | [" << slot << "] frame_id=" << frame.frame_id
                      << " timestamp_ns=" << frame.timestamp_ns
                      << " points=" << frame.points.size();
              // 完整点集可直接遍历 frame.points；摘要只显示首点，避免大量打印。
              if (!frame.points.empty()) {
                const auto& point = frame.points.front();
                summary << " first=(x=" << point.x << ", y=" << point.y
                        << ", z=" << point.z
                        << ", intensity=" << point.intensity
                        << ", offset_ms=" << point.offset_ms << ')';
              }
            }
            RCLCPP_INFO(logger, "%s", summary.str().c_str());
          });

  RCLCPP_INFO(node->get_logger(), "持续接收原始点云 %s，按 Ctrl+C 退出",
              subscription->get_topic_name());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
