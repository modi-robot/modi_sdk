/**
 * @file example_topic_publish.cpp
 * @brief 按双臂顺序发布方向相反的浮动基座横滚角，约五秒一个三角波周期。
 */
#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>

#include "dual_arm_client.hpp"
#include "modi_system_msgs/msg/pose_array.hpp"

int main(int argc, char** argv) {
  using Clock = std::chrono::steady_clock;
  using namespace std::chrono_literals;
  try {
    DualArmClient client(argc, argv, "modi_dual_arm_topic_publish", true);
    const bool once = client.args() == std::vector<std::string>{"--once"};
    if (!once && !client.args().empty())
      throw std::invalid_argument("仅支持 --once");
    if (client.Call<srv::GetArmNames>("Model/GetArmNames")->names.size() != 2)
      throw std::runtime_error("此示例需要双臂模型");
    auto pub = client.node()->create_publisher<msg::PoseArray>(
        "Robot/Model/SetFbasePose", rclcpp::SensorDataQoS().keep_last(1));
    const auto deadline = Clock::now() + 5s;
    while (client.Running() && pub->get_subscription_count() == 0) {
      if (Clock::now() >= deadline)
        throw std::runtime_error("等待浮动基座订阅超时");
      std::this_thread::sleep_for(10ms);
    }
    msg::PoseArray frames;
    frames.poses.resize(2);
    for (auto& pose : frames.poses) pose.data.resize(6);
    std::cout << "发布双臂浮动基座横滚角，幅度 ±1.57 rad，周期 5 秒\n";
    const auto start = Clock::now();
    while (client.Running()) {
      const auto now = Clock::now();
      const auto ms =
          std::chrono::duration_cast<std::chrono::milliseconds>(now - start)
              .count();
      const bool done = once && ms >= 5000;
      const double phase = done ? 0.0 : (ms % 5000) / 5000.0;
      const double roll = 1.57 * (1.0 - std::abs(2.0 * phase - 1.0));
      frames.poses[0].data[3] = roll;
      frames.poses[1].data[3] = -roll;
      pub->publish(frames);
      if (done) break;
      std::this_thread::sleep_until(start + std::chrono::milliseconds(ms + 1));
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
