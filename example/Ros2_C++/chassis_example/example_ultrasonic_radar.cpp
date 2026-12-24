/** @brief 按顺序查询八路超声波距离，单位为米。 */
#include <chrono>
#include <exception>
#include <iostream>
#include <modi_system_msgs/srv/get_ultrasonic_radar_data.hpp>
#include <thread>

#include "chassis_client.hpp"

int main(int argc, char** argv) try {
  ChassisClient client(argc, argv, "modi_chassis_ultrasonic_radar");

  while (client.Running()) {
    auto data = client.Call<srv::GetUltrasonicRadarData>(
        "State/GetUltrasonicRadarData");
    for (double value : {data->distance_1, data->distance_2, data->distance_3,
                         data->distance_4, data->distance_5, data->distance_6,
                         data->distance_7, data->distance_8})
      std::cout << value << " ";
    std::cout << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
