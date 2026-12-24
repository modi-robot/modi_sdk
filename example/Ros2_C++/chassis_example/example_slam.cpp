/** @brief 建图并在退出时保存，或者加载地图定位。 */
#include <chrono>
#include <ctime>
#include <exception>
#include <iostream>
#include <modi_system_msgs/srv/get_chassis_map_info.hpp>
#include <modi_system_msgs/srv/get_slam_map_list.hpp>
#include <modi_system_msgs/srv/get_slam_mode.hpp>
#include <modi_system_msgs/srv/load_map.hpp>
#include <modi_system_msgs/srv/save_slam_map.hpp>
#include <modi_system_msgs/srv/set_slam_mode.hpp>
#include <stdexcept>
#include <string>
#include <thread>

#include "chassis_client.hpp"

int main(int argc, char** argv) try {
  ChassisClient client(argc, argv, "modi_chassis_slam",
                       "[mapping|localization] [地图名称]");

  std::string mode = argc > 3 ? argv[3] : "mapping";
  std::string name = argc > 4 ? argv[4] : "";
  if (argc > 5 || (mode != "mapping" && mode != "localization") ||
      (argc == 5 && (name.empty() || name.front() == '-')))
    throw std::invalid_argument(
        "请使用 mapping 或 localization 及可选地图名称");
  auto maps = client.Call<srv::GetSlamMapList>("Manager/GetMapList");
  for (const auto& map : maps->maps) std::cout << "地图 " << map << '\n';
  if (mode == "localization") {
    if (name.empty())
      name = client.Call<srv::GetChassisMapInfo>("Model/GetMapInfo")->map_name;
    if (name.empty()) throw std::invalid_argument("请提供地图名");
    srv::LoadMap::Request load;
    load.map_name = name;
    client.Call<srv::LoadMap>("Model/LoadMap", load, 35000);
  } else if (name.empty())
    name = "modi_map_" + std::to_string(std::time(nullptr));
  srv::SetSlamMode::Request req;
  req.mode = mode;
  client.Call<srv::SetSlamMode>("Manager/SetSlamMode", req, 35000);
  std::cout << mode << " " << name << " 按 Ctrl+C 结束\n";
  while (client.Running()) {
    auto state = client.Call<srv::GetSlamMode>("Manager/GetSlamMode");
    if (state->mode != mode) throw std::runtime_error("控制器模式已改变");
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }
  if (mode == "mapping") {
    srv::SaveSlamMap::Request save;
    save.map_name = name;
    client.Call<srv::SaveSlamMap>("Manager/SaveMapping", save, 35000);
  }
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
