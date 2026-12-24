/** @brief 使用指定或当前地图启动定位，再导航到地图原点。 */
#include <exception>
#include <iostream>
#include <modi_system_msgs/srv/get_chassis_map_info.hpp>
#include <modi_system_msgs/srv/load_map.hpp>
#include <modi_system_msgs/srv/set_slam_mode.hpp>
#include <stdexcept>
#include <string>

#include "chassis_client.hpp"

int main(int argc, char** argv) try {
  ChassisClient client(argc, argv, "modi_chassis_localization_navigation",
                       "[地图名称]");

  if (argc > 4 || (argc == 4 && (!*argv[3] || argv[3][0] == '-')))
    throw std::invalid_argument("请提供有效地图名");
  const auto name =
      argc == 4
          ? std::string(argv[3])
          : client.Call<srv::GetChassisMapInfo>("Model/GetMapInfo")->map_name;
  if (name.empty()) throw std::runtime_error("没有可用的当前地图");
  client.PowerOn();
  srv::LoadMap::Request load;
  load.map_name = name;
  client.Call<srv::LoadMap>("Model/LoadMap", load, 35000);
  srv::SetSlamMode::Request req;
  req.mode = "localization";
  client.Call<srv::SetSlamMode>("Manager/SetSlamMode", req, 35000);
  client.Navigate(0.0);
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
