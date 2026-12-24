/** @brief 管理域号、软件急停或演示清故障及上下电。 */
#include <charconv>
#include <exception>
#include <iostream>
#include <modi_system_msgs/srv/estop.hpp>
#include <modi_system_msgs/srv/get_robot_domain_id.hpp>
#include <modi_system_msgs/srv/power_off.hpp>
#include <modi_system_msgs/srv/set_robot_domain_id.hpp>
#include <stdexcept>
#include <string>

#include "chassis_client.hpp"

int main(int argc, char** argv) try {
  ChassisClient client(argc, argv, "modi_chassis_manager",
                       "[estop-on|estop-off|set-domain 新域号]");

  if (argc == 3) {
    std::cout << "当前域号 "
              << client.Call<srv::GetRobotDomainId>("Manager/GetRobotDomainId")
                     ->domain_id
              << '\n';
    client.PowerOn();
    client.Call<srv::PowerOff>("Manager/PowerOff");
  } else if (argc == 4 && (std::string(argv[3]) == "estop-on" ||
                           std::string(argv[3]) == "estop-off")) {
    srv::Estop::Request req;
    req.trigger = std::string(argv[3]) == "estop-on";
    client.Call<srv::Estop>("Manager/Estop", req);
  } else if (argc == 5 && std::string(argv[3]) == "set-domain") {
    srv::SetRobotDomainId::Request req;
    const std::string value(argv[4]);
    const auto end = value.data() + value.size();
    const auto result = std::from_chars(value.data(), end, req.domain_id);
    if (result.ec != std::errc{} || result.ptr != end || req.domain_id < 0 ||
        req.domain_id > 232)
      throw std::invalid_argument("新域号应为 0～232");
    client.Call<srv::SetRobotDomainId>("Manager/SetRobotDomainId", req);
  } else
    throw std::invalid_argument("管理参数无效");
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
