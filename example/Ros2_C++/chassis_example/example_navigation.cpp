/** @brief 在已定位的地图中导航到 (0.5, 0, 0)。 */
#include <exception>
#include <iostream>

#include "chassis_client.hpp"

int main(int argc, char** argv) try {
  ChassisClient client(argc, argv, "modi_chassis_navigation");
  client.PowerOn();
  client.Navigate(0.5);
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
