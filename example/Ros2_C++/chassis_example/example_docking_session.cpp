/** @brief 通过终端启动、查询或取消回充任务。 */
#include <exception>
#include <iostream>
#include <modi_system_msgs/srv/cancel_docking.hpp>
#include <modi_system_msgs/srv/get_docking_state.hpp>
#include <modi_system_msgs/srv/start_docking.hpp>

#include "chassis_client.hpp"

int main(int argc, char** argv) try {
  ChassisClient client(argc, argv, "modi_chassis_docking_session");

  std::cout << "s 回充 x 取消 p 状态 q 退出\n";
  while (client.Running()) {
    const char key = client.ReadKey();
    if (key == 'q' || key == 27) break;
    if (key == 's') client.Call<srv::StartDocking>("Motion/StartDocking");
    if (key == 'x') client.Call<srv::CancelDocking>("Motion/CancelDocking");
    if (key == 'p') {
      auto state = client.Call<srv::GetDockingState>("Motion/GetDockingState");
      std::cout << state->state << " active=" << state->active
                << " task_error_code=" << state->task_error_code << std::endl;
    }
  }
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
