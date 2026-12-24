cmake_minimum_required(VERSION 3.16)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(modi_ros2_cpp_examples LANGUAGES CXX)
endif()

option(MODI_SDK_BUILD_ROS2_EXAMPLES "检测到 ROS 2 依赖时编译原生示例" ON)
if(NOT MODI_SDK_BUILD_ROS2_EXAMPLES)
  return()
endif()

# 避免复用构建目录时，未加载 ROS 的终端误用上一次缓存的包路径。
if(NOT ament_cmake_FOUND AND NOT "$ENV{ROS_VERSION}" STREQUAL "2"
   AND "$ENV{ROS_DISTRO}" STREQUAL "")
  message(STATUS "未加载 ROS 2 环境，跳过 ROS 2 C++ 示例")
  return()
endif()

# 独立 SDK 也可能附带消息配置，先确认 ROS 2 和中间件可用。
find_package(ament_cmake QUIET CONFIG)
if(NOT ament_cmake_FOUND)
  message(STATUS "未找到 ament_cmake，跳过 ROS 2 C++ 示例")
  return()
endif()
ament_index_get_resources(ros2_middlewares "rmw_typesupport")
list(REMOVE_ITEM ros2_middlewares "rmw_implementation")
if(NOT ros2_middlewares)
  message(STATUS "未找到 ROS 2 中间件，跳过 ROS 2 C++ 示例")
  return()
endif()
foreach(dependency IN ITEMS rclcpp modi_system_msgs)
  find_package(${dependency} QUIET CONFIG)
  if(NOT ${dependency}_FOUND)
    message(STATUS "未找到 ${dependency}，跳过 ROS 2 C++ 示例")
    return()
  endif()
endforeach()

message(STATUS "已找到 ROS 2 和 modi_system_msgs，编译 ROS 2 C++ 示例")
function(add_ros2_example group name)
  set(target "ros2_${group}_example_${name}")
  add_executable(${target} "${group}_example/example_${name}.cpp")
  target_compile_features(${target} PRIVATE cxx_std_17)
  ament_target_dependencies(${target} rclcpp modi_system_msgs)
  install(TARGETS ${target} DESTINATION lib/${PROJECT_NAME})
endfunction()

add_ros2_example(dual_arm tool_gripper)
add_ros2_example(dual_arm joint_emcy)
add_ros2_example(chassis battery_state)
add_ros2_example(chassis base_velocity)
add_ros2_example(chassis lidar_point_cloud)
add_ros2_example(dual_arm robot_state)

# 旧版服务的字段顺序与 System 不一致，只保留原有的六个订阅示例。
set(fbase_service "${modi_system_msgs_DIR}/../srv/GetFbasePosition.srv")
if(EXISTS "${fbase_service}")
  file(STRINGS "${fbase_service}" fbase_poses REGEX "^Pose[[]] result_poses")
endif()
if(NOT fbase_poses)
  message(STATUS "modi_system_msgs 未提供双臂服务定义，仅编译 ROS 2 订阅示例")
  return()
endif()

# 原生 ROS 2 示例只依赖节点和消息，不链接 SDK。
add_library(modi_ros2_dual_arm_client STATIC dual_arm_example/dual_arm_client.cpp)
target_compile_features(modi_ros2_dual_arm_client PRIVATE cxx_std_17)
ament_target_dependencies(modi_ros2_dual_arm_client rclcpp modi_system_msgs)

target_compile_definitions(ros2_dual_arm_example_robot_state PRIVATE MODI_ROS2_FULL_STATE)
target_link_libraries(ros2_dual_arm_example_robot_state modi_ros2_dual_arm_client)

foreach(name IN ITEMS
    algorithm arm_angle_motion_control follow_joint follow_pose
    friction_identification impedance_pose_tracking motion_control
    move_line_waypoints move_spline robot_model rt_topic servo_joint
    set_installation_position topic_publish)
  add_ros2_example(dual_arm ${name})
  target_link_libraries(ros2_dual_arm_example_${name} modi_ros2_dual_arm_client)
endforeach()

# 旧版底盘服务将错误码放在轮数之前，无法正确解码当前控制器的应答。
set(wheel_service "${modi_system_msgs_DIR}/../srv/GetChassisWheelCount.srv")
if(EXISTS "${wheel_service}")
  file(STRINGS "${wheel_service}" wheel_fields REGEX "^int32 (value|error_code)")
endif()
if(NOT "${wheel_fields}" STREQUAL "int32 value;int32 error_code")
  message(STATUS "底盘服务定义不匹配，仅编译底盘订阅示例，请加载配套的 modi_system_msgs")
  return()
endif()

# 底盘原生 ROS 2 服务示例。
add_library(modi_ros2_chassis_client STATIC chassis_example/chassis_client.cpp)
target_compile_features(modi_ros2_chassis_client PRIVATE cxx_std_17)
ament_target_dependencies(modi_ros2_chassis_client rclcpp modi_system_msgs)
foreach(name IN ITEMS
    robot_model robot_state ultrasonic_radar manager motion_control
    speed_translate speed_ackermann speed_holonomic keyboard_control
    docking_session slam navigation localization_navigation)
  add_ros2_example(chassis ${name})
  target_link_libraries(ros2_chassis_example_${name} modi_ros2_chassis_client)
endforeach()
