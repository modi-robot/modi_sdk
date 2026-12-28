<p align="center">
  <img src="docs/pics/modi.png" alt="MODI" width="300">
</p>

<h1 align="center">MODI SDK</h1>

<p align="center">
  面向 MODI 机械臂、移动底盘和相机的 Linux 开发套件
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Platform-Linux-fcc624?logo=linux&logoColor=black" alt="Linux">
  <img src="https://img.shields.io/badge/Arch-x86__64%20%7C%20ARM64-5c6bc0" alt="x86_64 and ARM64">
  <img src="https://img.shields.io/badge/C%2B%2B-17-00599c?logo=c%2B%2B" alt="C++17">
  <img src="https://img.shields.io/badge/DDS-Fast%20DDS-0082c9" alt="Fast DDS">
</p>

<p align="center">
  <a href="#下载-sdk"><strong>下载 SDK</strong></a>
  ·
  <a href="#快速开发指南"><strong>快速开发指南</strong></a>
  ·
  <a href="docs/MODI%20SDK%20C++%20接口文档.md"><strong>C++ 接口</strong></a>
  ·
  <a href="docs/MODI%20SDK%20Python%20接口文档.md"><strong>Python 接口</strong></a>
  ·
  <a href="docs/MODI%20SDK%20ROS%202%20接口文档.md"><strong>ROS 2 接口</strong></a>
  ·
  <a href="docs/MODI%20SDK%20错误码说明.md"><strong>错误码</strong></a>
  ·
  <a href="#示例中心"><strong>示例中心</strong></a>
</p>

---

MODI SDK 通过 Fast DDS 与控制器上的 `modi_system`、`modi_camera_system` 通信，支持双臂、移动底盘和相机。
首次使用请先[下载 SDK](#下载-sdk)，再按设备选择[机械臂快速开发指南](docs/机械臂快速开发指南.md)或[底盘快速开发指南](docs/底盘快速开发指南.md)。

直接使用 Python SDK 或 C++ SDK 均无需安装 ROS 2。

## 主要功能

| 功能 | 说明 |
|---|---|
| 机器人模型 | 查询关节、末端、自由度、限位、工具、负载和安装位姿 |
| 状态读取 | 获取关节位置、速度、加速度、力矩、电流、电压、温度和故障状态 |
| 运动控制 | 支持关节、直线、位姿、圆弧、速度和周期伺服控制 |
| 力控制 | 支持笛卡尔/关节导纳与阻抗控制、目标力和参数配置 |
| 算法接口 | 提供正逆运动学、逆动力学、任务权重和负载标定 |
| 设备管理 | 提供上下电、抱闸、故障清除、急停和状态机查询 |
| 末端与 IO | 支持数字 IO 和[工具板 EG2 夹爪](docs/MODI%20SDK%20C++%20接口文档.md#38-eefapi) |
| 移动底盘 | 支持底盘模型、状态、速度、位姿运动和安全管理 |
| 相机 | 支持启停、独立参数设置、状态、标定、彩色和深度图像、帧组及服务端录制 |
| 实时话题 | 提供固定周期的实时订阅与发布回调 |

相机通过 C++ `RobotClient::Camera()` 或 Python `client.camera()` 使用，
`target_robot_id` 填写相机服务公共配置的 `system.chassis_id`，DDS 域号须一致。
完整接口见 [C++ CameraApi](docs/MODI%20SDK%20C++%20接口文档.md#7-cameraapi)、
[Python CameraApi](docs/MODI%20SDK%20Python%20接口文档.md#7-cameraapi) 和
[原生 ROS 2 相机接口](docs/MODI%20SDK%20ROS%202%20接口文档.md#7-相机接口)。
分辨率和帧率设置接口仅允许停止采集后调用，下次启动生效。

## 支持环境

| 项目 | 要求 |
|---|---|
| 操作系统 | Linux，推荐 Ubuntu 22.04 |
| 处理器架构 | x86_64、ARM64（aarch64） |
| Python | 标准 CPython 3.10、3.11、3.12 或 3.13 |
| C++ | 支持 C++17 的编译器和 CMake 3.16 或更高版本 |
| 服务端 | 与 SDK 版本兼容的 `modi_system`；相机使用 `modi_camera_system` |
| 通信 | Fast DDS，两端的 Domain ID 应一致，消息和 QoS 配置应兼容 |

## 下载 SDK

### 下载 SDK 包

SDK 发布包提供 C++ 库、ROS 2 消息包、示例程序和使用文档。
在运行 SDK 的电脑上查看处理器架构。

```bash
uname -m
```

前往 [GitHub Releases](https://github.com/modi-robot/modi_sdk/releases) 选择与控制器版本兼容的发布包。

| `uname -m` 输出 | 下载文件 |
|---|---|
| `x86_64` | `modi_sdk_*_linux_x86_64_*.zip` |
| `aarch64` | `modi_sdk_*_linux_arm64_*.zip` |

将下载的 ZIP 放入单独的目录，在该目录打开 Bash，解压后进入 SDK 根目录。

```bash
unzip modi_sdk_*_linux_*.zip
cd modi_sdk_*_linux_*/
```

下文的发布包根目录指包含 `setup.bash`、`example/` 和 `docs/` 的解压目录。

### 下载 Python SDK

在任意目录打开 Bash，创建 Conda 环境并从 PyPI 安装 `py_modi_sdk`。下例使用 Python 3.10。

```bash
conda create -n modi-sdk python=3.10 pip -y
conda activate modi-sdk
pip install py_modi_sdk
python -c 'from py_modi_sdk import RobotClient; print(RobotClient.Config())'
```

打印出配置对象即表示导入成功。使用 Python SDK 无需加载 `setup.bash`。
如需运行 Python 示例，请同时[下载并解压 SDK 包](#下载-sdk-包)以获取示例脚本。

## 快速开发指南

选择设备，按图示读取设备 ID 和 DDS 域号，再选择一种方式查看状态。首次连接建议先运行只读示例。

| 设备 | C++ SDK | Python SDK | ROS 2 |
|---|---|---|---|
| [机械臂快速开发指南](docs/机械臂快速开发指南.md) | [关节位置、速度和力矩](docs/机械臂快速开发指南.md#运行-c-示例) | [整机状态和关节角度](docs/机械臂快速开发指南.md#运行-python-示例) | [订阅关节位置](docs/机械臂快速开发指南.md#运行-ros-2-示例) |
| [底盘快速开发指南](docs/底盘快速开发指南.md) | [底盘速度、位姿和轮组反馈](docs/底盘快速开发指南.md#运行-c-示例) | [底盘状态和轮速](docs/底盘快速开发指南.md#运行-python-示例) | [订阅底盘速度](docs/底盘快速开发指南.md#运行-ros-2-示例) |

机械臂和底盘示例依次传入设备 ID 和 DDS 域号（`0`～`232`）。机械臂填写 `system.robot_id`，底盘填写 `system.chassis_id`。可选参数放在域号之后。
相机示例使用 `chassis_id camera_name --domain-id 域号`，见 [Python 相机示例](example/Python/README.md#相机示例)。

要在自己的 C++ 工程中使用 SDK，请参阅[读取机械臂关节角度](docs/机械臂快速开发指南.md#创建独立-c-工程)或[读取底盘速度](docs/底盘快速开发指南.md#创建独立-c-工程)。

## 示例中心

| 开发方式 | 双臂目录 | 底盘目录 | 运行说明 |
|---|---|---|---|
| C++ SDK | [`example/C++/dual_arm_example`](example/C++/dual_arm_example)（15 个） | [`example/C++/chassis_example`](example/C++/chassis_example)（14 个） | [双臂](docs/机械臂快速开发指南.md#运行-c-示例) · [底盘](docs/底盘快速开发指南.md#更多底盘示例) |
| Python SDK | [`example/Python/dual_arm_example`](example/Python/dual_arm_example)（18 个） | [`example/Python/chassis_example`](example/Python/chassis_example)（15 个） | [Python SDK](example/Python/README.md) |
| ROS 2 C++ | [`example/Ros2_C++/dual_arm_example`](example/Ros2_C++/dual_arm_example)（17 个） | [`example/Ros2_C++/chassis_example`](example/Ros2_C++/chassis_example)（16 个） | [ROS 2 C++](example/Ros2_C++/README.md) |
| ROS 2 Python | [`example/Ros2_Python/dual_arm_example`](example/Ros2_Python/dual_arm_example)（17 个） | [`example/Ros2_Python/chassis_example`](example/Ros2_Python/chassis_example)（16 个） | [ROS 2 Python](example/Ros2_Python/README.md) |

相机提供 [单相机](example/Python/camera_example/example_camera.py) 和 [双相机](example/Python/camera_example/example_two_cameras.py) Python 示例，在终端统计彩色和深度图像的获取频率。
用法见 [Python 示例说明](example/Python/README.md#相机示例)。

**运动、辨识和参数设置示例启动后可能直接驱动设备或修改配置。** 首次连接请先用 `example_robot_state` 读取状态。
SDK 和 ROS 2 的 `example_rt_topic` 默认会驱动双臂。Python SDK 和两个 ROS 2 版本可加 `--read-only` 持续只读，或加 `--once` 只读一次。

原生 ROS 2 示例需要配套的 `modi_system_msgs`，C++ 和 Python 分别需要 `rclcpp` 和 `rclpy`。

按功能选择对应的 C++ 或 Python 示例。表中的「—」表示该接口暂未提供此示例。

### 双臂示例（19 项功能）

| 功能 | 示例文件名（省略扩展名） | SDK | ROS 2 |
|---|---|---|---|
| 读取关节位置和机器人状态 | `example_robot_state` | [C++](example/C++/dual_arm_example/example_robot_state.cpp) · [Python](example/Python/dual_arm_example/example_robot_state.py) | [C++](example/Ros2_C++/dual_arm_example/example_robot_state.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_robot_state.py) |
| 查询关节名称、限位和末端信息 | `example_robot_model` | [C++](example/C++/dual_arm_example/example_robot_model.cpp) · [Python](example/Python/dual_arm_example/example_robot_model.py) | [C++](example/Ros2_C++/dual_arm_example/example_robot_model.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_robot_model.py) |
| 查询指定关节的控制参数 | `example_joint_control_params` | [Python](example/Python/dual_arm_example/example_joint_control_params.py) | — |
| 读取夹爪开度 | `example_tool_gripper` | [Python](example/Python/dual_arm_example/example_tool_gripper.py) | [C++](example/Ros2_C++/dual_arm_example/example_tool_gripper.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_tool_gripper.py) |
| 读取关节紧急报文码 | `example_joint_emcy` | — | [C++](example/Ros2_C++/dual_arm_example/example_joint_emcy.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_joint_emcy.py) |
| 计算正逆运动学和逆动力学 | `example_algorithm` | [C++](example/C++/dual_arm_example/example_algorithm.cpp) · [Python](example/Python/dual_arm_example/example_algorithm.py) | [C++](example/Ros2_C++/dual_arm_example/example_algorithm.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_algorithm.py) |
| 订阅实时状态话题，演示关节运动 | `example_rt_topic` | [C++](example/C++/dual_arm_example/example_rt_topic.cpp) · [Python](example/Python/dual_arm_example/example_rt_topic.py) | [C++](example/Ros2_C++/dual_arm_example/example_rt_topic.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_rt_topic.py) |
| 发布基座位姿 | `example_topic_publish` | [C++](example/C++/dual_arm_example/example_topic_publish.cpp) · [Python](example/Python/dual_arm_example/example_topic_publish.py) | [C++](example/Ros2_C++/dual_arm_example/example_topic_publish.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_topic_publish.py) |
| 发送关节运动目标，可选预览 | `example_move_joint` | [Python](example/Python/dual_arm_example/example_move_joint.py) | — |
| 执行关节、直线和圆弧运动 | `example_motion_control` | [C++](example/C++/dual_arm_example/example_motion_control.cpp) · [Python](example/Python/dual_arm_example/example_motion_control.py) | [C++](example/Ros2_C++/dual_arm_example/example_motion_control.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_motion_control.py) |
| 沿多个笛卡尔路点执行直线运动 | `example_move_line_waypoints` | [C++](example/C++/dual_arm_example/example_move_line_waypoints.cpp) · [Python](example/Python/dual_arm_example/example_move_line_waypoints.py) | [C++](example/Ros2_C++/dual_arm_example/example_move_line_waypoints.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_move_line_waypoints.py) |
| 执行双臂同步样条运动 | `example_move_spline` | [C++](example/C++/dual_arm_example/example_move_spline.cpp) · [Python](example/Python/dual_arm_example/example_move_spline.py) | [C++](example/Ros2_C++/dual_arm_example/example_move_spline.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_move_spline.py) |
| 保持末端位姿并调整臂角 | `example_arm_angle_motion_control` | [C++](example/C++/dual_arm_example/example_arm_angle_motion_control.cpp) · [Python](example/Python/dual_arm_example/example_arm_angle_motion_control.py) | [C++](example/Ros2_C++/dual_arm_example/example_arm_angle_motion_control.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_arm_angle_motion_control.py) |
| 以 10 Hz 跟随关节目标 | `example_follow_joint` | [C++](example/C++/dual_arm_example/example_follow_joint.cpp) · [Python](example/Python/dual_arm_example/example_follow_joint.py) | [C++](example/Ros2_C++/dual_arm_example/example_follow_joint.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_follow_joint.py) |
| 以 10 Hz 跟随末端位姿目标 | `example_follow_pose` | [C++](example/C++/dual_arm_example/example_follow_pose.cpp) · [Python](example/Python/dual_arm_example/example_follow_pose.py) | [C++](example/Ros2_C++/dual_arm_example/example_follow_pose.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_follow_pose.py) |
| 回零后每 5 ms 步进 0.01°，在 ±30° 内往复运动 | `example_servo_joint` | [C++](example/C++/dual_arm_example/example_servo_joint.cpp) · [Python](example/Python/dual_arm_example/example_servo_joint.py) | [C++](example/Ros2_C++/dual_arm_example/example_servo_joint.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_servo_joint.py) |
| 在笛卡尔阻抗控制下跟踪目标位姿 | `example_impedance_pose_tracking` | [C++](example/C++/dual_arm_example/example_impedance_pose_tracking.cpp) · [Python](example/Python/dual_arm_example/example_impedance_pose_tracking.py) | [C++](example/Ros2_C++/dual_arm_example/example_impedance_pose_tracking.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_impedance_pose_tracking.py) |
| 设置双臂安装位姿并执行往返运动 | `example_set_installation_position` | [C++](example/C++/dual_arm_example/example_set_installation_position.cpp) · [Python](example/Python/dual_arm_example/example_set_installation_position.py) | [C++](example/Ros2_C++/dual_arm_example/example_set_installation_position.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_set_installation_position.py) |
| 辨识双臂摩擦参数并查询结果 | `example_friction_identification` | [C++](example/C++/dual_arm_example/example_friction_identification.cpp) · [Python](example/Python/dual_arm_example/example_friction_identification.py) | [C++](example/Ros2_C++/dual_arm_example/example_friction_identification.cpp) · [Python](example/Ros2_Python/dual_arm_example/example_friction_identification.py) |

### 底盘示例（16 项功能）

| 功能 | 示例文件名（省略扩展名） | SDK | ROS 2 |
|---|---|---|---|
| 查询底盘模型和轮组信息 | `example_robot_model` | [C++](example/C++/chassis_example/example_robot_model.cpp) · [Python](example/Python/chassis_example/example_robot_model.py) | [C++](example/Ros2_C++/chassis_example/example_robot_model.cpp) · [Python](example/Ros2_Python/chassis_example/example_robot_model.py) |
| 读取底盘位姿、轮速和运行状态 | `example_robot_state` | [C++](example/C++/chassis_example/example_robot_state.cpp) · [Python](example/Python/chassis_example/example_robot_state.py) | [C++](example/Ros2_C++/chassis_example/example_robot_state.cpp) · [Python](example/Ros2_Python/chassis_example/example_robot_state.py) |
| 读取电池状态和剩余电量 | `example_battery_state` | [C++](example/C++/chassis_example/example_battery_state.cpp) · [Python](example/Python/chassis_example/example_battery_state.py) | [C++](example/Ros2_C++/chassis_example/example_battery_state.cpp) · [Python](example/Ros2_Python/chassis_example/example_battery_state.py) |
| 订阅底盘线速度和角速度 | `example_base_velocity` | — | [C++](example/Ros2_C++/chassis_example/example_base_velocity.cpp) · [Python](example/Ros2_Python/chassis_example/example_base_velocity.py) |
| 读取八路超声波测距数据 | `example_ultrasonic_radar` | [C++](example/C++/chassis_example/example_ultrasonic_radar.cpp) · [Python](example/Python/chassis_example/example_ultrasonic_radar.py) | [C++](example/Ros2_C++/chassis_example/example_ultrasonic_radar.cpp) · [Python](example/Ros2_Python/chassis_example/example_ultrasonic_radar.py) |
| 接收激光雷达原始点云 | `example_lidar_point_cloud` | [Python](example/Python/chassis_example/example_lidar_point_cloud.py) | [C++](example/Ros2_C++/chassis_example/example_lidar_point_cloud.cpp) · [Python](example/Ros2_Python/chassis_example/example_lidar_point_cloud.py) |
| 管理上下电、故障、急停和 DDS 域号 | `example_manager` | [C++](example/C++/chassis_example/example_manager.cpp) · [Python](example/Python/chassis_example/example_manager.py) | [C++](example/Ros2_C++/chassis_example/example_manager.cpp) · [Python](example/Ros2_Python/chassis_example/example_manager.py) |
| 用键盘控制底盘运动 | `example_keyboard_control` | [C++](example/C++/chassis_example/example_keyboard_control.cpp) · [Python](example/Python/chassis_example/example_keyboard_control.py) | [C++](example/Ros2_C++/chassis_example/example_keyboard_control.cpp) · [Python](example/Ros2_Python/chassis_example/example_keyboard_control.py) |
| 演示三种底盘速度控制方式 | `example_motion_control` | [C++](example/C++/chassis_example/example_motion_control.cpp) · [Python](example/Python/chassis_example/example_motion_control.py) | [C++](example/Ros2_C++/chassis_example/example_motion_control.cpp) · [Python](example/Ros2_Python/chassis_example/example_motion_control.py) |
| 设置速度限制并控制底盘平移 | `example_speed_translate` | [C++](example/C++/chassis_example/example_speed_translate.cpp) · [Python](example/Python/chassis_example/example_speed_translate.py) | [C++](example/Ros2_C++/chassis_example/example_speed_translate.cpp) · [Python](example/Ros2_Python/chassis_example/example_speed_translate.py) |
| 控制阿克曼底盘速度 | `example_speed_ackermann` | [C++](example/C++/chassis_example/example_speed_ackermann.cpp) · [Python](example/Python/chassis_example/example_speed_ackermann.py) | [C++](example/Ros2_C++/chassis_example/example_speed_ackermann.cpp) · [Python](example/Ros2_Python/chassis_example/example_speed_ackermann.py) |
| 控制全向底盘速度 | `example_speed_holonomic` | [C++](example/C++/chassis_example/example_speed_holonomic.cpp) · [Python](example/Python/chassis_example/example_speed_holonomic.py) | [C++](example/Ros2_C++/chassis_example/example_speed_holonomic.cpp) · [Python](example/Ros2_Python/chassis_example/example_speed_holonomic.py) |
| 建图、保存地图和定位 | `example_slam` | [C++](example/C++/chassis_example/example_slam.cpp) · [Python](example/Python/chassis_example/example_slam.py) | [C++](example/Ros2_C++/chassis_example/example_slam.cpp) · [Python](example/Ros2_Python/chassis_example/example_slam.py) |
| 在地图中导航到目标位姿 | `example_navigation` | [C++](example/C++/chassis_example/example_navigation.cpp) · [Python](example/Python/chassis_example/example_navigation.py) | [C++](example/Ros2_C++/chassis_example/example_navigation.cpp) · [Python](example/Ros2_Python/chassis_example/example_navigation.py) |
| 加载地图，等待定位成功后导航 | `example_localization_navigation` | [C++](example/C++/chassis_example/example_localization_navigation.cpp) · [Python](example/Python/chassis_example/example_localization_navigation.py) | [C++](example/Ros2_C++/chassis_example/example_localization_navigation.cpp) · [Python](example/Ros2_Python/chassis_example/example_localization_navigation.py) |
| 启动、查询或取消自动回充 | `example_docking_session` | [C++](example/C++/chassis_example/example_docking_session.cpp) · [Python](example/Python/chassis_example/example_docking_session.py) | [C++](example/Ros2_C++/chassis_example/example_docking_session.cpp) · [Python](example/Ros2_Python/chassis_example/example_docking_session.py) |

## 文档中心

| 文档 | 内容 |
|---|---|
| [机械臂快速开发指南](docs/机械臂快速开发指南.md) | 查询机器人 ID、读取关节状态、创建独立 C++ 工程 |
| [底盘快速开发指南](docs/底盘快速开发指南.md) | 查询底盘 ID、读取状态、创建独立 C++ 工程、使用键盘控制和导航示例 |
| [MODI SDK C++ 接口文档](docs/MODI%20SDK%20C++%20接口文档.md) | API 参数、返回值、单位、数据结构、故障码和全部实时话题 |
| [MODI SDK Python 接口文档](docs/MODI%20SDK%20Python%20接口文档.md) | Python 方法签名、返回值、枚举和点云回调 |
| [MODI SDK ROS 2 接口文档](docs/MODI%20SDK%20ROS%202%20接口文档.md) | Topic 与 Service 名称、类型、请求与响应字段 |
| [MODI SDK 错误码说明](docs/MODI%20SDK%20错误码说明.md) | 操作错误码和设备诊断码的名称、含义及排查或恢复建议 |

## 发布包结构

```text
modi_sdk_<版本>_linux_<架构>_<发布标识>/
├── README.md                  # SDK 总览和文档入口
├── docs/                      # 用户文档和错误码说明
├── example/                   # C++、Python 和 ROS 2 示例
├── include/                    # SDK 和依赖的公开头文件
├── lib/                        # SDK、DDS 和运行依赖库
├── python/                     # 对应架构的 cp310、cp311、cp312、cp313 wheel
├── share/                      # CMake 配置与运行时资源
├── setup.bash                  # 按机器人 ID 查询设备并配置单播
├── local_setup.bash
├── version
└── CHANGELOG.md
```

## 使用提示

- SDK 与 `modi_system` 应使用兼容版本，并保持 DDS Domain ID 一致。
- 实时回调中不要执行文件 I/O、终端输出、服务调用或其他阻塞操作。
- 切换机型后，请重新核对关节和末端的数量与排列顺序。
- 退出控制程序前，请停止运动、下电并断开客户端连接。
- 设备故障、急停或通信异常时，不要继续发送运动目标。

## 问题反馈

如需反馈问题，请在 [Issues](https://github.com/modi-robot/modi_sdk/issues) 页面提交以下信息。

- SDK 与 `modi_system` 版本
- 发布包完整文件名及系统架构
- Linux 发行版和内核版本
- DDS Domain ID 与网络环境
- 可复现步骤、完整错误输出和相关日志
