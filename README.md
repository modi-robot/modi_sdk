<p align="center">
  <img src="docs/pics/modi.png" alt="MODI" width="300">
</p>

<h1 align="center">MODI SDK</h1>

<p align="center">
  面向 MODI 机器人系统的 Linux C++ 开发套件
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Release-v0.0.1-2f80ed" alt="Release v0.0.1">
  <img src="https://img.shields.io/badge/Platform-Linux-fcc624?logo=linux&logoColor=black" alt="Linux">
  <img src="https://img.shields.io/badge/Arch-x86__64%20%7C%20ARM64-5c6bc0" alt="x86_64 and ARM64">
  <img src="https://img.shields.io/badge/C%2B%2B-17-00599c?logo=c%2B%2B" alt="C++17">
  <img src="https://img.shields.io/badge/DDS-Fast%20DDS-0082c9" alt="Fast DDS">
</p>

<p align="center">
  <a href="https://github.com/modi-robot/modi_sdk/releases"><strong>下载 SDK</strong></a>
  ·
  <a href="docs/MODI%20SDK%20使用说明.md"><strong>使用说明</strong></a>
  ·
  <a href="docs/MODI%20SDK%20快速开发指南.md"><strong>快速开发</strong></a>
  ·
  <a href="docs/MODI%20SDK%20接口文档.md"><strong>接口文档</strong></a>
  ·
  <a href="docs/MODI%20SDK%20错误码说明.md"><strong>错误码</strong></a>
  ·
  <a href="docs/相机接口.md"><strong>相机接口</strong></a>
  ·
  <a href="example"><strong>示例代码</strong></a>
</p>

---

MODI SDK 通过 Fast DDS 与 `modi_system` 通信，为 MODI 机器人应用提供统一的
C++ 接口。SDK 支持机械臂、双臂和移动底盘，可用于模型查询、状态读取、运动控制、
力控制、运动学与动力学计算、设备管理、数字 IO 和末端执行器控制。

正式发布包包含预编译动态库、公开头文件、CMake 配置、运行依赖、示例源码和用户文档。
下载对应架构的发布包即可开发，客户端编译和运行 SDK 程序无需安装 ROS 2。

## 主要功能

| 功能 | 说明 |
|---|---|
| 机器人模型 | 查询关节、末端、自由度、限位、工具、负载和安装位姿 |
| 状态读取 | 获取关节位置、速度、加速度、力矩、电流、电压、温度和故障状态 |
| 运动控制 | 支持关节、直线、位姿、圆弧、速度和周期伺服控制 |
| 力控制 | 支持笛卡尔/关节导纳与阻抗控制、目标力和参数配置 |
| 算法接口 | 提供正逆运动学、逆动力学、任务权重和负载标定 |
| 设备管理 | 提供上下电、抱闸、故障清除、急停和状态机查询 |
| 末端与 IO | 支持数字 IO 和工具板 EG2 夹爪 |
| 移动底盘 | 支持底盘模型、状态、速度、位姿运动和安全管理 |
| 实时话题 | 提供固定周期的实时订阅与发布回调 |

## 支持环境

| 项目 | 要求 |
|---|---|
| 操作系统 | Linux，推荐 Ubuntu 22.04 |
| 处理器架构 | x86_64、ARM64（aarch64） |
| 编译器 | 支持 C++17 的 GCC 或 Clang |
| 构建工具 | CMake 3.16 或更高版本 |
| 服务端 | 与 SDK 版本兼容的 `modi_system` |
| 通信 | Fast DDS；两端 Domain ID、消息和 QoS 配置必须兼容 |

以上要求适用于 SDK 发布包。MODI 工作空间的源码构建继续使用 ROS 2 和 colcon。

## 下载 SDK

前往 **[GitHub Releases](https://github.com/modi-robot/modi_sdk/releases)** 下载与目标机器
架构匹配的发布包。

文件名格式：

```text
modi_sdk_<版本>_<平台>_<架构>_<Git短提交>.zip
```

例如：

```text
modi_sdk_0.0.1_linux_x86_64_a1b2c3d.zip
modi_sdk_0.0.1_linux_arm64_a1b2c3d.zip
```

查看目标机器架构：

```bash
uname -m
```

## 快速开始

### 1. 安装基础环境

推荐使用 Ubuntu 22.04。编译示例需要安装以下工具：

```bash
sudo apt update
sudo apt install -y build-essential cmake unzip python3 iproute2
```

### 2. 选择机器人

先启动控制器上的 `modi_system`。C++ SDK、Python SDK 和原生 ROS 2 都在已编译的工作空间根目录执行

```bash
source install/setup.bash robot_id
```

<sub>将 `robot_id` 换成控制器配置中的 `system.robot_id`，每个新终端执行一次。</sub>

首次从源码构建请先完成下方的[单播入口配置](#从源码构建时启用单播入口)。

使用 SDK 发布包时，脚本直接位于解压目录。下载目录中只有一个 SDK 压缩包时可执行

```bash
unzip modi_sdk_*_linux_*.zip
cd modi_sdk_*_linux_*/
source ./setup.bash robot_id
```

<sub>将 `robot_id` 换成控制器配置中的 `system.robot_id`，每个新终端执行一次。</sub>

加载成功后，`MODI_ROBOT_ID` 和 `ROS_DOMAIN_ID` 分别保存目标 ID 和域号。
若检测到多个同名 System，终端会打印冲突地址并拒绝连接。**加载失败时请停止操作**，当前终端可能仍保留上一次的目标。

### 3. 读取机械臂状态

在已编译的开发工作空间中运行

```bash
ros2 run modi_sdk dual_arm_example_robot_state "$MODI_ROBOT_ID"
```

在 SDK 发布包根目录中编译并运行

```bash
cmake -S example -B build/example -DCMAKE_BUILD_TYPE=Release
cmake --build build/example --parallel "$(nproc)"
./build/example/dual_arm_example_robot_state "$MODI_ROBOT_ID"
```

此 C++ 示例只接收机器人 ID，默认域号为 `0`。若 `ROS_DOMAIN_ID` 非零，需先在示例中设置 `config.domain_id` 并重新编译。
SDK 程序仍通过 `RobotClient::Config` 指定目标和域号。原生 ROS 2 节点直接使用脚本配置的单播地址和域号。

### 4. 连接设置

网络禁止广播或需要跨网段时，在 `source` **之前**执行
`export MODI_DDS_TARGET_IP=192.168.3.75`，将地址换成控制器的实际 IPv4 地址。
恢复自动查询时执行 `unset MODI_DDS_TARGET_IP` 并重新加载环境。

自动查询先走本机回环。远程连接时，SDK 向各直连网段发送 UDP 6767 查询，仅接受目标 ID 和域号
匹配的回复，优先选控制器的 `eth0`。同一轮发现多台匹配的控制器会拒绝连接。地址查询用于定位设备，
不能代替身份认证或网络访问控制。防火墙需放行查询和 DDS 单播，System 的单播发现端口从
`7402 + 250 × Domain ID` 到 `7409 + 250 × Domain ID` 中选择。建立连接后，如果控制器 IP 或网卡
发生变化，请重新创建客户端。

**原生 ROS 2** 需要 ROS 2 和配套消息包。完成第 2 步后，可在同一终端查看话题。

```bash
ros2 topic list --no-daemon --spin-time 2
```

指定 ID 时，发布包会在检测到本机已安装且尚未加载 ROS 2 Humble 时尝试加载它。
其他 ROS 2 环境请事先加载。切换机器人后请重新启动使用该配置的节点。

**离线编译、旧版 System 和底盘** 可在新终端省略 `source` 后的机器人 ID，只加载环境，跳过设备查询。
连接仅支持组播的旧 System 时，在运行 SDK 客户端前执行 `export MODI_DDS_MODE=multicast`。
以 `chassis_` 开头的底盘 ID 默认使用组播，其他自定义底盘 ID 也需显式设置组播模式。
恢复单播时执行 `unset MODI_DDS_MODE`。原生 ROS 2 连接组播设备时需手动指定设备域号。

### 从源码构建时启用单播入口

使用 SDK 发布包可跳过本节。源码开发者在运行 colcon 的 Python 环境中安装一次扩展。
以下命令在工作空间根目录执行，需要已安装 ROS 2、colcon、pip 和 wheel。

```bash
python3 -m pip install --user --no-index --no-build-isolation --no-deps ./src/modi_client/modi_sdk/colcon
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-up-to modi_sdk --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

扩展在构建时把单播配置写入 `install/setup.bash`，支持隔离安装和合并安装。
未安装扩展时，colcon 生成的根脚本只加载常规环境，传入机器人 ID 不会配置单播。
编译后，C++、Python 和原生 ROS 2 都在工作空间根目录执行

```bash
source install/setup.bash robot_id
```

<sub>将 `robot_id` 换成控制器配置中的 `system.robot_id`，每个新终端执行一次。</sub>

加载成功后，可查看目标 ID 和域号。

```bash
echo "$MODI_ROBOT_ID $ROS_DOMAIN_ID"
```

## 示例中心

| 目录/程序 | 内容 |
|---|---|
| [`example/C++/dual_arm_example`](example/C++/dual_arm_example) | 双臂模型、状态、运动、算法和实时话题示例 |
| [`example/C++/dual_arm_example/example_follow_joint.cpp`](example/C++/dual_arm_example/example_follow_joint.cpp) | MoveJoint 到预设双臂关节位置后，以 10 Hz 采样中心附近随机笛卡尔目标，经 IK 下发 FollowJoint |
| [`example/C++/dual_arm_example/example_follow_pose.cpp`](example/C++/dual_arm_example/example_follow_pose.cpp) | MoveJoint 到相同预设关节后，以 10 Hz 直接下发随机 xyzRPY 给 FollowPose，由 WBC 内部求 IK |
| [`example/C++/dual_arm_example/example_servo_joint.cpp`](example/C++/dual_arm_example/example_servo_joint.cpp) | 双臂全部被控关节 MoveJoint 回零后，以 5 ms 周期、0.01° 步进在 ±30° 间循环 |
| [`example/C++/chassis_example`](example/C++/chassis_example) | 底盘上电、速度控制、状态读取、停止和下电示例 |
| [`example/Python`](example/Python) | 用 Python SDK 读取双臂和底盘状态，演示关节运动、控制参数和夹爪反馈 |
| [`example/Ros2_C++`](example/Ros2_C++) | 用 rclcpp 运行 14 个双臂示例，另含夹爪、关节紧急报文和 3 个底盘订阅示例 |
| [`example/Ros2_Python`](example/Ros2_Python) | 用 rclpy 运行 14 个双臂示例，另含夹爪、关节紧急报文和 3 个底盘订阅示例 |

编译 `example/` 时，CMake 会检测 ROS 2、`rclcpp` 和 `modi_system_msgs`，依赖齐全才编译原生 ROS 2 C++ 示例。
需要配套的双臂服务定义。运动和参数写入须显式传入 `--execute`。
可用 `-DMODI_SDK_BUILD_ROS2_EXAMPLES=OFF` 跳过。ROS 2 Python 示例直接运行，需要 `rclpy` 和对应消息包。
普通 SDK 发布包的使用流程不变。

运动控制示例会驱动真实设备。首次运行前应阅读源码，降低目标位置、速度和加速度，
确认机器人固定可靠、运动区域安全并且急停可用。

FollowJoint 示例先等待 MoveJoint 到预设初始关节，再记录双臂当前末端位姿作为固定中心。
循环在世界坐标 xyz 各 ±5 cm、RPY 各 ±15° 内独立采样，使用当前实测关节作为 IK 参考，
求解成功且关节解在安全限位内时下发 FollowJoint；无解目标跳过，Ctrl+C 调用 StopMotion。
FollowJoint 与 MoveJoint 共用按臂后台调度；重规划期间保持最后位置输出，完成后恢复采样。
连续 Follow 的规划起点继承最近指令的关节位置、速度和加速度，不预先 StopMotion 或 Reset；
后台保持期间的实际速度、加速度连续性不作保证。
`Motion()->FollowPose(target_poses, velocity, acceleration)` 可直接提交世界坐标系
`xyzRPY` 目标，位置单位 m，姿态单位 rad，目标顺序与末端列表一致。
WBC 以最近输出的关节指令为 IK 参考，复用支持臂角搜索的后台求解器，成功后
调用 FollowJoint；速度和加速度仍为关节上限（rad/s、rad/s²），默认 0.1、0.5。
IK 或规划失败时返回错误并保留原轨迹；末端路径不保证为笛卡尔直线。
目标循环频率为 10 Hz，每秒打印实际循环频率、接受/跳过次数和周期超时次数；不补发积压周期。
需要配套使用后台 IK 查询版本的服务端，求解过程不暂停 WBC，也不重置正在执行的轨迹。
后台普通 CCS IK 在 A/B 分支无解或解的关节限位余量不足 3° 时补充搜索其他臂角，
普通解与搜索解均保留原约束及至少 3° 关节限位余量；
几何不可达或有限采样仍无解的目标继续跳过。
运行前手动上电、退出拖动并结束已有运动。

```bash
./build/example/dual_arm_example_follow_joint "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
```

FollowPose 示例沿用相同初始关节、固定中心和随机范围，直接调用 FollowPose，
客户端不调用 SolveIkPos，也不逐周期读取参考关节。IK 无解或轨迹规划失败计为跳过，
其他服务错误结束循环；每秒打印实际频率、接受/跳过次数、周期超时和最近返回码。
Ctrl+C 调用 StopMotion；后台重规划期间保持最后位置输出，末端路径不保证为直线。

```bash
./build/example/dual_arm_example_follow_pose "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
```

## 文档中心

| 文档 | 内容 |
|---|---|
| [MODI SDK 使用说明](docs/MODI%20SDK%20使用说明.md) | 发布包获取、环境加载、示例编译运行、数据约定和常见问题 |
| [MODI SDK 快速开发指南](docs/MODI%20SDK%20快速开发指南.md) | 从零创建用户工程，完成状态读取、关节运动、实时订阅和底盘控制 |
| [MODI SDK 接口文档](docs/MODI%20SDK%20接口文档.md) | API 参数、返回值、单位、数据结构、故障码和全部实时话题 |
| [MODI SDK 错误码说明](docs/MODI%20SDK%20错误码说明.md) | 操作错误码和设备诊断码的名称、含义及排查或恢复建议 |
| [底盘 SDK 示例](docs/%E5%BA%95%E7%9B%98%20SDK%20%E7%A4%BA%E4%BE%8B.md) | 移动底盘示例的编译、运行和安全说明 |

## 发布包结构

```text
modi_sdk_<版本>_<平台>_<架构>_<Git短提交>/
├── README.md                  # SDK 总览和文档入口
├── docs/                      # 用户文档和自动生成的错误码说明
├── example/                   # 可独立编译的示例源码
├── include/                    # SDK 和依赖的公开头文件
├── lib/                        # SDK、DDS 和运行依赖库
├── share/                      # CMake 配置与运行时资源
├── setup.bash                  # 按机器人 ID 查询设备并配置单播
├── local_setup.bash
├── version
└── CHANGELOG.md
```

## 使用提示

- SDK 与 `modi_system` 应使用兼容版本，并保持 DDS Domain ID 一致。
- 实时回调中不要执行文件 I/O、终端输出、服务调用或其他阻塞操作。
- 关节和末端数组的顺序应通过模型接口确认，不要硬编码与机型相关的数组长度。
- 控制程序退出前应主动停止运动、下电并调用 `RobotClient::Stop()`。
- 设备故障、急停或通信异常时，不要继续发送运动目标。

## 问题反馈

使用中发现问题时，请在 [Issues](https://github.com/modi-robot/modi_sdk/issues) 页面提交，
并尽量提供：

- SDK 与 `modi_system` 版本
- 发布包完整文件名及系统架构
- Linux 发行版和内核版本
- DDS Domain ID 与网络环境
- 可复现步骤、完整错误输出和相关日志
