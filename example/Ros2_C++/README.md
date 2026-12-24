# ROS 2 C++ 示例

示例使用 `rclcpp` 和发布包中的 `modi_system_msgs`。在[发布包根目录](../../README.md#下载-sdk-包)打开 Bash。
每个示例的前两个参数依次是设备 ID 和 DDS 域号（`0`～`232`）。程序用设备 ID 设置 ROS 2 命名空间，其他选项放在域号后。
话题、服务路径和消息字段见 [ROS 2 接口文档](../../docs/MODI%20SDK%20ROS%202%20接口文档.md)。

## 编译

首次运行时，在解压目录中编译 ROS 2 示例。下例使用 ROS 2 Humble。

```bash
source /opt/ros/humble/setup.bash
source ./setup.bash
cmake -S example/Ros2_C++ -B build/ros2 -DCMAKE_BUILD_TYPE=Release
cmake --build build/ros2 --parallel 2
```

编译需要 ROS 2、`ament_cmake`、中间件和配套版本的消息包。如果消息包中的服务定义与控制器不匹配，CMake 会跳过对应的服务示例。请检查加载的发布包版本。

## 读取双臂状态

将 `robot_id` 换成[在 MODI Scope 中读取的机器人 ID](../../docs/机械臂快速开发指南.md#获取机器人-id-和-dds-域号)。
加载成功后，核对设备 ID 和域号。加载失败时请停止操作，排查连接问题后再重试。

```bash
source /opt/ros/humble/setup.bash
source ./setup.bash robot_id && echo "$MODI_ROBOT_ID $ROS_DOMAIN_ID"
```

在同一终端选择一条只读命令。

```bash
./build/ros2/ros2_dual_arm_example_robot_state "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
./build/ros2/ros2_dual_arm_example_robot_state "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID" --full
./build/ros2/ros2_dual_arm_example_robot_model "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
./build/ros2/ros2_dual_arm_example_algorithm "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
./build/ros2/ros2_dual_arm_example_rt_topic "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID" --once
./build/ros2/ros2_dual_arm_example_tool_gripper "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
./build/ros2/ros2_dual_arm_example_joint_emcy "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
```

**运动、辨识和参数设置示例启动后可能直接驱动双臂或修改配置。** 运行前核对目标设备、预设动作、工作空间和急停条件。
`rt_topic` 默认会驱动双臂，加 `--once` 只读一次，加 `--read-only` 持续只读。其他运动示例的 `--once` 仍会执行预备动作。

## 读取底盘状态

底盘使用组播。请在发布包根目录打开新终端，将 `chassis_001` 和 `0` 换成[从底盘 Scope 读取的 ID 和域号](../../docs/底盘快速开发指南.md#获取底盘-id-和-dds-域号)。

```bash
source /opt/ros/humble/setup.bash
source ./setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
CHASSIS_ID=chassis_001
ROS_DOMAIN_ID=0
```

在同一终端选择一条命令。

```bash
./build/ros2/ros2_chassis_example_robot_model "$CHASSIS_ID" "$ROS_DOMAIN_ID"
./build/ros2/ros2_chassis_example_robot_state "$CHASSIS_ID" "$ROS_DOMAIN_ID"
./build/ros2/ros2_chassis_example_ultrasonic_radar "$CHASSIS_ID" "$ROS_DOMAIN_ID"
./build/ros2/ros2_chassis_example_battery_state "$CHASSIS_ID" "$ROS_DOMAIN_ID"
./build/ros2/ros2_chassis_example_base_velocity "$CHASSIS_ID" "$ROS_DOMAIN_ID"
```

## 双臂示例

| 示例名 | 功能 | 运行选项 |
|---|---|---|
| `robot_model` | 自由度、关节和末端名称、限位、TCP 偏移、控制周期 | 默认工具名为 `<末端名>_tool`，可用 `--tools 工具1 工具2` 按末端顺序指定 |
| `robot_state` | 默认订阅关节位置，完整模式每 500 ms 查询控制模式、关节位置、速度、力矩、末端位姿、力和规划状态 | `--full` |
| `algorithm` | 正解、逆解、静止时的逆动力学 | 只读 |
| `rt_topic` | 汇总控制模式、关节位置、速度、力矩、末端位姿、末端力和规划状态七路话题 | 默认在原位与双臂首轴反向偏移 0.25 rad 的位置之间切换，`--read-only` 持续只读，`--once` 只读一次 |
| `topic_publish` | 向 `Robot/Model/SetFbasePose` 发布两个反向横滚的基座位姿，其他分量置零 | `--once` 仅发送一个 5 秒周期 |
| `motion_control` | 双臂运动到预备关节位置，执行直线和圆弧运动 | 可加 `--once` |
| `move_line_waypoints` | 一次提交六个双臂笛卡尔路点，再回到预备关节位置 | 可加 `--once` 和 `--blend-radius 0.005`，单位 m |
| `move_spline` | 双臂按八组路点执行同步样条运动 | 可加 `--once` 执行一轮 |
| `arm_angle_motion_control` | 末端位姿保持不变，两臂臂角反向变化 | 可加 `--once`。当前 System 仅支持单臂臂角，双臂查询被拒绝时在运动前退出 |
| `follow_joint` | 从预备姿态附近随机取目标位姿，逆解后进行关节跟随 | `--once` 只采样一次 |
| `follow_pose` | 直接对随机目标位姿进行笛卡尔跟随 | `--once` 只采样一次 |
| `servo_joint` | 双臂回零后按 5 ms 目标周期发布关节伺服指令，范围 ±30° | `--once` 在首次非零步进后停止 |
| `impedance_pose_tracking` | 设置笛卡尔阻抗参数，启用力控后用 ServoLine 跟踪位姿，退出时关闭力控 | `--once` 运行一个 6.5 秒周期 |
| `set_installation_position` | 设两臂安装高度 0.5 m、横滚角 90°，再做直线往返 | 可加 `--once`。退出时不恢复原安装参数 |
| `friction_identification` | 启动双臂摩擦辨识，查询进度和结果 | 仅指定 `--write` 时写入摩擦参数和碰撞残差 |

双臂示例不会自动上电。周期为程序的调度目标，实际时序受主机和中间件影响。服务超时后不会自动重发，须先核对设备状态。按 Ctrl+C 退出。

## 底盘示例

C++ 程序名为 `ros2_chassis_example_示例名`，Python 文件名为 `example_示例名.py`。均依次传入底盘 ID 和 DDS 域号。
**管理和运动示例会改变设备状态或驱动底盘，建图示例会保存地图。** 首次连接请使用上面的只读命令。

| 示例名 | 默认行为与可选参数 |
|---|---|
| `robot_model`、`robot_state`、`ultrasonic_radar` | 分别查询模型、状态和超声波距离 |
| `battery_state`、`base_velocity`、`lidar_point_cloud` | 分别订阅电量、速度和原始点云 |
| `manager` | 查询域号并演示清故障、上电和下电。可选 `estop-on`、`estop-off` 或 `set-domain 新域号` |
| `motion_control` | 依次控制平移、阿克曼和全向速度 |
| `speed_translate`、`speed_ackermann`、`speed_holonomic` | 分别执行一种速度控制 |
| `keyboard_control`、`docking_session` | 按终端提示控制行驶或回充。按 Esc 退出键盘控制，按 q 退出回充 |
| `slam` | 默认建图，按 Ctrl+C 保存。可选 `mapping 地图名称` 或 `localization 地图名称` |
| `navigation` | 在当前地图导航至 (0.5 m, 0 m, 0 rad) |
| `localization_navigation` | 加载当前地图、启动定位并导航至地图原点，可追加地图名称 |

## 原有订阅示例

以下话题使用 Best Effort、Volatile、深度 1。C++ 示例每秒最多打印一次。

| 示例 | 命名空间下的相对话题 | 输出 |
|---|---|---|
| robot_state | `Robot/State/JointPositions` | 各关节位置，单位 rad |
| tool_gripper | `Robot/Eef/ToolGripperState` | 各臂开度、温度、状态和设备故障码。读取失败的一侧只显示读取错误码 |
| joint_emcy | `Robot/State/JointEmcyCode` | 按反馈顺序显示十六进制紧急报文码 |
| battery_state | `Chassis/State/BatterySoc` | 按电池 ID 排列的剩余电量百分比 |
| base_velocity | `Chassis/State/BaseVelocity` | 实际线速度 vx、vy（m/s）和角速度 wz（rad/s） |
| lidar_point_cloud | `Chassis/State/LidarPointCloud` | 各雷达的时间戳、坐标系、点数及首点信息 |

## 原始雷达点云

加载上述底盘环境后，在同一终端运行以下命令。

```bash
./build/ros2/ros2_chassis_example_lidar_point_cloud "$CHASSIS_ID" "$ROS_DOMAIN_ID"
```

示例持续订阅 `/<chassis_id>/Chassis/State/LidarPointCloud`，类型为
`modi_system_msgs/msg/LidarPointCloud`，沿用 Best Effort、Volatile、深度 1。
消息中的 `frames` 为单雷达一项或双雷达前、后两项，各帧保留自己的 `frame_id` 和时间戳。
`timestamp_ns` 是 UTC 纳秒；`x/y/z` 是设备自身坐标系下的米制坐标，`intensity` 是回波强度，
`offset_ms` 是点相对该帧时间戳的毫秒偏移。尚无有效数据的槽位时间戳为零且点集为空。

程序持续接收，每秒最多输出一次各槽的时间戳、坐标系、点数及首点五字段；
完整数据可在回调中直接遍历 `message.frames` 和 `frame.points`。
程序不积累历史点云、不额外裁剪或合并，按 Ctrl+C 退出。话题没有新消息时不再打印缓存数据。
仅一路雷达更新时仍接收完整双槽快照，另一路可能保留旧时间戳，应按各槽源时间判断新旧。
