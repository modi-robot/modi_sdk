# ROS 2 C++ 示例

示例直接使用 `rclcpp` 和 `modi_system_msgs`。双臂示例与 `C++/dual_arm_example` 同名，可按下表选择。无需启动 Scope。仅查看数据时不加 `--execute`。

## 编译

编译 SDK 工作空间或发布包的 `example/` 时，CMake 会自动检测 ROS 2 环境、`ament_cmake`、中间件、`rclcpp` 和 `modi_system_msgs`。缺少依赖会跳过原生示例。要主动跳过，可给 CMake 加上 `-DMODI_SDK_BUILD_ROS2_EXAMPLES=OFF`。

请先编译配套版本的 `modi_system_msgs` 并重新加载工作空间。ROS 2 服务的字段顺序和类型须与 System 的 DDS IDL 一致。旧版单基座消息包仅编译原来的六个订阅示例，不支持 `robot_state --full`。

首次构建请先按 [SDK README](../../README.md#从源码构建时启用单播入口) 安装 colcon 扩展。在工作空间根目录编译

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-up-to modi_sdk --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 运行

启动 `modi_system` 后，在工作空间根目录执行

```bash
source install/setup.bash robot_id
```

<sub>将 `robot_id` 换成控制器配置中的 `system.robot_id`，每个新终端执行一次。</sub>

加载成功后即可使用 `ros2 run`。脚本设置域号和单播配置，`__ns` 使用同一个机器人 ID。

```bash
ros2 run modi_sdk ros2_dual_arm_example_robot_state --ros-args -r __ns:=/"$MODI_ROBOT_ID"
```

也可在 `src/modi_client/modi_sdk/example/Ros2_C++` 中单独构建和运行。
若使用发布包，在解压根目录执行 `source ./setup.bash robot_id`，成功后进入 `example/Ros2_C++`。
以下命令在示例目录执行，编译后选择一条只读命令。

```bash
cmake -S . -B build
cmake --build build -j2

./build/ros2_dual_arm_example_robot_model --ros-args -r __ns:=/"$MODI_ROBOT_ID"
./build/ros2_dual_arm_example_robot_state --full --ros-args -r __ns:=/"$MODI_ROBOT_ID"
./build/ros2_dual_arm_example_algorithm --ros-args -r __ns:=/"$MODI_ROBOT_ID"
./build/ros2_dual_arm_example_rt_topic --once --ros-args -r __ns:=/"$MODI_ROBOT_ID"
./build/ros2_dual_arm_example_robot_state --ros-args -r __ns:=/"$MODI_ROBOT_ID"
./build/ros2_dual_arm_example_tool_gripper --ros-args -r __ns:=/"$MODI_ROBOT_ID"
./build/ros2_dual_arm_example_joint_emcy --ros-args -r __ns:=/"$MODI_ROBOT_ID"
```

底盘使用组播。新开终端进入上述示例目录，加载普通 ROS 2 和消息包环境，按实际配置指定底盘 ID 和域号。

```bash
source /opt/ros/humble/setup.bash
source ~/hao/install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
chassis_id=modi_demo_chassis
./build/ros2_chassis_example_battery_state --ros-args -r __ns:=/"$chassis_id"
./build/ros2_chassis_example_base_velocity --ros-args -r __ns:=/"$chassis_id"
```

从父目录 `example/` 编译时，可执行文件位于 `build/Ros2_C++/`。

## 双臂示例

示例选项放在 `--ros-args` 前面。命令格式为 `./build/ros2_dual_arm_example_示例名 [选项] --ros-args -r __ns:=/机器人编号`。C++ 和 Python 使用相同的示例名和业务选项。

| 示例名 | 功能 | 运行选项 |
|---|---|---|
| `robot_model` | 自由度、关节和末端名称、限位、TCP 偏移、控制周期 | 默认工具名为 `<末端名>_tool`，可用 `--tools 工具1 工具2` 按末端顺序指定 |
| `robot_state` | 默认订阅关节位置，完整模式每 500 ms 查询控制模式、关节位置、速度、力矩、末端位姿、力和规划状态 | `--full` |
| `algorithm` | 正解、逆解、静止时的逆动力学 | 只读 |
| `rt_topic` | 汇总控制模式、关节位置、速度、力矩、末端位姿、末端力和规划状态七路话题 | 默认只读，`--once` 打印一次，`--execute` 在原位和双臂首轴反向偏移 0.25 rad 之间切换 |
| `topic_publish` | 向 `Robot/Model/SetFbasePose` 发布两个反向横滚的基座位姿，其他分量置零 | `--execute`，`--once` 仅发送一个 5 秒周期 |
| `motion_control` | 双臂运动到预备关节位置，执行直线和圆弧运动 | `--execute`，可加 `--once` |
| `move_line_waypoints` | 一次提交六个双臂笛卡尔路点，再回到预备关节位置 | `--execute`，可加 `--once` 和 `--blend-radius 0.005`，单位 m |
| `arm_angle_motion_control` | 末端位姿保持不变，两臂臂角反向变化 | `--execute`，可加 `--once`。当前 System 仅支持单臂臂角，双臂查询被拒绝时在运动前退出 |
| `follow_joint` | 从预备姿态附近随机取目标位姿，逆解后进行关节跟随 | `--execute`，`--once` 只采样一次 |
| `follow_pose` | 直接对随机目标位姿进行笛卡尔跟随 | `--execute`，`--once` 只采样一次 |
| `servo_joint` | 双臂回零后按 5 ms 目标周期发布关节伺服指令，范围 ±30° | `--execute`，`--once` 在首次非零步进后停止 |
| `impedance_pose_tracking` | 设置笛卡尔阻抗参数，启用力控后用 ServoLine 跟踪位姿，退出时关闭力控 | `--execute`，`--once` 运行一个 6.5 秒周期 |
| `set_installation_position` | 设两臂安装高度 0.5 m、横滚角 90°，再做直线往返 | `--execute`，可加 `--once`。退出时不恢复原安装参数 |
| `friction_identification` | 启动双臂摩擦辨识，查询进度和结果 | `--execute`，额外指定 `--write` 才写入摩擦参数和碰撞残差 |

执行前核对双臂顺序、预设姿态和工作空间，确保现场可随时急停。示例不会自动上电。`--once` 仍会执行预备动作。周期为程序的调度目标，实际时序受主机和中间件影响。服务超时后不会自动重发，须先核对设备状态。按 Ctrl+C 退出。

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

同一构建还会生成 `ros2_chassis_example_lidar_point_cloud`。加载上方环境后，将 namespace
替换为实际 `system.chassis_id`：

```bash
./build/ros2_chassis_example_lidar_point_cloud --ros-args -r __ns:=/modi_chassis_id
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
