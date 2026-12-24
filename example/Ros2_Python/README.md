# ROS 2 Python 示例

示例使用 `rclpy` 和发布包中的 `modi_system_msgs`。在[发布包根目录](../../README.md#下载-sdk-包)打开 Bash。
每个示例的前两个参数依次是设备 ID 和 DDS 域号（`0`～`232`）。程序用设备 ID 设置 ROS 2 命名空间，其他选项放在域号后。
话题、服务路径和消息字段见 [ROS 2 接口文档](../../docs/MODI%20SDK%20ROS%202%20接口文档.md)。

无需安装 `py_modi_sdk`。C++ 和 Python 版本使用相同的示例名，详见[双臂示例选项](../Ros2_C++/README.md#双臂示例)、[底盘示例选项](../Ros2_C++/README.md#底盘示例)和[订阅话题](../Ros2_C++/README.md#原有订阅示例)。

## 读取双臂状态

将 `robot_id` 换成[在 MODI Scope 中读取的机器人 ID](../../docs/机械臂快速开发指南.md#获取机器人-id-和-dds-域号)。
加载成功后，核对设备 ID 和域号。加载失败时请停止操作，排查连接问题后再重试。

```bash
source /opt/ros/humble/setup.bash
source ./setup.bash robot_id && echo "$MODI_ROBOT_ID $ROS_DOMAIN_ID"
```

在同一终端选择一条只读命令。

```bash
python3 example/Ros2_Python/dual_arm_example/example_robot_state.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
python3 example/Ros2_Python/dual_arm_example/example_robot_state.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID" --full
python3 example/Ros2_Python/dual_arm_example/example_robot_model.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
python3 example/Ros2_Python/dual_arm_example/example_algorithm.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
python3 example/Ros2_Python/dual_arm_example/example_rt_topic.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID" --once
python3 example/Ros2_Python/dual_arm_example/example_tool_gripper.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
python3 example/Ros2_Python/dual_arm_example/example_joint_emcy.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
```

**运动、辨识和参数设置示例启动后可能直接驱动双臂或修改配置。** 运行前核对目标设备、预设动作、工作空间和急停条件。
`rt_topic` 默认会驱动双臂，加 `--once` 只读一次，加 `--read-only` 持续只读。其他运动示例的 `--once` 仍会执行预备动作。

`robot_state` 默认读取一帧关节位置，`--full` 持续查询完整状态。关节位置、夹爪、紧急报文、电量和底盘速度订阅默认等待首帧 5 秒，可用 `--timeout` 调整。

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
python3 example/Ros2_Python/chassis_example/example_robot_model.py "$CHASSIS_ID" "$ROS_DOMAIN_ID"
python3 example/Ros2_Python/chassis_example/example_robot_state.py "$CHASSIS_ID" "$ROS_DOMAIN_ID"
python3 example/Ros2_Python/chassis_example/example_ultrasonic_radar.py "$CHASSIS_ID" "$ROS_DOMAIN_ID"
python3 example/Ros2_Python/chassis_example/example_battery_state.py "$CHASSIS_ID" "$ROS_DOMAIN_ID"
python3 example/Ros2_Python/chassis_example/example_base_velocity.py "$CHASSIS_ID" "$ROS_DOMAIN_ID"
```

**管理和运动示例会改变设备状态或驱动底盘，建图示例会保存地图。** 请先核对[各示例的默认行为](../Ros2_C++/README.md#底盘示例)。

## 原始雷达点云

加载上述底盘环境后，在同一终端运行以下命令。

```bash
python3 example/Ros2_Python/chassis_example/example_lidar_point_cloud.py "$CHASSIS_ID" "$ROS_DOMAIN_ID"
```

示例持续订阅 `/<chassis_id>/Chassis/State/LidarPointCloud`，使用自定义类型
`modi_system_msgs/msg/LidarPointCloud`，QoS 为 Best Effort、Volatile、深度 1。
可选参数 `--timeout` 是首条消息等待时间，
须为有限正数，默认 5 秒。首条消息超时返回 1；收到后持续等待新数据，按 Ctrl+C 退出。

`message.frames` 为单雷达一项或双雷达前、后两项；每项的 `timestamp_ns` 是 UTC 纳秒，
`frame_id` 是设备自身坐标系。`frame.points` 中每个点提供米制 `x/y/z`、回波 `intensity`
和相对帧时间戳的 `offset_ms`（毫秒）。两槽时间可以不同，零时间戳的空槽按原样显示。

回调每秒最多打印一次槽位、时间戳、点数及首点五字段；完整数据仍可直接遍历，
程序不额外复制或积累历史点云。首帧后若话题没有新消息，会继续等待且不重复打印缓存数据。
仅一路雷达更新时仍接收完整双槽快照，另一路可能保留旧时间戳，应按各槽源时间判断新旧。
