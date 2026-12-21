# ROS 2 Python 示例

使用 `rclpy` 和配套的 `modi_system_msgs`，无需安装 Python SDK。14 个双臂示例与 C++ 同名，详见[逐项功能、参数及执行条件](../Ros2_C++/README.md#双臂示例)。服务定义更新后请重新编译并加载消息包。

源码工作空间请先按 [SDK README](../../README.md#从源码构建时启用单播入口) 安装一次 colcon 扩展并编译。
启动 `modi_system` 后，在工作空间根目录执行

```bash
source install/setup.bash robot_id
```

<sub>将 `robot_id` 换成控制器配置中的 `system.robot_id`，每个新终端执行一次。</sub>

成功后进入 `src/modi_client/modi_sdk/example/Ros2_Python`。使用发布包时，在解压根目录执行
`source ./setup.bash robot_id`，成功后进入 `example/Ros2_Python`。
脚本设置域号和单播配置。请在示例目录选择一条只读命令，传入同一个机器人 ID。

```bash
python3 dual_arm_example/example_robot_model.py "$MODI_ROBOT_ID"
python3 dual_arm_example/example_algorithm.py "$MODI_ROBOT_ID"
python3 dual_arm_example/example_robot_state.py "$MODI_ROBOT_ID" --full
python3 dual_arm_example/example_rt_topic.py "$MODI_ROBOT_ID" --once
python3 dual_arm_example/example_robot_state.py "$MODI_ROBOT_ID"
python3 dual_arm_example/example_tool_gripper.py "$MODI_ROBOT_ID"
python3 dual_arm_example/example_joint_emcy.py "$MODI_ROBOT_ID"
```

底盘示例在新终端中加载普通 ROS 2 和消息包环境，按实际配置指定底盘 ID 和域号。

```bash
source /opt/ros/humble/setup.bash
source ~/hao/install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
chassis_id=modi_demo_chassis
python3 chassis_example/example_battery_state.py "$chassis_id" --domain-id 0
python3 chassis_example/example_base_velocity.py "$chassis_id" --domain-id 0
```

命令格式为 `python3 dual_arm_example/example_示例名.py 机器人编号 [选项]`。省略域号时使用 `ROS_DOMAIN_ID`。运动、辨识、设置基座位姿等需要 `--execute`，执行前请核对预设动作、工作空间和急停条件。`--once` 仍会执行预备动作。

`robot_state` 默认读取一帧关节位置，`--full` 持续查询完整状态。原有的关节位置、夹爪、紧急报文、电量和底盘速度订阅默认等待首帧 5 秒，可用 `--timeout` 调整。话题含义见[原有订阅示例](../Ros2_C++/README.md#原有订阅示例)。

## 原始雷达点云

需要已安装含 `LidarPointCloud` 的同版本 `modi_system_msgs`。加载上方环境后运行：

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
chassis_id=modi_demo_chassis
python3 chassis_example/example_lidar_point_cloud.py "$chassis_id" --domain-id 0 --timeout 5
```

示例持续订阅 `/<chassis_id>/Chassis/State/LidarPointCloud`，使用自定义类型
`modi_system_msgs/msg/LidarPointCloud`，QoS 为 Best Effort、Volatile、深度 1。
`--domain-id` 须与控制器一致，省略时使用 `ROS_DOMAIN_ID`；`--timeout` 是首条消息等待时间，
须为有限正数，默认 5 秒。首条消息超时返回 1；收到后持续等待新数据，按 Ctrl+C 退出。

`message.frames` 为单雷达一项或双雷达前、后两项；每项的 `timestamp_ns` 是 UTC 纳秒，
`frame_id` 是设备自身坐标系。`frame.points` 中每个点提供米制 `x/y/z`、回波 `intensity`
和相对帧时间戳的 `offset_ms`（毫秒）。两槽时间可以不同，零时间戳的空槽按原样显示。

回调每秒最多打印一次槽位、时间戳、点数及首点五字段；完整数据仍可直接遍历，
程序不额外复制或积累历史点云。首帧后若话题没有新消息，会继续等待且不重复打印缓存数据。
仅一路雷达更新时仍接收完整双槽快照，另一路可能保留旧时间戳，应按各槽源时间判断新旧。
