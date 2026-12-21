# MODI SDK Python 示例

首次构建请按 [SDK README](../../README.md#从源码构建时启用单播入口) 安装 colcon 扩展。
启动 `modi_system` 后，在已编译的工作空间根目录执行

```bash
source install/setup.bash robot_id
```

<sub>将 `robot_id` 换成控制器配置中的 `system.robot_id`，每个新终端执行一次。</sub>

加载成功后，进入 `src/modi_client/modi_sdk/example/Python`。使用发布包时，在解压根目录执行
`source ./setup.bash robot_id`，成功后进入 `example/Python`。若加载失败，请勿继续运行示例。

将 Python 扩展的安装路径换成实际路径，然后执行

```bash
export PYTHONPATH="/path/to/python/install/lib/python3.10/site-packages${PYTHONPATH:+:$PYTHONPATH}"
python3 -c 'import modi_sdk'
```

Python 扩展是独立的 CMake 项目，主 C++ SDK 的编译不会自动安装它。若尚未构建，
先安装 Python 3.10 开发文件、pybind11 和与 libclang 版本匹配的 Clang Python 绑定，
加载已安装的 C++ SDK 环境后，在本目录执行：

```bash
cmake -S ../../python -B /tmp/modi-sdk-python-build \
  -DPython_EXECUTABLE=/usr/bin/python3 \
  -DCMAKE_INSTALL_PREFIX=/path/to/python/install
cmake --build /tmp/modi-sdk-python-build --parallel 2
cmake --install /tmp/modi-sdk-python-build
```

Clang 不在默认搜索路径时，可通过 `MODI_SDK_CLANG_PYTHON_PATH`、
`MODI_SDK_LIBCLANG` 和 `MODI_SDK_CLANG_RESOURCE_DIR` 指定匹配的组件。
交叉编译时还须使用 ARM64 工具链及目标 Python 开发文件，部署对应架构的扩展。

## 双臂

示例复用加载时查询到的机器人 ID 和域号。

```bash
python3 dual_arm_example/example_robot_state.py "$MODI_ROBOT_ID" --domain-id "$ROS_DOMAIN_ID"
python3 dual_arm_example/example_joint_control_params.py "$MODI_ROBOT_ID" L_joint1 --domain-id "$ROS_DOMAIN_ID"
python3 dual_arm_example/example_tool_gripper.py "$MODI_ROBOT_ID" --domain-id "$ROS_DOMAIN_ID"
```

- 读状态时打印机械臂名、整机和安全状态，以及按 SDK 顺序排列的关节实际角度。
- 关节控制参数保留协议原始值。将 `L_joint1` 换成目标模型里的实际关节名称。
- 夹爪示例可用 `--arm` 只读一侧，参数使用状态示例打印出来的臂名。

## 预览和发送关节目标

把 `TARGET_DEG` 设置成按模型关节顺序排列的目标角度数组，单臂和双臂都需要提供各自模型的完整关节目标。可先用 `--help` 查看参数。

```bash
# 双臂十四轴预览示例，按实际目标修改数组。
TARGET_DEG=(0 0 0 0 0 0 0 0 0 0 0 0 0 0)
python3 dual_arm_example/example_move_joint.py "$MODI_ROBOT_ID" --domain-id "$ROS_DOMAIN_ID" --target-deg "${TARGET_DEG[@]}"
```

预览会打印各关节的实际角度和目标角度。确认目标和现场条件后加 `--execute` 发送。
脚本使用当前伺服状态，发送成功表示 System 已受理。实际到位可用状态示例查看。

## 底盘

底盘沿用组播。请在新终端中加载 SDK 环境时省略机器人 ID，并按上文设置 `PYTHONPATH`。
将 `CHASSIS_ID` 设为底盘 System 配置里的 `chassis_id`。三个示例依次读取模型、
底盘状态和轮组反馈、电池状态。

```bash
CHASSIS_ID=你的_chassis_id
python3 chassis_example/example_robot_model.py "$CHASSIS_ID"
python3 chassis_example/example_robot_state.py "$CHASSIS_ID"
python3 chassis_example/example_battery_state.py "$CHASSIS_ID"
```

### 原始点云

使用同一个 `RobotClient`，在 `start()` 前调用
`register_lidar_point_cloud(callback)`，成功返回 `0`。底层复用 C++ SDK，
根据 `target_robot_id` 订阅 `/Chassis/State/LidarPointCloud` 对应的底盘话题，
仅在收到新消息时调用 Python 回调。

```bash
python3 chassis_example/example_lidar_point_cloud.py "$CHASSIS_ID" --domain-id 0 --timeout 5
```

示例持续接收，按 Ctrl+C 退出；`--timeout` 只限制首条消息的等待时间。
每秒最多打印一次各雷达的坐标系、源时间戳和点数，接收的数据仍是完整点云。

回调接收独立只读的 `LidarPointCloud` 快照。`cloud.frames` 包含各雷达帧，
单雷达一项，双雷达按前、后排列；两路可以有不同的时间戳。
每帧提供 `timestamp_ns`（UTC 纳秒）、`frame_id` 和 `points`。
点的字段为 `x/y/z`（m）、`intensity` 和 `offset_ms`（相对帧起点的毫秒偏移）。
帧和点序列支持 `len()`、正负索引和遍历，按需访问，不自动展开为整片 Python 列表；
保留的帧、点或序列在回调结束和客户端停止后仍然有效。

回调运行在 SDK 线程，应只做轻量处理，耗时算法交给用户工作线程。
由主线程在 `finally` 中调用 `client.stop()`，不要在点云回调内停止客户端，
也避免回调持有客户端形成引用环。回调抛出的 Python 异常会输出到标准错误，
后续新消息仍可触发回调。
