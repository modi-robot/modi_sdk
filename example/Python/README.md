# MODI Python SDK 示例

使用 `py_modi_sdk` 可以读取双臂和底盘状态、查看夹爪反馈、发送关节目标和接收雷达点云。
示例脚本位于 [SDK 发布包](../../README.md#下载-sdk-包) 的 `example/Python/` 目录。
完整列表见[示例中心](../../README.md#示例中心)，方法参数和返回值见 [Python 接口文档](../../docs/MODI%20SDK%20Python%20接口文档.md)。请使用与示例配套的 Python SDK 版本。

## 在 Conda 环境中安装 Python SDK

在 Linux x86_64 或 ARM64 电脑上打开新的 Bash 终端。首次使用时，创建 Conda 环境并从 PyPI 安装 SDK。
下例使用 Python 3.10，也可选择 3.11、3.12 或 3.13。

```bash
conda create -n modi-sdk python=3.10 pip -y
conda activate modi-sdk
pip install py_modi_sdk
python -c 'from py_modi_sdk import RobotClient; print(RobotClient.Config())'
```

打印出配置对象即表示导入成功。检查时无需连接机器人。Python 安装包已包含所需的运行库，无需加载 `setup.bash`。

## 进入示例目录

在 SDK 解压根目录打开 Bash，每次打开新终端后执行以下两步。下方所有命令均在 `example/Python/` 目录运行。

```bash
conda activate modi-sdk
cd example/Python
```

所有示例都按顺序传入设备 ID 和 DDS 域号（`0`～`232`）。其余参数均可选，放在域号之后。

## 双臂

先按[图示在 MODI Scope 中获取机器人 ID 和 DDS 域号](../../docs/机械臂快速开发指南.md#获取机器人-id-和-dds-域号)。
将 `MODI_ROBOT_ID` 设为读取到的 `system.robot_id`，将 `ROS_DOMAIN_ID` 设为「机器人 Domain ID」的读数。
下例使用 DDS 域号 `0`。

```bash
MODI_ROBOT_ID=你的_robot_id
ROS_DOMAIN_ID=0
python dual_arm_example/example_robot_state.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
```

状态示例会打印机械臂名称、整机状态、安全状态和各关节的实际角度。
如果未读取到机械臂列表，请核对机器人 ID 和 DDS 域号，并确认电脑能访问控制器。
确认已连接到目标机器人后，再继续操作。

### 查询关节参数和夹爪反馈

默认读取第一个执行关节的参数。要查看其他关节，可在域号后追加关节名，例如 `L_joint1`。
夹爪示例默认读取两侧反馈，可加 `--arm` 和状态示例打印的臂名来选择一侧。

```bash
python dual_arm_example/example_joint_control_params.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
python dual_arm_example/example_tool_gripper.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
```

### 模型、算法与实时状态

```bash
python dual_arm_example/example_robot_model.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
python dual_arm_example/example_algorithm.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
python dual_arm_example/example_rt_topic.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID" --once
```

**`example_rt_topic.py` 仅传设备 ID 和域号时会驱动双臂。** 加 `--once` 只读一次，加 `--read-only` 持续读取。
其他运动示例的 `--once` 仍会执行运动。样条、路点、跟随、伺服、阻抗和辨识等示例请先核对预设动作与设备状态。Python 循环不保证实时周期。

### 发送关节目标

**运行此示例会直接向机器人发送运动请求。** 默认使用读取到的当前关节位置作为目标，速度为 10°/s，加速度为 20°/s²。
请先确认机器人静止、运动区域安全且急停可用。只查看当前角度和目标时，在域号后加 `--preview`。

```bash
python dual_arm_example/example_move_joint.py "$MODI_ROBOT_ID" "$ROS_DOMAIN_ID"
```

要指定目标，在 `--target-deg` 后按关节顺序填写全部角度（°），用空格分隔。
可用 `--velocity-deg` 和 `--acceleration-deg` 调整速度与加速度。建议先加 `--preview` 核对目标。
脚本沿用当前伺服状态。请求受理后，请再次运行状态示例，确认关节是否到位。

## 底盘

在新终端中[进入示例目录](#进入示例目录)，将 `CHASSIS_ID` 和 `ROS_DOMAIN_ID` 设为[从底盘 Scope 读取的 ID 和 DDS 域号](../../docs/底盘快速开发指南.md#获取底盘-id-和-dds-域号)。
底盘使用组播。若 `chassis_id` 不以 `chassis_` 开头，请先执行 `export MODI_DDS_MODE=multicast`。

以下命令依次读取底盘模型、底盘状态与轮组反馈、电池状态。

```bash
CHASSIS_ID=你的_chassis_id
ROS_DOMAIN_ID=0
python chassis_example/example_robot_model.py "$CHASSIS_ID" "$ROS_DOMAIN_ID"
python chassis_example/example_robot_state.py "$CHASSIS_ID" "$ROS_DOMAIN_ID"
python chassis_example/example_battery_state.py "$CHASSIS_ID" "$ROS_DOMAIN_ID"
```

还可运行 `python chassis_example/example_ultrasonic_radar.py "$CHASSIS_ID" "$ROS_DOMAIN_ID"` 读取超声波距离。

**管理、速度控制、键盘控制、回充和导航示例会改变设备状态或驱动底盘。** 建图示例默认开始建图，按 Ctrl+C 时保存。可在域号后加 `localization 地图名称` 改为加载地图并定位。运行前请核对[底盘示例](../../docs/底盘快速开发指南.md#更多底盘示例)中的行为和目标位置。

### 原始点云

在同一终端运行以下命令，持续接收雷达点云。按 Ctrl+C 退出。

```bash
python chassis_example/example_lidar_point_cloud.py "$CHASSIS_ID" "$ROS_DOMAIN_ID"
```

默认最多等待 5 秒接收首条消息，可加 `--timeout 10` 改为 10 秒。超时后请检查底盘 ID、DDS 域号和控制器运行状态。
收到数据后，示例每秒最多打印一次各雷达的摘要。双雷达按前、后顺序显示。

| 输出字段 | 含义 |
|---|---|
| `frame_id` | 雷达坐标系名称 |
| `timestamp_ns` | 该帧的 UTC 时间戳，单位为纳秒 |
| `points` | 该帧的点数 |
