# MODI SDK Python 接口文档

本文以表格形式说明 `py_modi_sdk` 的公开 Python 接口。方法签名和默认值以发布包配套的 Python SDK 为准。

## 目录

| 章节 | 接口与主题 |
|---|---|
| [1. 通用约定](#1-通用约定) | 模块、返回值、数组顺序和单位 |
| [2. 客户端 RobotClient](#2-robotclient) | [连接配置](#21-config) · [客户端接口](#22-客户端接口) · [实时回调](#23-实时回调接口) |
| [3. 机械臂 RobotApi](#3-robotapi) | [模型](#31-modelapi) · [状态](#32-stateapi) · [运动控制](#33-motionapi) · [力控](#34-forceapi) · [算法](#35-algoapi) · [设备管理](#36-managerapi) · [固件升级](#361-关节与板卡固件升级) · [数字与模拟 IO](#37-ioapi) · [工具板夹爪接口](#38-eefapi) · [摩擦辨识](#39-calibrationapi) |
| [4. 底盘 ChassisApi](#4-chassisapi) | [模型](#41-chassismodelapi) · [状态](#42-chassisstateapi) · [电池查询](#421-电池分项查询) · [超声波雷达](#422-超声波雷达距离查询) · [运动控制](#43-chassismotionapi) · [设备管理与回充](#44-chassismanagerapi) · [建图与定位](#45-chassisslamapi) |
| [5. 数据结构与数值含义](#5-数据结构与数值含义) | [规划状态](#51-plannerstatus) · [控制器类型](#52-controllertype) · [伺服状态](#53-servostate) · [充电状态](#531-chargingstate) · [故障码](#54-faultcode) · [警告码](#55-warningcode) · [系统状态机](#56-系统状态机) · [数据对象](#57-基础结构和数组顺序) · [电池数据](#58-电池分项数据) · [关节控制参数](#59-jointcontrolparam) |
| [6. 实时话题参考](#6-实时话题参考) | [关节状态](#61-关节状态订阅) · [基座位姿](#62-基座位姿发布) · [原始点云](#63-原始点云订阅) |
| [7. 相机 CameraApi](#7-cameraapi) | [图像与传感器](#71-图像与传感器) · [相机数据结构](#72-相机数据结构) · [等待与生命周期](#73-等待与生命周期) |

## 1. 通用约定

| 项目 | 说明 |
|---|---|
| 模块 | `py_modi_sdk`。使用 Python SDK 无需加载 `setup.bash`。 |
| 方法签名 | 按调用顺序列出参数和默认值。参数说明中的类型与参数顺序一致。相同方法名的多行表示不同重载。 |
| 返回元组 | `tuple[int, …]` 的第一项为错误码。仅在错误码为 `0` 时读取后续各项。 |
| 直接返回数据 | 名称、自由度、域号、权重和部分状态查询直接返回数据。列表查询失败时可能返回空列表。 |
| 控制与配置 | 返回的整数为错误码。`0` 表示调用成功或请求已受理，非零值见[错误码说明](MODI%20SDK%20错误码说明.md)。 |
| 数组顺序 | 机械臂按 `get_arm_names()` 的顺序排列，执行关节按 `get_actuator_joint_names()` 的顺序排列。合并返回轮关节和转向关节时，轮关节在前。 |
| 关节单位 | 关节位置、速度、加速度和力矩的单位分别为 rad、rad/s、rad/s² 和 N·m。 |
| 位姿 | `[x, y, z, roll, pitch, yaw]`，前三项为 m，后三项为 rad。 |
| 六维速度 | `[vx, vy, vz, wx, wy, wz]`，前三项为 m/s，后三项为 rad/s。 |
| 六维力 | `[fx, fy, fz, tx, ty, tz]`，前三项为 N，后三项为 N·m。 |
| 操作限制 | 运动、标定、上下电和配置接口可能驱动设备或修改配置。请求超时后先核实实际状态，再决定是否重试。 |

**机械臂 TCP 约定**

末端状态、正解、逆解目标和笛卡尔运动都使用世界系下的工具中心点（TCP），按配置的末端顺序排列。
未挂工具时 TCP 与法兰重合。位姿为 `[x, y, z, roll, pitch, yaw]`（m、rad），旋转顺序为 `Rz(yaw) Ry(pitch) Rx(roll)`。
线速度和经典线加速度取 TCP 处的值，线量和角量均沿世界轴表示。原始力传感器数据仍按传感器的参考点和坐标系返回。

位置伺服和笛卡尔阻抗可直接使用当前 TCP 位姿作为保持目标。工具偏移是法兰到 TCP 的相对变换，不能再次叠加到反馈上。
切换工具或更新偏移后，请重新读取 TCP 位姿并核对已保存的目标。旧版使用法兰目标的程序需先将目标转换为世界系 TCP 位姿。

## 2. RobotClient

### 2.1 Config

`RobotClient.Config` 保存设备标识、DDS 域号和回调线程参数。

| 字段 | 默认值 | 参数说明 |
|---|---|---|
| `target_robot_id` | 空字符串 | 机械臂填 `system.robot_id`，底盘填 `system.chassis_id`。 |
| `domain_id` | `0` | 与设备一致的整数，范围 0～232。 |
| `spin_frequency_hz` | `1000.0` | 回调线程频率，单位 Hz。 |
| `spin_cpu_id` | `-1` | 负值表示不绑定 CPU。 |
| `spin_priority` | `0` | 非正值使用普通调度。 |

### 2.2 客户端接口

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `RobotClient.Config()` | 无 | `RobotClient.Config` | 创建默认配置。 |
| `RobotClient(config)` | `RobotClient.Config` 连接配置 | `RobotClient` | 按指定设备 ID 和 DDS 域号创建客户端。 |
| `start()` | 无 | `bool` | `True` 表示本地通信已启动，设备是否可达需通过状态查询确认。 |
| `stop()` | 无 | `None` | 关闭客户端，可重复调用。重连时需创建新客户端。 |
| `robot()` | 无 | `RobotApi` | 获取[机械臂接口](#3-robotapi)。 |
| `chassis()` | 无 | `ChassisApi` | 获取[底盘接口](#4-chassisapi)。 |
| `slam()` | 无 | `ChassisSlamApi` | 获取[建图与定位接口](#45-chassisslamapi)，与 `chassis().slam()` 指向同一组接口。 |
| `camera()` | 无 | `CameraApi` | 获取[相机接口](#7-cameraapi)。 |

### 2.3 实时回调接口

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `register_joint_state(callback)` | 接收位置、速度和力矩列表的回调 | `int` 错误码 | 注册[关节状态订阅](#61-关节状态订阅)。 |
| `register_fbase_pose_publisher(callback)` | 返回基座位姿列表的无参数回调 | `int` 错误码 | 注册[基座位姿发布](#62-基座位姿发布)。 |
| `register_servo_line_publisher(callback)` | 无参回调，返回位姿和周期或 `None` | `int` 错误码 | 注册[末端伺服发布](#64-servoline-末端伺服发布)。 |
| `register_lidar_point_cloud(callback)` | 接收 `LidarPointCloud` 的回调 | `int` 错误码 | 注册[原始点云订阅](#63-原始点云订阅)。 |

须在 `start()` 前注册回调。回调中只保留必要的数据，服务调用、文件写入和 `stop()` 应在主线程执行。Python 回调和服务调用均不保证硬实时周期。

## 3. RobotApi

通过 `client.robot()` 获取 `RobotApi`。

| 获取方法 | 返回值 | 功能 |
|---|---|---|
| `model()` | `ModelApi` | [模型、工具和安装位姿](#31-modelapi)。 |
| `state()` | `StateApi` | [关节、末端和故障状态](#32-stateapi)。 |
| `motion()` | `MotionApi` | [轨迹、速度和伺服控制](#33-motionapi)。 |
| `force()` | `ForceApi` | [力控参数与拖动示教](#34-forceapi)。 |
| `algo()` | `AlgoApi` | [运动学、动力学和负载标定](#35-algoapi)。 |
| `manager()` | `ManagerApi` | [电源、安全、通信标识和固件升级](#36-managerapi)。 |
| `io()` | `IoApi` | [控制柜和工具板的输入输出](#37-ioapi)。 |
| `eef()` | `EefApi` | [工具板 EG2 夹爪的控制与反馈](#38-eefapi)。 |
| `calibration()` | `CalibrationApi` | [关节摩擦辨识任务和结果](#39-calibrationapi)。 |

### 3.1 ModelApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `get_all_joint_dof()` | 无 | `int` | 全部关节自由度。 |
| `get_actuator_joint_dof()` | 无 | `int` | 执行关节自由度。 |
| `get_all_joint_names()` | 无 | `list[str]` | 全部关节名称。 |
| `get_actuator_joint_names()` | 无 | `list[str]` | 执行关节名称和顺序。 |
| `get_actuator_joint_limits()` | 无 | `tuple[int, list[float], list[float]]` | 关节下限和上限（rad）。 |
| `get_actuator_joint_velocity_limits()` | 无 | `tuple[int, list[float]]` | 关节速度上限（rad/s）。 |
| `get_actuator_joint_current_limits()` | 无 | `tuple[int, list[float]]` | 关节电流上限（A）。 |
| `get_actuator_joint_acceleration_limits()` | 无 | `tuple[int, list[float]]` | 关节加速度上限（rad/s²）。 |
| `get_end_effector_velocity_limits()` | 无 | `tuple[int, list[float], list[float]]` | 末端线速度和角速度上限。 |
| `get_end_effector_names()` | 无 | `list[str]` | 末端名称。 |
| `get_robot_name()` | 无 | `str` | 机型名称。 |
| `get_arm_names()` | 无 | `list[str]` | 物理臂名。 |
| `add_tool_model(tool_name, ee_name, frame_xyzrpy, mass, com, inertia)` | 工具名 `str`、末端名 `str`、工具位姿 `list[float]`、质量（kg） `float`、质心 `list[float]`、惯量 `list[float]` | `int` 错误码 | 添加工具模型。 |
| `remove_tool_model(tool_name)` | 工具名 `str` | `int` 错误码 | 移除工具模型。 |
| `get_tcp_offset(end_effector_name, tool_name='')` | 末端名 `str`、工具名 `str` | `tuple[int, list[float]]` | 指定工具的 TCP 偏移。 |
| `get_payload(end_effector_name, tool_name='')` | 末端名 `str`、工具名 `str` | `tuple[int, float, list[float], list[float]]` | 负载质量、质心和惯量。 |
| `get_control_period()` | 无 | `float` | 控制周期（s）。 |
| `load_collision_pairs(path)` | 控制器文件路径 `str` | `int` 错误码 | 从控制器可访问的路径加载碰撞对。 |
| `remove_all_collision_pairs()` | 无 | `int` 错误码 | 清空碰撞对。 |
| `get_fbase_position()` | 无 | `list[list[float]]` | 浮动基座位姿。 |
| `set_installation_position(poses)` | 位姿列表 `list[list[float]]` | `int` 错误码 | 设置安装位姿。 |
| `get_firmware_versions()` | 无 | `tuple[int, list[str], list[str], list[str], list[str], list[str], list[str], list[str], list[str], list[str]]` | 按关节、基座、工具板的顺序返回版本信息，每组依次为协议、固件和硬件版本。 |
| `get_joint_collision_residuals(arm_name)` | 机械臂名称 `str` | `tuple[int, list[float]]` | 各关节碰撞残差（A）。 |
| `get_joint_friction_params(arm_name)` | 机械臂名称 `str` | `tuple[int, list[list[float]]]` | 关节摩擦参数。 |
| `set_collision_residuals(arm_name, residuals_a)` | 机械臂名称 `str`、各关节残差（A） `list[float]` | `int` 错误码 | 写入碰撞残差（A）。 |
| `set_joint_friction_params(arm_name, params)` | 机械臂名称 `str`、关节摩擦参数 `list[list[float]]` | `int` 错误码 | 写入关节摩擦参数。 |

### 3.2 StateApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `get_control_mode()` | 无 | `list[ControlMode]` | 读取各臂当前控制模式，取值见 [ControlMode](#56-系统状态机)。 |
| `get_actuator_joint_positions()` | 无 | `list[float]` | 关节角度（rad）。 |
| `get_actuator_joint_velocities()` | 无 | `list[float]` | 关节速度（rad/s）。 |
| `get_actuator_joint_accelerations()` | 无 | `list[float]` | 关节加速度（rad/s²）。 |
| `get_actuator_joint_torques_data()` | 无 | `list[float]` | 关节力矩（N·m）。 |
| `get_joints_currents()` | 无 | `list[float]` | 电流（A）。 |
| `get_joints_voltages()` | 无 | `list[float]` | 电压（V）。 |
| `get_joints_temperatures()` | 无 | `list[float]` | 温度（℃）。 |
| `check_actuator_joint_limits()` | 无 | `list[bool]` | 各关节限位标志。 |
| `get_servo_state()` | 无 | `list[ServoState]` | 读取关节[伺服状态](#53-servostate)。 |
| `get_joint_fault_code()` | 无 | `list[FaultCode]` | 读取关节[故障码](#54-faultcode)。 |
| `get_joint_emcy_code()` | 无 | `list[FaultCode]` | 读取并消费紧急报文，无事件时为 `FaultCode.NONE`。 |
| `get_joint_warning_code()` | 无 | `list[WarningCode]` | 读取关节[警告码](#55-warningcode)。 |
| `get_end_effector_poses()` | 无 | `list[list[float]]` | 各 TCP 在世界系的 xyzRPY（m、rad）。 |
| `get_end_effector_twists()` | 无 | `list[list[float]]` | 各 TCP 在世界系的线速度和角速度（m/s、rad/s）。 |
| `get_end_effector_accels()` | 无 | `list[list[float]]` | 各 TCP 在世界系的线加速度和角加速度（m/s²、rad/s²）。 |
| `get_end_effector_wrenches_data()` | 无 | `list[list[float]]` | 末端力和力矩（N、N·m）。 |
| `get_com_pose()` | 无 | `list[list[float]]` | 质心位姿。 |
| `get_fbase_position()` | 无 | `list[list[float]]` | 浮动基座位姿。 |
| `self_collisions_detection()` | 无 | `list[tuple[str, str]]` | 碰撞对象名称对。 |
| `collision_detection()` | 无 | `tuple[int, list[bool]]` | 碰撞检测标志。 |
| `get_current_arm_angles()` | 无 | `list[float]` | 臂角（rad）。 |

### 3.3 MotionApi

`blocked=False` 时请求受理后返回，通过 `get_planner_status()` 和实际反馈确认到位。路点每行按末端顺序拼接六维位姿。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `move_joint(target_joints, velocity, acceleration, blocked=False)` | 目标关节角（rad） `list[float]`、速度 `float`、加速度 `float`、是否等待执行结束 `bool` | `int` 错误码 | 关节空间点到点运动。 |
| `move_line(target_poses, velocity, acceleration, blocked=False)` | 目标位姿 `list[list[float]]`、速度 `float`、加速度 `float`、是否等待执行结束 `bool` | `int` 错误码 | 末端直线运动。 |
| `move_line(target_poses, velocity, acceleration, options, blocked=False)` | 目标位姿 `list[list[float]]`、速度 `float`、加速度 `float`、臂角约束 `ArmAngleOptions`、是否等待执行结束 `bool` | `int` 错误码 | 按指定臂角约束执行末端直线运动。 |
| `move_line_waypoints(waypoints, velocity, acceleration, blend_radius=0.0)` | 有序路点 `list[list[float]]`、速度 `float`、加速度 `float`、圆角半径（m） `float` | `int` 错误码 | 带圆角的多路点直线运动，圆角半径单位 m。 |
| `move_spline(waypoints, velocity, acceleration)` | 有序路点 `list[list[float]]`、速度 `float`、加速度 `float` | `int` 错误码 | 样条路点运动。 |
| `get_planner_status()` | 无 | `tuple[int, PlannerStatus]` | 读取规划状态，取值见 [PlannerStatus](#51-plannerstatus)。 |
| `move_pose(target_poses, velocity, acceleration, blocked=False)` | 目标位姿 `list[list[float]]`、速度 `float`、加速度 `float`、是否等待执行结束 `bool` | `int` 错误码 | 移动至目标位姿。 |
| `move_circle(via_point1, via_point2, alpha, velocity, acceleration, blocked=False)` | 第一途经位姿 `list[list[float]]`、第二途经位姿 `list[list[float]]`、圆弧角（rad） `list[float]`、速度 `float`、加速度 `float`、是否等待执行结束 `bool` | `int` 错误码 | 经两个途经位姿执行圆弧运动。 |
| `speed_line(target_twists, acceleration=0.2)` | 目标六维速度 `list[list[float]]`、加速度 `float` | `int` 错误码 | 控制世界系 TCP 线速度和角速度。 |
| `speed_joint(joint_velocities, acceleration=0.5)` | 关节速度（rad/s） `list[float]`、加速度 `float` | `int` 错误码 | 关节速度控制。 |
| `servo_line(target_poses, period)` | 目标位姿 `list[list[float]]`、周期（s） `float` | `int` 错误码 | 世界系 TCP 目标位姿和伺服周期（s），用于位置伺服或笛卡尔阻抗。 |
| `servo_joint(target_joints, period, target_velocity=[], target_acceleration=[])` | 目标关节角（rad） `list[float]`、周期（s） `float`、目标关节速度 `list[float]`、目标关节加速度 `list[float]` | `int` 错误码 | 关节伺服，周期单位 s。 |
| `stop_motion(acceleration=8.0)` | 减速度 `float` | `int` 错误码 | 按给定减速度停止运动。 |
| `follow_joint(target_joints, velocity=0.1, acceleration=0.5)` | 目标关节角（rad） `list[float]`、速度 `float`、加速度 `float` | `int` 错误码 | 跟随关节目标。 |
| `follow_pose(target_poses, velocity=0.1, acceleration=0.5)` | 目标位姿 `list[list[float]]`、速度 `float`、加速度 `float` | `int` 错误码 | 跟随末端位姿。 |

### 3.4 ForceApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `fc_enable(type=ControllerType.CARTESIAN_ADMITTANCE)` | 控制器类型 `ControllerType` | `int` 错误码 | 启用选定控制器。 |
| `fc_disable()` | 无 | `int` 错误码 | 退出力控。 |
| `enable_free_drive(arm_name)` | 机械臂名称 `str` | `int` 错误码 | 启用指定臂的拖动示教。 |
| `disable_free_drive(arm_name)` | 机械臂名称 `str` | `int` 错误码 | 退出指定臂的拖动示教。 |
| `is_free_drive_enabled(arm_name)` | 机械臂名称 `str` | `bool` | 查询指定臂是否在拖动。 |
| `get_base_gravity(arm_name)` | 机械臂名称 `str` | `list[float]` | 基座系重力向量。 |
| `set_task_frame(types, frame_offsets)` | 坐标系类型 `list[int]`、坐标系偏移 `list[list[float]]` | `int` 错误码 | 设置任务坐标系。 |
| `set_ref_point(ref_points)` | 参考点 `list[list[float]]` | `int` 错误码 | 设置参考点。 |
| `set_goal_wrench(wrenches)` | 六维力列表 `list[list[float]]` | `int` 错误码 | 设置目标力和力矩。 |
| `set_wrench_threshold(wrenches)` | 六维力列表 `list[list[float]]` | `int` 错误码 | 设置力和力矩阈值。 |
| `set_wrench_offset(wrenches)` | 六维力列表 `list[list[float]]` | `int` 错误码 | 设置力和力矩偏置。 |
| `set_cartesian_select_vector(selects)` | 选择向量 `list[list[bool]]` | `int` 错误码 | 设置笛卡尔方向选择。 |
| `set_joint_select_vector(selects)` | 选择向量 `list[bool]` | `int` 错误码 | 选择受控关节。 |
| `set_cartesian_fc_params(damps, stiffnesses)` | 阻尼 `list[list[float]]`、刚度 `list[list[float]]` | `int` 错误码 | 设置笛卡尔阻尼和刚度。 |
| `set_joint_fc_params(damps, stiffnesses)` | 阻尼 `list[float]`、刚度 `list[float]` | `int` 错误码 | 设置关节阻尼和刚度。 |
| `set_null_space_params(damps, stiffnesses)` | 阻尼 `list[float]`、刚度 `list[float]` | `int` 错误码 | 设置零空间控制参数。 |
| `get_goal_wrenches()` | 无 | `tuple[int, list[list[float]]]` | 目标力和力矩。 |
| `get_ref_point_wrenches()` | 无 | `tuple[int, list[list[float]]]` | 参考点的力和力矩。 |

### 3.5 AlgoApi

`IkSolveOptions` 的位置和姿态误差上限默认为 0.001 m 和 0.0873 rad，默认最多迭代 100 次。`arm_angle` 可为 `None`。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `fk_pos_solver(joint_positions)` | 关节角（rad） `list[float]` | `tuple[int, list[list[float]]]` | 正解返回世界系 TCP 位姿。 |
| `fk_solver(joint_positions, joint_velocities, joint_accelerations)` | 关节角（rad） `list[float]`、关节速度（rad/s） `list[float]`、关节加速度（rad/s²） `list[float]` | `tuple[int, list[list[float]], list[list[float]], list[list[float]]]` | 正解返回世界系 TCP 位姿、速度和加速度。 |
| `id_solver(joint_positions, joint_velocities, joint_accelerations)` | 关节角（rad） `list[float]`、关节速度（rad/s） `list[float]`、关节加速度（rad/s²） `list[float]` | `tuple[int, list[float]]` | 逆动力学，返回关节力矩。 |
| `set_frame_task_weight(frame_name, task_type, position_weight, orientation_weight)` | 坐标系名 `str`、任务类型 `str`、位置权重 `float`、姿态权重 `float` | `int` 错误码 | 设置坐标系任务权重。 |
| `get_frame_task_weight(frame_name)` | 坐标系名 `str` | `tuple[int, str, float, float]` | 任务类型、位置和姿态权重。 |
| `set_posture_joint_weight(joint_name, weight)` | 关节名 `str`、权重 `float` | `int` 错误码 | 设置关节姿态权重。 |
| `get_posture_joint_weight(joint_name)` | 关节名 `str` | `float` | 关节姿态权重。 |
| `set_kinetic_energy_task_weight(weight)` | 权重 `float` | `int` 错误码 | 设置动能任务权重。 |
| `get_kinetic_energy_task_weight()` | 无 | `float` | 动能任务权重。 |
| `set_com_constraint_square_size(side_length)` | 边长 `float` | `int` 错误码 | 设置质心约束边长。 |
| `get_com_constraint_square_size()` | 无 | `float` | 质心约束区域边长。 |
| `mask_dof(joint_name)` | 关节名 `str` | `int` 错误码 | 屏蔽指定自由度。 |
| `unmask_dof(joint_name)` | 关节名 `str` | `int` 错误码 | 解除自由度屏蔽。 |
| `calibration_payload(sensor_in_flange, poses, sensor_datas)` | 传感器相对法兰的位姿 `list[float]`、位姿列表 `list[list[float]]`、传感器数据 `list[list[float]]` | `tuple[int, float, list[float], list[float], list[float]]` | 标定负载，返回质量、质心、惯量和力偏置。 |
| `cal_arm_angle(joint_positions)` | 关节角（rad） `list[float]` | `tuple[int, list[float]]` | 计算臂角（rad）。 |
| `solve_ik(ref_joint_positions, ref_joint_velocities, target_poses, options)` | 参考关节角 `list[float]`、参考关节速度 `list[float]`、目标位姿 `list[list[float]]`、求解选项 `IkSolveOptions` | `tuple[int, list[float], list[float], list[float], list[float]]` | 逆解，返回位置、速度、加速度和选定臂角。 |
| `solve_ik_pos(ref_joint_positions, target_poses, options)` | 参考关节角 `list[float]`、目标位姿 `list[list[float]]`、求解选项 `IkSolveOptions` | `tuple[int, list[float], list[float]]` | 位置逆解，返回关节角和选定臂角。 |

### 3.6 ManagerApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `power_on()` | 无 | `int` 错误码 | 上电。 |
| `power_off()` | 无 | `int` 错误码 | 下电。 |
| `brake_release()` | 无 | `int` 错误码 | 释放抱闸。 |
| `brake_lock()` | 无 | `int` 错误码 | 锁定抱闸。 |
| `clear_faults()` | 无 | `int` 错误码 | 清故障。 |
| `get_collision_sensitivity(arm_name)` | 机械臂名称 `str` | `tuple[int, CollisionSensitivity]` | 碰撞灵敏度。 |
| `set_collision_sensitivity(arm_name, sensitivity)` | 机械臂名称 `str`、碰撞灵敏度 `CollisionSensitivity` | `int` 错误码 | 设置碰撞灵敏度。 |
| `get_robot_domain_id()` | 无 | `int` | 读取设备 DDS 域号，失败时返回 `-1`。 |
| `set_robot_domain_id(domain_id)` | DDS 域号（0～232） `int` | `int` 错误码 | 修改设备域号。 |
| `estop(trigger)` | 是否触发急停 `bool` | `int` 错误码 | `True` 触发软件急停，`False` 请求解除。 |
| `get_safety_state()` | 无 | `tuple[int, SafetyState]` | 读取安全状态，取值见[系统状态机](#56-系统状态机)。 |
| `get_robot_state()` | 无 | `tuple[int, RobotState]` | 读取整机状态，取值见[系统状态机](#56-系统状态机)。 |
| `clear_collision()` | 无 | `int` 错误码 | 清除碰撞状态。 |
| `get_joint_control_params(joint_name)` | 关节名 `str` | `tuple[int, dict[JointControlParam, int]]` | 按 `JointControlParam` 枚举索引读取控制参数。 |
| `get_robot_id()` | 无 | `str` | 机器人 ID。 |
| `set_joint_control_params(joint_name, values)` | 关节名 `str`、参数与对应值 `dict[JointControlParam, int]` | `int` 错误码 | 写入指定关节的控制参数。 |
| `set_joint_mechanical_zero(joint_name)` | 关节名 `str` | `int` 错误码 | 设置机械零点。 |
| `set_robot_id(robot_id)` | 机器人 ID `str` | `int` 错误码 | 修改设备 ID。 |

#### 3.6.1 关节与板卡固件升级

升级前须将整机下使能并确认安全状态正常。任务状态 1～5 依次表示排队、传输、验证、成功和失败。查询成功后仍需检查任务状态和操作错误码。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `start_joint_firmware_upgrade(joint_name, firmware)` | 关节名 `str`、固件字节列表 `list[int]` | `tuple[int, int]` | 启动关节固件升级并返回任务号。 |
| `start_board_firmware_upgrade(arm_name, board_type, firmware)` | 机械臂名称 `str`、板卡类型 `int`、固件字节列表 `list[int]` | `tuple[int, int]` | 启动板卡固件升级并返回任务号。板卡类型 2 为再生制动板，3 为工具 IO 板。 |
| `get_joint_firmware_upgrade_status(job_id)` | 升级任务号 `int` | `tuple[int, int, int]` | 按顺序返回查询错误码、升级任务状态和操作错误码。 |

### 3.7 IoApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `set_board_do(channel, value)` | 通道号 `int`、输出值 `bool` | `int` 错误码 | 设置控制板输出。 |
| `get_board_di()` | 无 | `list[bool]` | 控制板数字输入。 |
| `get_board_do()` | 无 | `list[bool]` | 控制板数字输出。 |
| `set_tool_do(channel, value)` | 通道号 `int`、输出值 `bool` | `int` 错误码 | 设置工具板输出。 |
| `get_tool_di()` | 无 | `list[bool]` | 工具板数字输入。 |
| `get_tool_do()` | 无 | `list[bool]` | 工具板数字输出。 |
| `get_tool_ai()` | 无 | `list[float]` | 工具板模拟输入。 |
| `get_tool_buttons()` | 无 | `list[bool]` | 工具按钮状态。 |

### 3.8 EefApi

`arm_name` 使用 `get_arm_names()` 返回的机械臂名称。目标开度和速度使用 1～100 的整数百分比，反馈开度的标称范围为 0～1000。开度模式的力度为 100～1000 的原始值，力控夹取的阈值为 50～1000 gf。写入后需通过状态反馈确认结果。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `get_tool_gripper_opening(arm_name)` | 机械臂名称 `str` | `tuple[int, int]` | 读取实际开度，原始值除以 10 得到百分比。 |
| `get_tool_gripper_temperature(arm_name)` | 机械臂名称 `str` | `tuple[int, int]` | 驱动器温度（℃）。 |
| `get_tool_gripper_fault_code(arm_name)` | 机械臂名称 `str` | `tuple[int, int]` | 原始故障位图。 |
| `get_tool_gripper_status(arm_name)` | 机械臂名称 `str` | `tuple[int, ToolGripperStatus]` | 夹爪运行状态。 |
| `set_tool_gripper_position(arm_name, opening)` | 机械臂名称 `str`、开度百分比 `int` | `int` 错误码 | 设置目标开度 1～100%。 |
| `set_tool_gripper_position_with_parameters(arm_name, opening, force, speed, continuous)` | 机械臂名称 `str`、开度百分比 `int`、力度原始值 `int`、速度百分比 `int`、是否持续夹取 `bool` | `int` 错误码 | 同时设置开度、力度、速度和夹取模式，支持 CanEvo。 |
| `set_tool_gripper_force_and_speed(arm_name, force, speed)` | 机械臂名称 `str`、力度原始值 `int`、速度百分比 `int` | `int` 错误码 | 设置力度原始值和速度，不触发开合。 |
| `set_tool_gripper_catch(arm_name, speed, force, continuous=False)` | 机械臂名称 `str`、速度百分比 `int`、夹持力阈值（gf） `int`、是否持续夹取 `bool` | `int` 错误码 | 按夹持力阈值夹取，`continuous=True` 时持续夹取。 |
| `set_tool_gripper_release(arm_name, speed)` | 机械臂名称 `str`、速度百分比 `int` | `int` 错误码 | 按速度百分比松开。 |
| `set_tool_gripper_stop(arm_name, stop=True)` | 机械臂名称 `str`、停止标志 `bool` | `int` 错误码 | 优先停止夹爪，`stop` 仅支持 `True`。 |
| `clear_tool_gripper_fault(arm_name)` | 机械臂名称 `str` | `int` 错误码 | 清除夹爪可恢复故障。 |

### 3.9 CalibrationApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `cancel_calibration(arm_name)` | 机械臂名称 `str` | `int` 错误码 | 请求取消辨识。 |
| `friction_identification_enable(arm_name)` | 机械臂名称 `str` | `int` 错误码 | 启动单臂辨识。 |
| `get_calibration_status(arm_name)` | 机械臂名称 `str` | `tuple[int, CalibrationTaskStatus]` | 查询任务状态。 |
| `get_friction_identification_result(arm_name)` | 机械臂名称 `str` | `tuple[int, list[list[float]], list[float]]` | 每关节五项摩擦参数和残差（A）。 |
| `start_friction_identification(arm_names)` | 机械臂名称列表 `list[str]` | `int` 错误码 | 启动指定臂组的辨识任务。 |

## 4. ChassisApi

通过 `client.chassis()` 获取 `ChassisApi`。底盘 ID 未以 `chassis_` 开头时，需将环境变量 `MODI_DDS_MODE` 设为 `multicast`。

| 获取方法 | 返回值 | 功能 |
|---|---|---|
| `model()` | `ChassisModelApi` | [底盘型号、轮组和运动限制](#41-chassismodelapi)。 |
| `state()` | `ChassisStateApi` | [关节、定位、导航、电池和传感器状态](#42-chassisstateapi)。 |
| `motion()` | `ChassisMotionApi` | [速度控制、地图导航和停车](#43-chassismotionapi)。 |
| `manager()` | `ChassisManagerApi` | [电源、安全、通信标识和自动回充](#44-chassismanagerapi)。 |
| `slam()` | `ChassisSlamApi` | [建图、定位、地图编辑和充电桩位](#45-chassisslamapi)。 |

### 4.1 ChassisModelApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `get_chassis_name()` | 无 | `tuple[int, str]` | 底盘型号。 |
| `get_steering_joint_names()` | 无 | `tuple[int, list[str]]` | 转向关节名称。 |
| `get_wheel_joint_names()` | 无 | `tuple[int, list[str]]` | 轮关节名称。 |
| `get_wheel_count()` | 无 | `tuple[int, int]` | 轮组数量。 |
| `get_steering_position_limits()` | 无 | `tuple[int, list[tuple[float, float]]]` | 各转向关节的下限和上限（rad）。 |
| `get_wheel_mount_poses()` | 无 | `tuple[int, list[list[float]]]` | 按驱动轮顺序返回轮心在 `base_link` 中的坐标 `[x, y, z]`，单位 m。 |
| `get_wheel_radius()` | 无 | `tuple[int, float]` | 轮半径（m）。 |
| `get_control_period()` | 无 | `tuple[int, float]` | 控制周期（s）。 |
| `get_firmware_versions()` | 无 | `tuple[int, list[str], list[str], list[str], list[str], list[str], list[str]]` | 轮毂和转向关节各自的协议、固件和硬件版本。 |
| `get_max_base_linear_speed()` | 无 | `tuple[int, float]` | 线速度上限（m/s）。 |
| `get_max_base_angular_speed()` | 无 | `tuple[int, float]` | 角速度上限（rad/s）。 |
| `get_max_base_linear_accel()` | 无 | `tuple[int, float]` | 线加速度上限（m/s²）。 |
| `get_max_base_angular_accel()` | 无 | `tuple[int, float]` | 角加速度上限（rad/s²）。 |
| `set_max_base_linear_speed(speed)` | 速度上限 `float` | `int` 错误码 | 设置最大线速度，单位 m/s。 |
| `set_max_base_angular_speed(speed)` | 速度上限 `float` | `int` 错误码 | 设置最大角速度，单位 rad/s。 |
| `set_max_base_linear_accel(accel)` | 加速度上限 `float` | `int` 错误码 | 设置最大线加速度，单位 m/s²。 |
| `set_max_base_angular_accel(accel)` | 加速度上限 `float` | `int` 错误码 | 设置最大角加速度，单位 rad/s²。 |

### 4.2 ChassisStateApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `get_steering_positions()` | 无 | `tuple[int, list[float]]` | 转向角（rad）。 |
| `get_wheel_positions()` | 无 | `tuple[int, list[float]]` | 累计轮角（rad）。 |
| `get_wheel_speeds()` | 无 | `tuple[int, list[float]]` | 轮速（rad/s）。 |
| `get_base_velocity()` | 无 | `tuple[int, ChassisBaseVelocity]` | 前向、左向速度（m/s）和角速度（rad/s）。 |
| `get_base_pose()` | 无 | `tuple[int, ChassisBasePose]` | 读取地图坐标系下的底盘位姿，仅在 `pose.valid` 为 `True` 时使用。 |
| `get_navigation_status()` | 无 | `tuple[int, ChassisNavigationStatus]` | 读取导航任务状态，取值见 [ChassisNavigationStatus](#56-系统状态机)。 |
| `get_global_path()` | 无 | `tuple[int, list[ChassisBasePose]]` | 读取地图系全局路径。 |
| `get_local_path()` | 无 | `tuple[int, list[ChassisBasePose]]` | 读取地图系局部路径，最多 128 个位姿，无有效路径时为空列表。 |
| `get_mechanical_joystick_state()` | 无 | `tuple[int, MechanicalJoystickState]` | 读取连接、接管、回中、档位、轴值和故障信息。 |
| `get_directional_safety_status()` | 无 | `tuple[int, list[SafetyStatus]]` | 前、右、后、左四个方向的安全等级。 |
| `get_joints_currents()` | 无 | `tuple[int, list[float]]` | 关节电流。 |
| `get_joints_voltages()` | 无 | `tuple[int, list[float]]` | 关节电压。 |
| `get_joints_temperatures()` | 无 | `tuple[int, list[float]]` | 关节温度。 |
| `get_servo_state()` | 无 | `tuple[int, list[ServoState]]` | 读取关节[伺服状态](#53-servostate)。 |
| `get_joint_fault_code()` | 无 | `tuple[int, list[FaultCode]]` | 读取关节[故障码](#54-faultcode)。 |
| `get_joint_emcy_code()` | 无 | `tuple[int, list[FaultCode]]` | 读取并消费紧急报文，无事件时为 `FaultCode.NONE`。 |
| `get_joint_warning_code()` | 无 | `tuple[int, list[WarningCode]]` | 读取关节[警告码](#55-warningcode)。 |

#### 4.2.1 电池分项查询

电池数组按 `battery.id` 的舱位顺序排列。各分项独立读取，采样时间可能不同。详见[电池分项数据](#58-电池分项数据)。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `has_battery()` | 无 | `tuple[int, list[bool]]` | 各电池舱在位状态。 |
| `get_battery_currents()` | 无 | `tuple[int, list[float]]` | 电池电流（A）。 |
| `get_battery_voltages()` | 无 | `tuple[int, list[float]]` | 电压（V）。 |
| `get_battery_soc()` | 无 | `tuple[int, list[float]]` | 相对电量（%）。 |
| `get_battery_temperatures()` | 无 | `tuple[int, list[float]]` | 温度（℃）。 |
| `get_battery_charging_states()` | 无 | `tuple[int, list[ChargingState]]` | 读取各舱[充电状态](#531-chargingstate)。 |
| `get_battery_error_bits()` | 无 | `tuple[int, list[int]]` | 故障位图。 |
| `get_battery_warning_bits()` | 无 | `tuple[int, list[int]]` | 警告位图。 |
| `get_charger_fault_code()` | 无 | `tuple[int, Optional[int]]` | 充电器故障码。`None` 表示无有效数据，`0` 表示无故障。 |

#### 4.2.2 超声波雷达距离查询

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `get_ultrasonic_radar_data()` | 无 | `tuple[int, UltrasonicRadarData]` | 八路距离（m），无有效距离为 -1。 |

### 4.3 ChassisMotionApi

`ChassisBasePose` 的 `x` 和 `y` 单位为 m，`yaw` 单位为 rad。地图导航要求定位有效。路径不能为空，循环导航至少需要两个目标点。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `set_translation_velocity(vx, vy)` | 前向速度（m/s） `float`、左向速度（m/s） `float` | `int` 错误码 | 平移速度。 |
| `set_ackermann_velocity(vx, wz)` | 前向速度（m/s） `float`、偏航角速度（rad/s） `float` | `int` 错误码 | 前向速度和角速度。 |
| `set_holonomic_velocity(vx, vy, wz)` | 前向速度（m/s） `float`、左向速度（m/s） `float`、偏航角速度（rad/s） `float` | `int` 错误码 | 全向速度。 |
| `move_translate_in_map(target_pose)` | 地图系目标位姿 `ChassisBasePose` | `int` 错误码 | 保持初始朝向平移导航。 |
| `move_translate_in_map(target_path, loop_navigation=False)` | 地图系目标序列 `list[ChassisBasePose]`、是否循环 `bool` | `int` 错误码 | 沿有序路径执行保持初始朝向平移导航。 |
| `move_ackermann_in_map(target_pose)` | 地图系目标位姿 `ChassisBasePose` | `int` 错误码 | 阿克曼导航。 |
| `move_ackermann_in_map(target_path, loop_navigation=False)` | 地图系目标序列 `list[ChassisBasePose]`、是否循环 `bool` | `int` 错误码 | 沿有序路径执行阿克曼导航。 |
| `move_holonomic_in_map(target_pose)` | 地图系目标位姿 `ChassisBasePose` | `int` 错误码 | 全向导航。 |
| `move_holonomic_in_map(target_path, loop_navigation=False)` | 地图系目标序列 `list[ChassisBasePose]`、是否循环 `bool` | `int` 错误码 | 沿有序路径执行全向导航。 |
| `traverse_in_map(rectangle)` | 矩形边界 `list[ChassisBasePose]` | `int` 错误码 | 按边顺序传入矩形四角或首尾闭合的五个点，遍历矩形区域。 |
| `set_navigation_speed_scale(scale)` | 速度比例 `float` | `int` 错误码 | 设置地图导航线速度和偏航角速度上限比例，范围 0.01～1.0。 |
| `stop_motion(deceleration=0.5)` | 减速度（m/s²） `float` | `int` 错误码 | 取消运动并停车，减速度须为有限正数。 |

### 4.4 ChassisManagerApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `power_on()` | 无 | `int` 错误码 | 上电。 |
| `power_off()` | 无 | `int` 错误码 | 下电。 |
| `clear_faults()` | 无 | `int` 错误码 | 清故障。 |
| `estop(trigger)` | 是否触发急停 `bool` | `int` 错误码 | `True` 触发软件急停，`False` 请求解除。 |
| `get_safety_state()` | 无 | `tuple[int, SafetyState]` | 读取安全状态，取值见[系统状态机](#56-系统状态机)。 |
| `get_chassis_state()` | 无 | `tuple[int, ChassisFsmState]` | 读取底盘电源状态，取值见[系统状态机](#56-系统状态机)。 |
| `get_domain_id()` | 无 | `tuple[int, int]` | 底盘域号。 |
| `set_domain_id(domain_id)` | DDS 域号（0～232） `int` | `int` 错误码 | 设置域号。 |
| `get_chassis_id()` | 无 | `tuple[int, str]` | 底盘 ID。 |
| `set_chassis_id(chassis_id)` | 底盘 ID `str` | `int` 错误码 | 设置底盘 ID。 |
| `set_safety_parameters(danger_m, warning_m, reduction_percent)` | 危险距离（m） `float`、警告距离（m） `float`、降速比例（%） `float` | `int` 错误码 | 设置安全距离和降速比例。0 ≤ 危险距离 ≤ 警告距离，降速比例为 0～100%。 |
| `get_safety_parameters()` | 无 | `tuple[int, float, float, float]` | 返回危险距离（m）、警告距离（m）和降速百分比。 |
| `set_safety_stop_enabled(enabled)` | 是否启用 `bool` | `int` 错误码 | 设置自动安全停车开关，不改变手动急停状态。 |
| `get_safety_stop_enabled()` | 无 | `tuple[int, bool]` | 自动安全停车开关。 |
| `start_docking()` | 无 | `int` 错误码 | 启动回充。未连接充电器时需要有效定位和充电桩位。 |
| `cancel_docking()` | 无 | `int` 错误码 | 请求结束回充。`get_docking_state()` 返回的 `active` 为 `False` 时会话结束。 |
| `get_docking_state()` | 无 | `tuple[int, ChassisDockingState]` | 读取回充状态，任务错误码见 `task_error_code`。 |

### 4.5 ChassisSlamApi

地图坐标和线宽单位为 m。多边形至少需要三个顶点。`fill=True` 时填充内部并忽略线宽。导航前需启动定位并确认位姿有效。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `get_map_list()` | 无 | `tuple[int, list[str]]` | 可用地图名称。 |
| `get_current_map_info()` | 无 | `tuple[int, GridMapInfo]` | 已加载地图的原始二维栅格。 |
| `load_map(map_name)` | 地图名称 `str` | `int` 错误码 | 按名称加载控制器上的地图，加载后需单独启动定位。 |
| `set_slam_mode(mode)` | 工作模式 `SlamMode` | `int` 错误码 | 切换建图、定位或空闲模式，取值见 [SlamMode](#56-系统状态机)。 |
| `get_slam_mode()` | 无 | `tuple[int, SlamMode]` | 当前 SLAM 模式。 |
| `save_mapping(map_name)` | 地图名称 `str` | `int` 错误码 | 以新名称保存并启动定位。 |
| `discard_mapping()` | 无 | `int` 错误码 | 丢弃尚未保存的建图结果。 |
| `remove_map(map_name)` | 地图名称 `str` | `int` 错误码 | 删除指定地图，当前加载的地图不可删除。 |
| `get_point_cloud()` | 无 | `tuple[int, PointCloud3D]` | 读取最新定位点云，最多 5000 点。`timestamp_ns` 为 0 表示无有效帧。 |
| `get_charging_station_pose()` | 无 | `tuple[int, bool, ChassisBasePose]` | 返回桩位是否已配置及地图系位姿。 |
| `set_charging_station_pose(configured, pose)` | 是否指定人工桩位 `bool`、桩位 `ChassisBasePose` | `int` 错误码 | 指定人工桩位。`configured=False` 时恢复首个自动桩位，无自动桩位时清除配置。 |
| `add_map_line(start_x, start_y, end_x, end_y, line_width)` | 起点横坐标 `float`、起点纵坐标 `float`、终点横坐标 `float`、终点纵坐标 `float`、线宽 `float` | `tuple[int, MapEditResult]` | 添加线段障碍。 |
| `add_map_rectangle(min_x, min_y, max_x, max_y, fill, line_width)` | 最小横坐标 `float`、最小纵坐标 `float`、最大横坐标 `float`、最大纵坐标 `float`、是否填充 `bool`、线宽 `float` | `tuple[int, MapEditResult]` | 添加矩形障碍。 |
| `add_map_polygon(vertices, fill, line_width)` | 有序顶点 `list[tuple[float, float]]`、是否填充 `bool`、线宽 `float` | `tuple[int, MapEditResult]` | 添加多边形障碍。 |
| `delete_map_rectangle(min_x, min_y, max_x, max_y)` | 最小横坐标 `float`、最小纵坐标 `float`、最大横坐标 `float`、最大纵坐标 `float` | `tuple[int, MapEditResult]` | 删除矩形范围内的障碍。 |
| `delete_map_polygon(vertices)` | 有序顶点 `list[tuple[float, float]]` | `tuple[int, MapEditResult]` | 删除多边形范围内的障碍。 |

## 5. 数据结构与数值含义

枚举成员的 `.name` 为名称，`.value` 为数值。故障码和警告码同时列出十六进制与十进制值。

### 5.1 PlannerStatus

| 枚举值 | 数值 | 含义 |
|---|---|---|
| `IDLE` | `0` | 规划器空闲，当前没有运动任务。 |
| `PLANNING` | `1` | 正在规划或执行运动。 |
| `FINISHED` | `2` | 当前运动任务已完成。 |
| `ERROR` | `-1` | 规划失败、执行错误或状态查询失败。 |

### 5.2 ControllerType

| 枚举值 | 数值 | 含义 |
|---|---|---|
| `CARTESIAN_ADMITTANCE` | `0` | 笛卡尔空间导纳控制。 |
| `JOINT_ADMITTANCE` | `1` | 关节空间导纳控制。 |
| `CARTESIAN_IMPEDANCE` | `2` | 笛卡尔空间阻抗控制。 |
| `JOINT_IMPEDANCE` | `3` | 关节空间阻抗控制。 |

### 5.3 ServoState

| 枚举值 | 十六进制 | 十进制 | 含义 |
|---|---|---|---|
| `INIT` | `0x00` | `0` | 初始化中，尚未进入可使能状态。 |
| `DISABLED` | `0x01` | `1` | 伺服未使能。 |
| `READY` | `0x02` | `2` | 已就绪，等待使能。 |
| `RUNNING` | `0x03` | `3` | 伺服已使能并处于运行状态。 |
| `QUICK_STOP` | `0x04` | `4` | 正在执行快速停机。 |
| `FAULT_REACTION` | `0x06` | `6` | 正在执行故障响应。 |
| `FAULT` | `0x07` | `7` | 处于故障状态，需排除并清除故障。 |
| `INIT_FAULT` | `0x08` | `8` | 初始化阶段发生故障。 |
| `UNKNOWN` | `0xFF` | `255` | 未知、无效或当前后端不支持的状态。 |

#### 5.3.1 ChargingState

| 枚举值 | 数值 | 含义 |
|---|---|---|
| `NOT_CONNECTED` | `0` | 该舱无电池，或充电器未连接。 |
| `CONNECTED` | `1` | 充电器已连接，尚未检测到充电电流。 |
| `CHARGING` | `2` | 充电器已连接，且检测到充电电流（大于 0.1 A）。 |
| `FULLY_CHARGED` | `3` | BMS `0x180` 报告整组充电完成，映射当前参与充电的舱位。 |

### 5.4 FaultCode

| 枚举值 | 十六进制 | 十进制 | 含义 |
|---|---|---|---|
| `NONE` | `0x0000` | `0` | 无故障。 |
| `OVER_CURRENT` | `0x2130` | `8496` | 相电流过流。 |
| `BUS_OVER_VOLTAGE` | `0x3210` | `12816` | 母线电压过高。 |
| `BUS_UNDER_VOLTAGE` | `0x3220` | `12832` | 母线电压过低。 |
| `MOTOR_OVERLOAD` | `0x3230` | `12848` | 电机过载。 |
| `PHASE_LOSS` | `0x3331` | `13105` | 电机动力线缺相。 |
| `OVER_TEMPERATURE` | `0x4310` | `17168` | 关节温度过高。 |
| `UNDER_TEMPERATURE` | `0x4320` | `17184` | 关节温度过低。 |
| `PARAMETER_STORAGE` | `0x5520` | `21792` | 硬件参数存储异常。 |
| `BRAKE` | `0x7110` | `28944` | 抱闸异常。 |
| `MOTOR_STALL` | `0x7121` | `28961` | 电机堵转。 |
| `ENCODER1` | `0x7303` | `29443` | 编码器 1 异常。 |
| `ENCODER2` | `0x7304` | `29444` | 编码器 2 异常。 |
| `ENCODER1_BATTERY` | `0x7385` | `29573` | 编码器 1 电池电压低。 |
| `ENCODER2_BATTERY` | `0x7386` | `29574` | 编码器 2 电池电压低。 |
| `COMMUNICATION` | `0x8100` | `33024` | 通信异常。 |
| `OVER_SPEED` | `0x8400` | `33792` | 关节速度超过限制。 |
| `FOLLOWING_ERROR` | `0x8611` | `34321` | 位置跟随误差过大。 |
| `CURRENT_SENSOR` | `0xFF00` | `65280` | 电流传感器异常。 |
| `ENCODER_Z_LOSS` | `0xFF01` | `65281` | 编码器 Z 信号丢失。 |
| `PEAK_OVERLOAD` | `0xFF02` | `65282` | 关节峰值电流过载。 |
| `HARDWARE_SHORT_CIRCUIT` | `0xFF03` | `65283` | 硬件短路保护。 |
| `ENCODER_HALL` | `0xFF04` | `65284` | 编码器 Hall 信号异常。 |
| `SYNC_PERIOD` | `0xFF05` | `65285` | 同步周期误差过大。 |
| `ELECTRICAL_ANGLE_IDENTIFICATION` | `0xFF06` | `65286` | 电角度辨识失败。 |
| `SERVO_TIMEOUT` | `0xFF07` | `65287` | 伺服程序运行超时。 |
| `FIRMWARE` | `0xFF08` | `65288` | 固件与硬件不匹配。 |
| `SYNC_COMMAND` | `0xFF09` | `65289` | 同步指令中断或异常。 |

### 5.5 WarningCode

| 枚举值 | 十六进制 | 十进制 | 含义 |
|---|---|---|---|
| `NONE` | `0x0000` | `0` | 无警告。 |
| `PCB_HIGH_TEMPERATURE` | `0x2101` | `8449` | PCB 温度偏高。 |
| `MOTOR_HIGH_TEMPERATURE` | `0x2102` | `8450` | 电机温度偏高。 |
| `GEARBOX_HIGH_TEMPERATURE` | `0x2103` | `8451` | 减速器温度偏高。 |
| `PHASE_OVERLOAD` | `0x2201` | `8705` | 相电流负载偏高。 |
| `HIGH_SPEED` | `0x2301` | `8961` | 速度接近或超过警告阈值。 |
| `POSITION_LIMIT` | `0x2401` | `9217` | 位置超过限制值。 |
| `FLASH_ERASE_COUNT` | `0x2601` | `9729` | Flash 擦除次数过高。 |
| `HIGH_VOLTAGE` | `0x2701` | `9985` | 供电电压偏高。 |
| `LOW_VOLTAGE` | `0x2702` | `9986` | 供电电压偏低。 |

### 5.6 系统状态机

| 数据类型 | 枚举值 | 数值 | 含义 |
|---|---|---|---|
| `RobotState` | `INIT` | `0` | 初始化中。 |
| `RobotState` | `POWER_OFF` | `1` | 已下电。 |
| `RobotState` | `POWER_ON` | `2` | 已上电。 |
| `RobotState` | `RUNNING` | `3` | 运行中。 |
| `RobotState` | `UNKNOWN` | `255` | 未知。 |
| `ChassisFsmState` | `INIT` | `0` | 初始化中。 |
| `ChassisFsmState` | `POWER_OFF` | `1` | 已下电。 |
| `ChassisFsmState` | `POWER_ON` | `2` | 上电中。 |
| `ChassisFsmState` | `RUNNING` | `3` | 上电完成。 |
| `ChassisFsmState` | `UNKNOWN` | `255` | 未知。 |
| `SafetyState` | `NORMAL` | `0` | 正常。 |
| `SafetyState` | `ESTOP` | `1` | 急停。 |
| `SafetyState` | `FAULT` | `2` | 故障。 |
| `SafetyState` | `RECOVERY` | `3` | 恢复中。 |
| `SafetyState` | `COLLISION` | `4` | 碰撞停止。 |
| `SafetyState` | `UNKNOWN` | `255` | 未知。 |
| `SafetyStatus` | `SAFE` | `0` | 安全。 |
| `SafetyStatus` | `WARNING` | `1` | 警告。 |
| `SafetyStatus` | `DANGER` | `2` | 危险。 |
| `SafetyStatus` | `UNKNOWN` | `3` | 未知，不能视为安全。 |
| `ChassisNavigationStatus` | `IDLE` | `0` | 空闲。 |
| `ChassisNavigationStatus` | `RUNNING` | `1` | 导航中。 |
| `ChassisNavigationStatus` | `FINISHED` | `2` | 已完成。 |
| `ChassisNavigationStatus` | `ERROR` | `3` | 错误。 |
| `ChassisNavigationStatus` | `UNKNOWN` | `255` | 未知。 |
| `ControlMode` | `UNKNOWN` | `-1` | 未知。 |
| `ControlMode` | `CARTESIAN_ADMITTANCE` | `0` | 笛卡尔导纳。 |
| `ControlMode` | `JOINT_ADMITTANCE` | `1` | 关节导纳。 |
| `ControlMode` | `CARTESIAN_IMPEDANCE` | `2` | 笛卡尔阻抗。 |
| `ControlMode` | `JOINT_IMPEDANCE` | `3` | 关节阻抗。 |
| `ControlMode` | `FREE_DRIVE` | `4` | 自由拖动。 |
| `ControlMode` | `POSITION_CONTROL` | `5` | 位置控制。 |
| `SlamMode` | `IDLE` | `0` | 空闲。 |
| `SlamMode` | `MAPPING` | `1` | 建图。 |
| `SlamMode` | `LOCALIZATION` | `2` | 定位。 |
| `CalibrationTaskStatus` | `IDLE` | `0` | 空闲。 |
| `CalibrationTaskStatus` | `RUNNING` | `1` | 执行中。 |
| `CalibrationTaskStatus` | `SUCCEEDED` | `2` | 成功。 |
| `CalibrationTaskStatus` | `CANCELLED` | `3` | 取消。 |
| `CalibrationTaskStatus` | `FAILED` | `4` | 失败。 |
| `ToolGripperStatus` | `UNKNOWN` | `0` | 未知。 |
| `ToolGripperStatus` | `OPENED` | `1` | 已张开。 |
| `ToolGripperStatus` | `CLOSED` | `2` | 已闭合。 |
| `ToolGripperStatus` | `STOPPED` | `3` | 已停止。 |
| `ToolGripperStatus` | `GRASPING` | `4` | 夹取中。 |
| `ToolGripperStatus` | `OPENING` | `5` | 张开中。 |
| `ToolGripperStatus` | `OBJECT_DETECTED` | `6` | 检测到物体。 |
| `CollisionSensitivity` | `OFF` | `0` | 关闭。 |
| `CollisionSensitivity` | `LOW` | `1` | 低。 |
| `CollisionSensitivity` | `MEDIUM` | `2` | 中。 |
| `CollisionSensitivity` | `HIGH` | `3` | 高。 |
| `ArmAngleDirection` | `SHORTEST` | `0` | 最短方向。 |
| `ArmAngleDirection` | `INCREASING` | `1` | 臂角递增。 |
| `ArmAngleDirection` | `DECREASING` | `-1` | 臂角递减。 |

### 5.7 基础结构和数组顺序

`ArmAngleOptions`、`IkSolveOptions` 和 `ChassisBasePose` 可以直接构造并设置字段。其余对象由查询或回调返回。

| 数据对象 | 字段 | 说明 |
|---|---|---|
| `ArmAngleOptions` | `arm_angle_accelerations`、`arm_angle_directions`、`arm_angle_velocities`、`arm_angles` | 各臂的臂角、方向、角速度和角加速度约束。方向由 `ArmAngleDirection` 指定。 |
| `IkSolveOptions` | `arm_angle`、`max_iterations`、`max_orientation_error`、`max_position_error` | 逆解误差上限、最大迭代次数和可选臂角约束。 |
| `ChassisBasePose` | `valid`、`x`、`y`、`yaw` | 地图系二维位姿。位置单位 m，偏航角单位 rad。`valid` 表示位姿是否有效。 |
| `ChassisBaseVelocity` | `angular_z`、`linear_x`、`linear_y` | 前向和左向线速度单位 m/s，绕 Z 轴的角速度单位 rad/s。 |
| `ChassisDockingState` | `active`、`charged_once`、`charging_enabled`、`message`、`recharge_soc_threshold`、`safety_override_active`、`state`、`target_distance_m`、`task_error_code`、`travelled_distance_m` | 回充阶段、充电许可、再充阈值和任务错误码。满电待机仍属于活动会话。 |
| `GridMapInfo` | `data`、`height`、`name`、`origin_x`、`origin_y`、`resolution`、`width` | 地图名称、分辨率、原点和栅格。占用值为 0～100，负值表示未知。 |
| `MapEditResult` | `changed_cells`、`current_sequence_id`、`message` | 本次编辑变更的栅格数、序号和结果说明。 |
| `MechanicalJoystickState` | `axis_x`、`axis_y`、`center_required`、`configured`、`connected`、`enabled`、`fault_word`、`mode`、`sample_age_ms` | 控制板连接、接管、回中、档位和归一化轴值。样本年龄单位 ms，无数据时为 -1。 |
| `Point3D` | `intensity`、`x`、`y`、`z` | 地图点坐标（m）和强度。 |
| `PointCloud3D` | `points`、`timestamp_ns` | 定位点云和时间戳（ns）。 |
| `LidarPointCloud` | `frames` | 按雷达排列的只读帧序列。 |
| `LidarPointCloudFrame` | `frame_id`、`points`、`timestamp_ns` | 单个雷达的坐标系、点序列和采样时间戳（ns）。 |
| `SlamPoint3D` | `intensity`、`offset_ms`、`x`、`y`、`z` | 原始点坐标（m）、强度和帧内偏移（ms）。 |
| `UltrasonicRadarData` | `distance_1`、`distance_2`、`distance_3`、`distance_4`、`distance_5`、`distance_6`、`distance_7`、`distance_8` | 地址 1～8 的最新距离，单位 m。无有效距离时为 -1.0。 |

### 5.8 电池分项数据

| 数据项 | 含义 |
|---|---|
| 舱位顺序 | ID 0 对应舱 1，ID 1 对应舱 2。数组下标按控制器的 `battery.id` 顺序排列。 |
| 电池在位 | 在位标志表示该舱近期是否收到有效报文。剩余电量为零时仍可能有电池在位。 |
| 数据超时 | `jdbmscan` 超过 8 秒未收到某舱有效报文时，该舱数值清零，在位标志变为假。数组长度和顺序不变。 |
| 剩余电量 | 相对 SOC，单位 %。充满状态以电池管理系统上报的整组充满标志为准。 |
| 充电条件 | 至少一舱有电池，且所有在位电池均已连接充电器。 |

### 5.9 JointControlParam

| 枚举值 | 数值 | 含义 |
|---|---|---|
| `VELOCITY_LOOP_GAIN` | `0` | 第 1 速度环增益，Hz。 |
| `VELOCITY_LOOP_INTEGRAL_TIME` | `1` | 第 1 速度环积分时间常数，0.01 ms。 |
| `TORQUE_FILTER_TIME` | `2` | 第 1 力矩滤波时间常数，0.01 ms。 |
| `POSITION_LOOP_GAIN` | `3` | 第 1 位置环增益，Hz。 |
| `VELOCITY_DETECTION_FILTER_TIME` | `4` | 速度检测滤波时间常数，0.01 ms。 |
| `POSITION_FEEDFORWARD_GAIN` | `5` | 位置环前馈增益，百分比。 |
| `POSITION_FEEDFORWARD_FILTER_TIME` | `6` | 位置环前馈滤波时间常数，0.01 ms。 |
| `VELOCITY_FEEDFORWARD_GAIN` | `7` | 速度环前馈增益，百分比。 |
| `VELOCITY_FEEDFORWARD_FILTER_TIME` | `8` | 速度环前馈滤波时间常数，0.01 ms。 |
| `CURRENT_LOOP_PROPORTIONAL_GAIN` | `9` | 电流环比例增益，Hz。 |
| `CURRENT_LOOP_INTEGRAL_TIME` | `10` | 电流环积分时间常数，0.1 ms。 |

## 6. 实时话题参考

通过 `RobotClient` 的[实时回调接口](#23-实时回调接口)注册订阅或发布。下表中的话题名对应 SDK 绑定的固定话题。

### 6.1 关节状态订阅

`register_joint_state` 的回调参数依次为 `positions`、`velocities` 和 `torques`。收到关节位置后按周期回调，三项数据可能来自不同周期。

| SDK 话题名 | 回调参数 | 数据类型 | 说明 |
|---|---|---|---|
| `/Robot/State/JointPositions` | `positions` | `list[float]` | 关节位置，单位 rad。 |
| `/Robot/State/JointVelocities` | `velocities` | `list[float]` | 关节速度，单位 rad/s。 |
| `/Robot/State/JointTorques` | `torques` | `list[float]` | 关节力矩，单位 N·m。 |

### 6.2 基座位姿发布

| SDK 话题名 | 回调参数 | 回调返回值 | 说明 |
|---|---|---|---|
| `/Robot/Model/SetFbasePose` | 无 | `list[list[float]]` | `register_fbase_pose_publisher` 的回调每周期按臂顺序返回六维基座位姿，单位 m 和 rad。 |

### 6.3 原始点云订阅

| SDK 话题名 | 回调参数 | 数据类型 | 说明 |
|---|---|---|---|
| `/Chassis/State/LidarPointCloud` | `cloud` | `LidarPointCloud` | `register_lidar_point_cloud` 仅在收到新消息时传入只读点云快照。 |

`cloud.frames` 保存各雷达的帧。双雷达的两帧可能来自不同时刻，应分别根据 `timestamp_ns` 判断更新。

### 6.4 ServoLine 末端伺服发布

`client.register_servo_line_publisher(callback)` 在 `start()` 前注册 DDS 话题
`/Robot/Motion/ServoLine`，消息类型为 `ServoLineCommand`。同一客户端只能注册一次。
返回 0 表示注册成功。已有的 `robot.motion().servo_line(target_poses, period)` 仍走 Service。
不要同时用两个入口驱动同一组末端。

SDK 周期线程调用无参回调。回调返回 `(target_poses, period)` 或 `None`。

- `target_poses` 按模型末端顺序包含所有目标，每个目标是世界系下的六个有限数值
  `[x, y, z, roll, pitch, yaw]`，单位为米和弧度。末端数量由服务端核对。
- `period` 是有限正数，单位秒，应与实际发布周期一致。回调频率由构造客户端时的
  `config.spin_frequency_hz` 设置，返回 period 不会改变线程频率。
- `None`、空目标、错误形状、非有限数值或无效周期会跳过整帧。Python 回调抛出异常时
  通过 Python 的 unraisable hook 报告，并跳过本周期。没有新指令时不补发旧目标。
- 持续跟随时每周期提供完整的新参考。未匹配订阅者或刚匹配后的 5 ms 可能丢帧。
  话题没有每帧执行回执，需同时监测状态反馈。跳过发布不等于调用停止运动接口。

以下示例仅注册回调，不启动客户端。生产者应在控制权和反馈有效时才提交校验后的完整目标。
回调只取走一次最新值，避免持续重发过期位姿。

```python
from collections import deque
from py_modi_sdk import RobotClient

config = RobotClient.Config()
config.target_robot_id = robot_id
config.domain_id = domain_id
config.spin_frequency_hz = 200.0
period = 1.0 / config.spin_frequency_hz
latest = deque(maxlen=1)


def publish():
    try:
        return latest.popleft(), period
    except IndexError:
        return None


client = RobotClient(config)
code = client.register_servo_line_publisher(publish)
if code:
    raise RuntimeError(f"ServoLine 注册失败 {code}")
```

## 7. CameraApi

### 7.1 图像与控制

通过 `from py_modi_sdk import RobotClient` 和 `client.camera()` 获取 `CameraApi`。相机名称由 `get_camera_names()` 返回。
`target_robot_id` 使用相机服务公共配置的 `system.chassis_id`，DDS 域号须相同。共有 14 个方法，查询返回 `(rc, value)`，控制和设置返回整数错误码；仅在错误码为 `0` 时读取查询结果。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `get_camera_info(name)` | 相机名称 `str` | `tuple[int, CameraInfo]` | 相机信息。 |
| `get_camera_names()` | 无 | `tuple[int, list[str]]` | 相机名称。 |
| `get_camera_state(name)` | 相机名称 `str` | `tuple[int, CameraState]` | 运行和录制状态。 |
| `get_color_image(name)` | 相机名称 `str` | `tuple[int, CameraImage]` | 彩色图。 |
| `get_depth_image(name)` | 相机名称 `str` | `tuple[int, CameraImage]` | 深度图。 |
| `get_extrinsics(name, from, to)` | 相机名称 `str`、源数据流 `str`、目标数据流 `str` | `tuple[int, CameraExtrinsics]` | 读取两路数据流之间的外参。`from` 是 Python 保留字，请按位置传参。 |
| `get_frame_set(name)` | 相机名称 `str` | `tuple[int, CameraFrameSet]` | 按同一相机的 `group_id` 配对彩色和深度，不做空间对齐。 |
| `get_intrinsics(name, stream)` | 相机名称 `str`、数据流名称 `str` | `tuple[int, CameraIntrinsics]` | Color 或 Depth 的内参。 |
| `set_camera_resolution(name, width, height)` | 相机名 `str`、宽高 `int`；同时为 `0` 或同时为正数 | `int` 错误码 | 单独设置分辨率，`0` 使用 SDK 默认尺寸。 |
| `set_camera_frame_rate(name, fps)` | 相机名 `str`、帧率 `int >= 0` | `int` 错误码 | 单独设置帧率，`0` 使用 SDK 默认值。 |
| `start_camera(name)` | 相机名称 `str` | `int` 错误码 | 启动相机。 |
| `start_recording(name, path)` | 相机名称 `str`、服务端录制文件名 `str` | `int` 错误码 | 开始录制。 |
| `stop_camera(name)` | 相机名称 `str` | `int` 错误码 | 停止相机。 |
| `stop_recording(name)` | 相机名称 `str` | `int` 错误码 | 结束录制。 |

两个独立设置接口均须停止采集后调用，下次启动生效，不自动停启设备，每次只修改对应参数。硬件档位在下次启动时由厂商 SDK 检查。`start_recording` 的 `path` 是服务端新的 `.bag` 文件名，不能包含目录或路径分隔符。

### 7.2 相机数据结构

| 数据对象 | 字段 | 说明 |
|---|---|---|
| `CameraExtrinsics` | `rotation`、`translation_m` | 数据流之间的旋转矩阵和平移向量（m）。 |
| `CameraFrameSet` | `color`、`depth` | 同一组的彩色和深度图像。 |
| `CameraImage` | `data`、`depth_unit_m`、`format`、`height`、`stamp`、`stride`、`width` | 图像尺寸、格式、行跨度、原始数据、深度单位和时间戳。 |
| `CameraInfo` | `enabled_streams`、`firmware`、`link_name`、`model`、`serial_number`、`streams` | `streams` 为硬件支持的 Color、Depth 流，`enabled_streams` 为配置启用流。 |
| `CameraIntrinsics` | `coefficients`、`cx`、`cy`、`distortion`、`fx`、`fy`、`height`、`width` | 图像尺寸、焦距、主点和畸变参数。 |
| `CameraStamp` | `frame_number`、`group_id`、`time_domain`、`timestamp_ms` | 帧号、分组编号、时钟域和时间戳（ms）。 |
| `CameraState` | `device_error_code`、`fps`、`frames`、`online`、`recording`、`running` | 在线、运行、录制状态、帧率和设备错误码。 |


`CameraImage.data` 为不可变 `bytes`，属性访问会复制完整缓冲；结果对象释放或客户端停止后，已取得的 bytes 仍有效。
图像按 `format` 与 `stride` 解释，深度原值乘 `depth_unit_m` 得米。`CameraState.online` 表示有新鲜完整图像组，`running` 表示管线已启动；成功查询不代表正在输出，仍需检查设备状态和 `device_error_code`。

### 7.3 等待与生命周期

服务最多等待 5 秒，数据查询的样本等待预算为 2 秒；首次及之后每秒至多一次的元数据确认可能额外等待服务，整个读取调用不保证在 2 秒内结束。同一 `CameraApi` 的方法调用串行，按最新样本读取可能跳帧，单独读取多路图像不保证同组。
`-201004`（`SdkError::kUnsupportedOperation`）既可能是硬件不支持，也可能是配置未启用，应结合 `streams` 与 `enabled_streams` 解释；`-202002` 仅表示超时，不能作为型号不支持的证据。
`client.start()` / `client.stop()` 只管理本地通信，不自动调用 `start_camera` 或 `stop_camera`；停止客户端后，外部保留的相机句柄返回服务不可用，不影响其他客户端使用服务端相机。
查询失败时返回新的默认输出对象；先检查 `rc`，不要读取失败结果。服务通道与数据订阅复用 SDK 的 `modi_logger`，可通过 `RobotClient.Config.log_file_path` 指定诊断日志路径。

单相机和双相机的图像获取频率统计见 [Python 相机示例](../example/Python/README.md#相机示例)。
