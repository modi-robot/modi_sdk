# MODI SDK ROS 2 接口文档

本文以表格形式说明 MODI 机械臂、底盘和相机的 ROS 2 服务、话题和消息类型。机械臂和底盘使用 `modi_system_msgs`，相机使用 `modi_camera_msgs`；字段类型和顺序以发布包配套消息为准。

## 目录

| 章节 | 接口与主题 |
|---|---|
| [1. 通用约定](#1-通用约定) | 设备 ID、DDS 域号、命名空间和单位 |
| [2. 通信接口](#2-通信接口) | [服务请求与响应](#21-服务请求与响应) · [消息类型与数组](#22-消息类型与数组) · [话题与 QoS](#23-话题与-qos) |
| [3. 机械臂服务](#3-机械臂服务) | [模型](#31-robotmodel) · [状态](#32-robotstate) · [运动控制](#33-robotmotion) · [力控](#34-robotforce) · [算法](#35-robotalgo) · [设备管理](#36-robotmanager) · [固件升级](#361-关节与板卡固件升级) · [数字与模拟 IO](#37-robotio) · [工具板夹爪接口](#38-roboteef) · [摩擦辨识](#39-robotcalibration) |
| [4. 底盘服务](#4-底盘服务) | [模型与地图](#41-chassismodel) · [状态](#42-chassisstate) · [电池查询](#421-电池分项查询) · [超声波雷达](#422-超声波雷达距离查询) · [运动控制与回充](#43-chassismotion) · [设备管理与定位](#44-chassismanager) · [充电桩位](#45-chassisslam) |
| [5. 数据结构与数值含义](#5-数据结构与数值含义) | [规划状态](#51-plannerstatus) · [控制器类型](#52-controllertype) · [伺服状态](#53-servostate) · [充电状态](#531-chargingstate) · [故障码](#54-faultcode) · [警告码](#55-warningcode) · [系统状态机](#56-系统状态机) · [基础结构和数组顺序](#57-基础结构和数组顺序) · [电池数据](#58-电池分项数据) |
| [6. 实时话题参考](#6-实时话题参考) | [消息结构](#61-消息数据结构) · [机器人订阅](#62-机器人实时订阅话题) · [机器人发布](#63-机器人实时发布话题) · [底盘订阅](#64-底盘实时订阅话题) · [底盘发布](#65-底盘实时发布话题) |

| [7. 相机接口](#7-相机接口) | 相机服务、传感器话题与帧组配对 |

## 1. 通用约定

| 项目 | 说明 |
|---|---|
| 接口包 | 机械臂和底盘使用 `modi_system_msgs`，相机使用 `modi_camera_msgs`；服务类型前缀为对应包的 `/srv/`，消息为 `/msg/`。 |
| 机械臂命名空间 | `/<robot_id>`。将 `<robot_id>` 整体替换为 [`system.robot_id`](机械臂快速开发指南.md#获取机器人-id-和-dds-域号)。 |
| 底盘命名空间 | `/<chassis_id>`。将 `<chassis_id>` 整体替换为 [`system.chassis_id`](底盘快速开发指南.md#获取底盘-id-和-dds-域号)。 |
| DDS 域号 | `ROS_DOMAIN_ID` 与目标设备的 DDS 域号一致，范围 0～232。 |
| 名称规则 | 路径和类型名区分大小写。服务名与服务类型的末段可能不同，调用时分别使用表中给出的名称。 |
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

## 2. 通信接口

### 2.1 服务请求与响应

第 3、4 章的“接口”列第一行为服务路径，第二行为服务类型。“参数说明”和“返回值”分别对应请求与响应的业务字段。各表省略下列公共字段，`—` 表示没有额外字段。

| 方向 | 字段 | 类型 | 说明 |
|---|---|---|---|
| 请求 | `request_id` | `string` | 每次请求使用唯一标识，便于关联并发调用。 |
| 响应 | `request_id` | `string` | 对应请求的标识。 |
| 响应 | `error_code` | `int32` | `0` 表示调用成功，非零值见[错误码说明](MODI%20SDK%20错误码说明.md)。先检查错误码，再读取业务字段。 |
| 响应 | `message` | `string` | 服务端返回的说明。`GetChassisDirectionalSafetyStatus` 的响应不包含此字段。 |

运动、回充和固件升级等请求受理后，需通过任务状态或设备反馈确认结果。

### 2.2 消息类型与数组

| 表示方式 | 说明 |
|---|---|
| `T[]` | 元素类型为 `T` 的变长数组。 |
| `T[N]` | 固定长度为 N 的数组。 |
| `T[<=N]` | 最多包含 N 个元素的变长数组。 |
| 自定义消息 | 按类型名查阅[消息数据结构](#61-消息数据结构)。消息字段按定义顺序排列。 |

### 2.3 话题与 QoS

| 项目 | 说明 |
|---|---|
| 订阅 | 应用接收控制器发布的状态或传感器数据。 |
| 发布 | 应用向控制器发送运动或配置指令。 |
| 状态订阅 | 只关心最新状态时，可使用 `BEST_EFFORT`、`VOLATILE` 和 `KEEP_LAST(1)`。 |
| 事件订阅 | 按事件处理要求选择队列深度和可靠性，确保与发布端的 QoS 兼容。 |

## 3. 机械臂服务

| 服务分组 | 接口数 | 功能 |
|---|---|---|
| [`Robot/Model`](#31-robotmodel) | 25 | 模型、工具和安装位姿。 |
| [`Robot/State`](#32-robotstate) | 22 | 关节、末端和故障状态。 |
| [`Robot/Motion`](#33-robotmotion) | 14 | 轨迹、速度和伺服控制。 |
| [`Robot/Force`](#34-robotforce) | 18 | 力控参数与拖动示教。 |
| [`Robot/Algo`](#35-robotalgo) | 17 | 运动学、动力学和负载标定。 |
| [`Robot/Manager`](#36-robotmanager) | 21 | 电源、安全、通信标识和固件升级。 |
| [`Robot/Io`](#37-robotio) | 8 | 控制柜和工具板的输入输出。 |
| [`Robot/Eef`](#38-roboteef) | 11 | 工具板 EG2 夹爪的控制与反馈。 |
| [`Robot/Calibration`](#39-robotcalibration) | 5 | 关节摩擦辨识任务和结果。 |

### 3.1 Robot/Model

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<robot_id>/Robot/Model/GetAllJointDOF`<br>`modi_system_msgs/srv/GetAllJointDOF` | — | `int32 value` | 全部关节自由度。 |
| `/<robot_id>/Robot/Model/GetActuatorJointDOF`<br>`modi_system_msgs/srv/GetActuatorJointDOF` | — | `int32 value` | 执行关节自由度。 |
| `/<robot_id>/Robot/Model/GetAllJointNames`<br>`modi_system_msgs/srv/GetAllJointNames` | — | `string[] names` | 全部关节名称。 |
| `/<robot_id>/Robot/Model/GetActuatorJointNames`<br>`modi_system_msgs/srv/GetActuatorJointNames` | — | `string[] names` | 执行关节名称和顺序。 |
| `/<robot_id>/Robot/Model/GetActuatorJointLimits`<br>`modi_system_msgs/srv/GetActuatorJointLimits` | — | `float64[] lower_limits` · `float64[] upper_limits` | 关节下限和上限（rad）。 |
| `/<robot_id>/Robot/Model/GetActuatorJointVelocityLimits`<br>`modi_system_msgs/srv/GetActuatorJointVelocityLimits` | — | `float64[] limits` | 关节速度上限（rad/s）。 |
| `/<robot_id>/Robot/Model/GetActuatorJointCurrentLimits`<br>`modi_system_msgs/srv/GetActuatorJointCurrentLimits` | — | `float64[] limits` | 关节电流上限（A）。 |
| `/<robot_id>/Robot/Model/GetActuatorJointAccelerationLimits`<br>`modi_system_msgs/srv/GetActuatorJointAccelerationLimits` | — | `float64[] limits` | 关节加速度上限（rad/s²）。 |
| `/<robot_id>/Robot/Model/GetEndEffectorVelocityLimits`<br>`modi_system_msgs/srv/GetEndEffectorVelocityLimits` | — | `float64[] translation_limits` · `float64[] rotation_limits` | 末端线速度和角速度上限。 |
| `/<robot_id>/Robot/Model/GetEndEffectorNames`<br>`modi_system_msgs/srv/GetEndEffectorNames` | — | `string[] names` | 末端名称。 |
| `/<robot_id>/Robot/Model/GetRobotName`<br>`modi_system_msgs/srv/GetRobotName` | — | `string name` | 机型名称。 |
| `/<robot_id>/Robot/Model/GetArmNames`<br>`modi_system_msgs/srv/GetArmNames` | — | `string[] names` | 物理臂名。 |
| `/<robot_id>/Robot/Model/AddToolModel`<br>`modi_system_msgs/srv/AddToolModel` | `string tool_name` · `string end_effector_name` · `Pose frame` · `float64 payload_mass` · `Vector3d payload_com` · `RotationMatrix payload_inertia` | — | 添加工具模型。 |
| `/<robot_id>/Robot/Model/RemoveToolModel`<br>`modi_system_msgs/srv/RemoveToolModel` | `string tool_name` | — | 移除工具模型。 |
| `/<robot_id>/Robot/Model/GetTcpOffset`<br>`modi_system_msgs/srv/GetTcpOffset` | `string end_effector_name` · `string tool_name` | `Pose result_pose` | 指定工具的 TCP 偏移。 |
| `/<robot_id>/Robot/Model/GetPayload`<br>`modi_system_msgs/srv/GetPayload` | `string end_effector_name` · `string tool_name` | `float64 mass` · `Vector3d com` · `RotationMatrix inertia` | 负载质量、质心和惯量。 |
| `/<robot_id>/Robot/Model/GetControlPeriod`<br>`modi_system_msgs/srv/GetControlPeriod` | — | `float64 value` | 控制周期（s）。 |
| `/<robot_id>/Robot/Model/LoadCollisionPairs`<br>`modi_system_msgs/srv/LoadCollisionPairs` | `string path` | — | 从控制器可访问的路径加载碰撞对。 |
| `/<robot_id>/Robot/Model/RemoveAllCollisionPairs`<br>`modi_system_msgs/srv/RemoveAllCollisionPairs` | — | — | 清空碰撞对。 |
| `/<robot_id>/Robot/Model/SetInstallationPosition`<br>`modi_system_msgs/srv/SetInstallationPosition` | `Pose[] poses` | — | 设置安装位姿。 |
| `/<robot_id>/Robot/Model/GetFirmwareVersions`<br>`modi_system_msgs/srv/GetFirmwareVersions` | — | `string[] joint_protocol_versions` · `string[] joint_firmware_versions` · `string[] joint_hardware_versions` · `string[] base_protocol_versions` · `string[] base_firmware_versions` · `string[] base_hardware_versions` · `string[] tool_protocol_versions` · `string[] tool_firmware_versions` · `string[] tool_hardware_versions` | 关节、基座和工具板版本信息。 |
| `/<robot_id>/Robot/Model/GetJointCollisionResiduals`<br>`modi_system_msgs/srv/GetJointCollisionResiduals` | `string arm_name` | `float64[] residuals_a` | 各关节碰撞残差（A）。 |
| `/<robot_id>/Robot/Model/GetJointFrictionParams`<br>`modi_system_msgs/srv/GetJointFrictionParams` | `string arm_name` | `DoubleArray[] params` | 关节摩擦参数。 |
| `/<robot_id>/Robot/Model/SetCollisionResiduals`<br>`modi_system_msgs/srv/SetCollisionResiduals` | `string arm_name` · `float64[] residuals_a` | — | 写入碰撞残差（A）。 |
| `/<robot_id>/Robot/Model/SetJointFrictionParams`<br>`modi_system_msgs/srv/SetJointFrictionParams` | `string arm_name` · `DoubleArray[] params` | — | 写入关节摩擦参数。 |

### 3.2 Robot/State

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<robot_id>/Robot/State/GetControlMode`<br>`modi_system_msgs/srv/GetControlMode` | — | `int32[] modes` | 按臂读取当前[控制模式](#56-系统状态机)。 |
| `/<robot_id>/Robot/State/GetActuatorJointPositions`<br>`modi_system_msgs/srv/GetActuatorJointPositions` | — | `float64[] values` | 关节角度（rad）。 |
| `/<robot_id>/Robot/State/GetActuatorJointVelocities`<br>`modi_system_msgs/srv/GetActuatorJointVelocities` | — | `float64[] values` | 关节速度（rad/s）。 |
| `/<robot_id>/Robot/State/GetActuatorJointAccelerations`<br>`modi_system_msgs/srv/GetActuatorJointAccelerations` | — | `float64[] values` | 关节加速度（rad/s²）。 |
| `/<robot_id>/Robot/State/GetActuatorJointTorquesData`<br>`modi_system_msgs/srv/GetActuatorJointTorquesData` | — | `float64[] values` | 关节力矩（N·m）。 |
| `/<robot_id>/Robot/State/GetJointsCurrents`<br>`modi_system_msgs/srv/GetJointsCurrents` | — | `float64[] values` | 电流（A）。 |
| `/<robot_id>/Robot/State/GetJointsVoltages`<br>`modi_system_msgs/srv/GetJointsVoltages` | — | `float64[] values` | 电压（V）。 |
| `/<robot_id>/Robot/State/GetJointsTemperatures`<br>`modi_system_msgs/srv/GetJointsTemperatures` | — | `float64[] values` | 温度（℃）。 |
| `/<robot_id>/Robot/State/CheckActuatorJointLimits`<br>`modi_system_msgs/srv/CheckActuatorJointLimits` | — | `bool[] values` | 各关节限位标志。 |
| `/<robot_id>/Robot/State/GetServoState`<br>`modi_system_msgs/srv/GetServoState` | — | `uint32[] values` | 读取关节[伺服状态](#53-servostate)。 |
| `/<robot_id>/Robot/State/GetJointFaultCode`<br>`modi_system_msgs/srv/GetJointFaultCode` | — | `uint32[] values` | 读取关节[故障码](#54-faultcode)。 |
| `/<robot_id>/Robot/State/GetJointEmcyCode`<br>`modi_system_msgs/srv/GetJointEmcyCode` | — | `uint32[] values` | 读取并消费关节紧急报文，无事件时对应值为 0。 |
| `/<robot_id>/Robot/State/GetJointWarningCode`<br>`modi_system_msgs/srv/GetJointWarningCode` | — | `uint32[] values` | 读取关节[警告码](#55-warningcode)。 |
| `/<robot_id>/Robot/State/GetEndEffectorPoses`<br>`modi_system_msgs/srv/GetEndEffectorPoses` | — | `Pose[] poses` | 各 TCP 在世界系的 xyzRPY（m、rad）。 |
| `/<robot_id>/Robot/State/GetEndEffectorTwists`<br>`modi_system_msgs/srv/GetEndEffectorTwists` | — | `TwistData[] twists` | 各 TCP 在世界系的线速度和角速度（m/s、rad/s）。 |
| `/<robot_id>/Robot/State/GetEndEffectorAccels`<br>`modi_system_msgs/srv/GetEndEffectorAccels` | — | `TwistData[] accels` | 各 TCP 在世界系的线加速度和角加速度（m/s²、rad/s²）。 |
| `/<robot_id>/Robot/State/GetEndEffectorWrenchesData`<br>`modi_system_msgs/srv/GetEndEffectorWrenchesData` | — | `WrenchData[] wrenches` | 末端力和力矩（N、N·m）。 |
| `/<robot_id>/Robot/State/GetComPose`<br>`modi_system_msgs/srv/GetComPose` | — | `Pose[] result_poses` | 质心位姿。 |
| `/<robot_id>/Robot/State/GetFbasePosition`<br>`modi_system_msgs/srv/GetFbasePosition` | — | `Pose[] result_poses` | 浮动基座位姿。 |
| `/<robot_id>/Robot/State/SelfCollisionsDetection`<br>`modi_system_msgs/srv/SelfCollisionsDetection` | — | `CollisionInfoData[] collisions` | 碰撞对象名称对。 |
| `/<robot_id>/Robot/State/CollisionDetection`<br>`modi_system_msgs/srv/CollisionDetection` | — | `bool[] collision_status` | 碰撞检测标志。 |
| `/<robot_id>/Robot/State/GetCurrentArmAngles`<br>`modi_system_msgs/srv/GetCurrentArmAngles` | — | `float64[] arm_angles` | 臂角（rad）。 |

### 3.3 Robot/Motion

关节目标按执行关节顺序排列，末端目标按机械臂顺序排列。通过 `GetPlannerStatus` 和实际反馈确认执行结果。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<robot_id>/Robot/Motion/MoveJoint`<br>`modi_system_msgs/srv/MoveJoint` | `float64[] joint_positions` · `float64 velocity` · `float64 acceleration` · `bool blocked` | — | 关节空间点到点运动。 |
| `/<robot_id>/Robot/Motion/MoveLine`<br>`modi_system_msgs/srv/MoveLine` | `Pose[] target_poses` · `float64 velocity` · `float64 acceleration` · `bool blocked` · `bool has_arm_angles` · `float64[] arm_angles` · `int16[] arm_angle_directions` · `float64[] arm_angle_velocities` · `float64[] arm_angle_accelerations` | — | 末端直线运动。 |
| `/<robot_id>/Robot/Motion/MoveLineWaypoints`<br>`modi_system_msgs/srv/MoveLineWaypoints` | `DoubleArray[] waypoints` · `float64 velocity` · `float64 acceleration` · `float64 blend_radius` | — | 带圆角的多路点直线运动，圆角半径单位 m。 |
| `/<robot_id>/Robot/Motion/MoveSpline`<br>`modi_system_msgs/srv/MoveSpline` | `DoubleArray[] waypoints` · `float64 velocity` · `float64 acceleration` | — | 样条路点运动。 |
| `/<robot_id>/Robot/Motion/GetPlannerStatus`<br>`modi_system_msgs/srv/GetPlannerStatus` | — | `int32 status` | 读取[运动规划状态](#51-plannerstatus)。 |
| `/<robot_id>/Robot/Motion/MovePose`<br>`modi_system_msgs/srv/MovePose` | `Pose[] target_poses` · `float64 velocity` · `float64 acceleration` · `bool blocked` | — | 移动至目标位姿。 |
| `/<robot_id>/Robot/Motion/MoveCircle`<br>`modi_system_msgs/srv/MoveCircle` | `Pose[] via_point1` · `Pose[] via_point2` · `float64[] alpha` · `float64 velocity` · `float64 acceleration` · `bool blocked` | — | 经两个途经位姿执行圆弧运动。 |
| `/<robot_id>/Robot/Motion/SpeedLine`<br>`modi_system_msgs/srv/SpeedLine` | `TwistData[] target_twists` · `float64 acceleration` | — | 控制世界系 TCP 线速度和角速度。 |
| `/<robot_id>/Robot/Motion/SpeedJoint`<br>`modi_system_msgs/srv/SpeedJoint` | `float64[] joint_velocities` · `float64 acceleration` | — | 关节速度控制。 |
| `/<robot_id>/Robot/Motion/ServoLine`<br>`modi_system_msgs/srv/ServoLine` | `Pose[] target_poses` · `float64 period` | — | 世界系 TCP 目标位姿和伺服周期（s），用于位置伺服或笛卡尔阻抗。 |
| `/<robot_id>/Robot/Motion/ServoJoint`<br>`modi_system_msgs/srv/ServoJoint` | `float64[] target_joints` · `float64 period` · `float64[] target_velocity` · `float64[] target_acceleration` | — | 关节伺服，周期单位 s。 |
| `/<robot_id>/Robot/Motion/StopMotion`<br>`modi_system_msgs/srv/StopMotion` | `float64 acceleration` | — | 按给定减速度停止运动。 |
| `/<robot_id>/Robot/Motion/FollowJoint`<br>`modi_system_msgs/srv/FollowJoint` | `float64[] joint_positions` · `float64 velocity` · `float64 acceleration` | — | 跟随关节目标。 |
| `/<robot_id>/Robot/Motion/FollowPose`<br>`modi_system_msgs/srv/FollowPose` | `Pose[] target_poses` · `float64 velocity` · `float64 acceleration` | — | 跟随末端位姿。 |

### 3.4 Robot/Force

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<robot_id>/Robot/Force/FcEnable`<br>`modi_system_msgs/srv/FcEnable` | `int32 controller_type` | — | 启用指定的[力控控制器](#52-controllertype)。 |
| `/<robot_id>/Robot/Force/FcDisable`<br>`modi_system_msgs/srv/FcDisable` | — | — | 退出力控。 |
| `/<robot_id>/Robot/Force/EnableFreeDrive`<br>`modi_system_msgs/srv/EnableFreeDrive` | `string arm_name` | — | 启用指定臂的拖动示教。 |
| `/<robot_id>/Robot/Force/DisableFreeDrive`<br>`modi_system_msgs/srv/DisableFreeDrive` | `string arm_name` | — | 退出指定臂的拖动示教。 |
| `/<robot_id>/Robot/Force/IsFreeDriveEnabled`<br>`modi_system_msgs/srv/IsFreeDriveEnabled` | `string arm_name` | `bool enabled` | 查询指定臂是否在拖动。 |
| `/<robot_id>/Robot/Force/GetBaseGravity`<br>`modi_system_msgs/srv/GetBaseGravity` | `string arm_name` | `float64[] gravity` | 基座系重力向量。 |
| `/<robot_id>/Robot/Force/SetTaskFrame`<br>`modi_system_msgs/srv/SetTaskFrame` | `int32[] types` · `Pose[] frame_offsets` | — | 设置任务坐标系。 |
| `/<robot_id>/Robot/Force/SetRefPoint`<br>`modi_system_msgs/srv/SetRefPoint` | `Pose[] ref_points` | — | 设置参考点。 |
| `/<robot_id>/Robot/Force/SetGoalWrench`<br>`modi_system_msgs/srv/SetGoalWrench` | `WrenchData[] wrenches` | — | 设置目标力和力矩。 |
| `/<robot_id>/Robot/Force/SetWrenchThreshold`<br>`modi_system_msgs/srv/SetWrenchThreshold` | `WrenchData[] wrenches` | — | 设置力和力矩阈值。 |
| `/<robot_id>/Robot/Force/SetWrenchOffset`<br>`modi_system_msgs/srv/SetWrenchOffset` | `WrenchData[] wrenches` | — | 设置力和力矩偏置。 |
| `/<robot_id>/Robot/Force/SetCartesianSelectVector`<br>`modi_system_msgs/srv/SetCartesianSelectVector` | `BoolArray[] selects` | — | 设置笛卡尔方向选择。 |
| `/<robot_id>/Robot/Force/SetJointSelectVector`<br>`modi_system_msgs/srv/SetJointSelectVector` | `bool[] selects` | — | 选择受控关节。 |
| `/<robot_id>/Robot/Force/SetCartesianFcParams`<br>`modi_system_msgs/srv/SetCartesianFcParams` | `DoubleArray[] damps` · `DoubleArray[] stiffnesses` | — | 设置笛卡尔阻尼和刚度。 |
| `/<robot_id>/Robot/Force/SetJointFcParams`<br>`modi_system_msgs/srv/SetJointFcParams` | `float64[] damps` · `float64[] stiffnesses` | — | 设置关节阻尼和刚度。 |
| `/<robot_id>/Robot/Force/SetNullSpaceParams`<br>`modi_system_msgs/srv/SetNullSpaceParams` | `float64[] damps` · `float64[] stiffnesses` | — | 设置零空间控制参数。 |
| `/<robot_id>/Robot/Force/GetGoalWrenches`<br>`modi_system_msgs/srv/GetGoalWrenches` | — | `WrenchData[] wrenches` | 目标力和力矩。 |
| `/<robot_id>/Robot/Force/GetRefPointWrenches`<br>`modi_system_msgs/srv/GetRefPointWrenches` | — | `WrenchData[] wrenches` | 参考点的力和力矩。 |

### 3.5 Robot/Algo

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<robot_id>/Robot/Algo/FkPosSolver`<br>`modi_system_msgs/srv/FkPosSolver` | `float64[] joint_positions` | `Pose[] result_poses` | 正解返回世界系 TCP 位姿。 |
| `/<robot_id>/Robot/Algo/FkSolver`<br>`modi_system_msgs/srv/FkSolver` | `float64[] joint_positions` · `float64[] joint_velocities` · `float64[] joint_accelerations` | `Pose[] result_poses` · `TwistData[] result_twists` · `TwistData[] result_accelerations` | 正解返回世界系 TCP 位姿、速度和加速度。 |
| `/<robot_id>/Robot/Algo/IdSolver`<br>`modi_system_msgs/srv/IdSolver` | `float64[] joint_positions` · `float64[] joint_velocities` · `float64[] joint_accelerations` | `float64[] result_joint_torques` | 逆动力学，返回关节力矩。 |
| `/<robot_id>/Robot/Algo/SetFrameTaskWeight`<br>`modi_system_msgs/srv/SetFrameTaskWeight` | `string frame_name` · `string task_type` · `float64 position_weight` · `float64 orientation_weight` | — | 设置坐标系任务权重。 |
| `/<robot_id>/Robot/Algo/GetFrameTaskWeight`<br>`modi_system_msgs/srv/GetFrameTaskWeight` | `string frame_name` | `string task_type` · `float64 position_weight` · `float64 orientation_weight` | 任务类型、位置和姿态权重。 |
| `/<robot_id>/Robot/Algo/SetPostureJointWeight`<br>`modi_system_msgs/srv/SetPostureJointWeight` | `string joint_name` · `float64 weight` | — | 设置关节姿态权重。 |
| `/<robot_id>/Robot/Algo/GetPostureJointWeight`<br>`modi_system_msgs/srv/GetPostureJointWeight` | `string joint_name` | `float64 weight` | 关节姿态权重。 |
| `/<robot_id>/Robot/Algo/SetKineticEnergyTaskWeight`<br>`modi_system_msgs/srv/SetKineticEnergyTaskWeight` | `float64 weight` | — | 设置动能任务权重。 |
| `/<robot_id>/Robot/Algo/GetKineticEnergyTaskWeight`<br>`modi_system_msgs/srv/GetKineticEnergyTaskWeight` | — | `float64 weight` | 动能任务权重。 |
| `/<robot_id>/Robot/Algo/SetComConstraintSquareSize`<br>`modi_system_msgs/srv/SetComConstraintSquareSize` | `float64 side_length` | — | 设置质心约束边长。 |
| `/<robot_id>/Robot/Algo/GetComConstraintSquareSize`<br>`modi_system_msgs/srv/GetComConstraintSquareSize` | — | `float64 side_length` | 质心约束区域边长。 |
| `/<robot_id>/Robot/Algo/MaskDof`<br>`modi_system_msgs/srv/MaskDof` | `string joint_name` | — | 屏蔽指定自由度。 |
| `/<robot_id>/Robot/Algo/UnmaskDof`<br>`modi_system_msgs/srv/UnmaskDof` | `string joint_name` | — | 解除自由度屏蔽。 |
| `/<robot_id>/Robot/Algo/CalibrationPayload`<br>`modi_system_msgs/srv/CalibrationPayload` | `Pose sensor_in_flange` · `Pose[] poses` · `WrenchData[] sensor_datas` | `float64 payload_mass` · `Vector3d payload_com` · `RotationMatrix payload_inertia` · `DataFeatureData[] errors` · `WrenchData wrench_offsets` | 标定负载，返回质量、质心、惯量和力偏置。 |
| `/<robot_id>/Robot/Algo/CalArmAngle`<br>`modi_system_msgs/srv/CalArmAngle` | `float64[] joint_positions` | `float64[] arm_angles` | 计算臂角（rad）。 |
| `/<robot_id>/Robot/Algo/SolveIk`<br>`modi_system_msgs/srv/SolveIk` | `float64[] ref_joint_positions` · `float64[] ref_joint_velocities` · `Pose[] target_poses` · `bool has_arm_angle` · `float64 arm_angle` · `float64 max_position_error` · `float64 max_orientation_error` · `int32 max_iterations` | `float64[] result_joint_positions` · `float64[] result_joint_velocities` · `float64[] result_joint_accelerations` · `float64[] psi_selected` | 逆解，返回位置、速度、加速度和选定臂角。 |
| `/<robot_id>/Robot/Algo/SolveIkPos`<br>`modi_system_msgs/srv/SolveIkPos` | `float64[] ref_joint_positions` · `Pose[] target_poses` · `bool has_arm_angle` · `float64 arm_angle` · `float64 max_position_error` · `float64 max_orientation_error` · `int32 max_iterations` | `float64[] result_joint_positions` · `float64[] psi_selected` | 位置逆解，返回关节角和选定臂角。 |

### 3.6 Robot/Manager

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<robot_id>/Robot/Manager/PowerOn`<br>`modi_system_msgs/srv/PowerOn` | — | — | 上电。 |
| `/<robot_id>/Robot/Manager/PowerOff`<br>`modi_system_msgs/srv/PowerOff` | — | — | 下电。 |
| `/<robot_id>/Robot/Manager/BrakeRelease`<br>`modi_system_msgs/srv/BrakeRelease` | — | — | 释放抱闸。 |
| `/<robot_id>/Robot/Manager/BrakeLock`<br>`modi_system_msgs/srv/BrakeLock` | — | — | 锁定抱闸。 |
| `/<robot_id>/Robot/Manager/ClearFaults`<br>`modi_system_msgs/srv/ClearFaults` | — | — | 清故障。 |
| `/<robot_id>/Robot/Manager/GetCollisionSensitivity`<br>`modi_system_msgs/srv/GetCollisionSensitivity` | `string arm_name` | `int32 sensitivity` | 碰撞灵敏度。 |
| `/<robot_id>/Robot/Manager/SetCollisionSensitivity`<br>`modi_system_msgs/srv/SetCollisionSensitivity` | `int32 sensitivity` · `string arm_name` | — | 设置碰撞灵敏度。 |
| `/<robot_id>/Robot/Manager/GetRobotDomainId`<br>`modi_system_msgs/srv/GetRobotDomainId` | — | `int32 domain_id` | 读取配置的 DDS 域号。 |
| `/<robot_id>/Robot/Manager/SetRobotDomainId`<br>`modi_system_msgs/srv/SetRobotDomainId` | `int32 domain_id` | — | 保存 DDS 域号，重启后生效。 |
| `/<robot_id>/Robot/Manager/Estop`<br>`modi_system_msgs/srv/Estop` | `bool trigger` | — | `true` 触发软件急停，`false` 请求解除。 |
| `/<robot_id>/Robot/Manager/GetSafetyState`<br>`modi_system_msgs/srv/GetSafetyState` | — | `int32 state` | 读取[安全状态](#56-系统状态机)。 |
| `/<robot_id>/Robot/Manager/GetRobotState`<br>`modi_system_msgs/srv/GetRobotState` | — | `int32 state` | 读取[机器人状态](#56-系统状态机)。 |
| `/<robot_id>/Robot/Manager/ClearCollision`<br>`modi_system_msgs/srv/ClearCollision` | — | — | 清除碰撞状态。 |
| `/<robot_id>/Robot/Manager/GetJointControlParams`<br>`modi_system_msgs/srv/GetJointControlParams` | `string joint_name` | `uint8[<=11] param_ids` · `uint16[<=11] values` | 按相同下标读取控制参数编号 `param_ids` 和对应的 `values`。 |
| `/<robot_id>/Robot/Manager/GetRobotId`<br>`modi_system_msgs/srv/GetRobotId` | — | `string robot_id` | 机器人 ID。 |
| `/<robot_id>/Robot/Manager/SetJointControlParams`<br>`modi_system_msgs/srv/SetJointControlParams` | `string joint_name` · `uint8[<=11] param_ids` · `uint16[<=11] values` | — | 参数编号和数值按下标一一对应，最多 11 项。 |
| `/<robot_id>/Robot/Manager/SetJointMechanicalZero`<br>`modi_system_msgs/srv/SetJointMechanicalZero` | `string joint_name` | — | 设置机械零点。 |
| `/<robot_id>/Robot/Manager/SetRobotId`<br>`modi_system_msgs/srv/SetRobotId` | `string robot_id` | — | 修改设备 ID。 |

#### 3.6.1 关节与板卡固件升级

升级前须将整机下使能并确认安全状态正常。任务状态 1～5 依次表示排队、传输、验证、成功和失败。查询成功后仍需检查任务状态和操作错误码。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<robot_id>/Robot/Manager/StartJointFirmwareUpgrade`<br>`modi_system_msgs/srv/StartJointFirmwareUpgrade` | `string joint_name` · `uint8[<=524288] firmware` · `string expected_version` | `uint64 job_id` | 启动关节固件升级并返回任务号。 |
| `/<robot_id>/Robot/Manager/StartBoardFirmwareUpgrade`<br>`modi_system_msgs/srv/StartBoardFirmwareUpgrade` | `string arm_name` · `uint8 board_type` · `uint8[<=524288] firmware` | `uint64 job_id` | 启动板卡固件升级并返回任务号。板卡类型 2 为再生制动板，3 为工具 IO 板。 |
| `/<robot_id>/Robot/Manager/GetJointFirmwareUpgradeStatus`<br>`modi_system_msgs/srv/GetJointFirmwareUpgradeStatus` | `uint64 job_id` | `int32 status` · `int32 operation_error_code` · `string observed_version` | 读取升级任务状态、操作错误码和检测到的版本号。 |

### 3.7 Robot/Io

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<robot_id>/Robot/Io/SetBoardDo`<br>`modi_system_msgs/srv/SetBoardDo` | `uint32 channel` · `bool value` | — | 设置控制板输出。 |
| `/<robot_id>/Robot/Io/GetBoardDi`<br>`modi_system_msgs/srv/GetBoardDi` | — | `bool[] values` | 控制板数字输入。 |
| `/<robot_id>/Robot/Io/GetBoardDo`<br>`modi_system_msgs/srv/GetBoardDo` | — | `bool[] values` | 控制板数字输出。 |
| `/<robot_id>/Robot/Io/SetToolDo`<br>`modi_system_msgs/srv/SetToolDo` | `uint32 channel` · `bool value` | — | 设置工具板输出。 |
| `/<robot_id>/Robot/Io/GetToolDi`<br>`modi_system_msgs/srv/GetToolDi` | — | `bool[] values` | 工具板数字输入。 |
| `/<robot_id>/Robot/Io/GetToolDo`<br>`modi_system_msgs/srv/GetToolDo` | — | `bool[] values` | 工具板数字输出。 |
| `/<robot_id>/Robot/Io/GetToolAi`<br>`modi_system_msgs/srv/GetToolAi` | — | `float64[] values` | 工具板模拟输入。 |
| `/<robot_id>/Robot/Io/GetToolButton`<br>`modi_system_msgs/srv/GetToolButton` | — | `bool[] values` | 工具板按键状态。 |

### 3.8 Robot/Eef

`arm_name` 使用 `GetArmNames` 返回的机械臂名称。目标开度和速度使用 1～100 的整数百分比，反馈开度的标称范围为 0～1000。开度模式的力度为 100～1000 的原始值，力控夹取的阈值为 50～1000 gf。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<robot_id>/Robot/Eef/GetToolGripperOpening`<br>`modi_system_msgs/srv/GetToolGripperOpening` | `string arm_name` | `uint16 opening` | 读取实际开度，原始值除以 10 得到百分比。 |
| `/<robot_id>/Robot/Eef/GetToolGripperTemperature`<br>`modi_system_msgs/srv/GetToolGripperTemperature` | `string arm_name` | `int16 temperature_c` | 驱动器温度（℃）。 |
| `/<robot_id>/Robot/Eef/GetToolGripperFaultCode`<br>`modi_system_msgs/srv/GetToolGripperFaultCode` | `string arm_name` | `uint16 fault_code` | 原始故障位图。 |
| `/<robot_id>/Robot/Eef/GetToolGripperStatus`<br>`modi_system_msgs/srv/GetToolGripperStatus` | `string arm_name` | `uint16 status` | 读取[夹爪运行状态](#56-系统状态机)。 |
| `/<robot_id>/Robot/Eef/SetToolGripperPosition`<br>`modi_system_msgs/srv/SetToolGripperPosition` | `string arm_name` · `uint16 opening` | — | 设置目标开度 1～100%。 |
| `/<robot_id>/Robot/Eef/SetToolGripperPositionWithParameters`<br>`modi_system_msgs/srv/SetToolGripperPositionWithParameters` | `string arm_name` · `uint16 opening` · `uint16 force` · `uint16 speed` · `bool continuous` | — | 指定开度、力度原始值、速度和持续夹取模式。 |
| `/<robot_id>/Robot/Eef/SetToolGripperForceAndSpeed`<br>`modi_system_msgs/srv/SetToolGripperForceAndSpeed` | `string arm_name` · `uint16 force` · `uint16 speed` | — | 设置力度原始值和速度，不触发开合。 |
| `/<robot_id>/Robot/Eef/SetToolGripperCatch`<br>`modi_system_msgs/srv/SetToolGripperCatch` | `string arm_name` · `uint16 speed` · `uint16 force` · `bool continuous` | — | 夹取，速度 1～100%，力度 50～1000 gf。 |
| `/<robot_id>/Robot/Eef/SetToolGripperRelease`<br>`modi_system_msgs/srv/SetToolGripperRelease` | `string arm_name` · `uint16 speed` | — | 按速度百分比松开。 |
| `/<robot_id>/Robot/Eef/SetToolGripperStop`<br>`modi_system_msgs/srv/SetToolGripperStop` | `string arm_name` · `bool stop` | — | 请求停止，仅支持 `true`。 |
| `/<robot_id>/Robot/Eef/ClearToolGripperFault`<br>`modi_system_msgs/srv/ClearToolGripperFault` | `string arm_name` | — | 清除夹爪可恢复故障。 |

### 3.9 Robot/Calibration

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<robot_id>/Robot/Calibration/CancelCalibration`<br>`modi_system_msgs/srv/CancelCalibration` | `string arm_name` | — | 请求取消辨识。 |
| `/<robot_id>/Robot/Calibration/FrictionIdentificationEnable`<br>`modi_system_msgs/srv/FrictionIdentificationEnable` | `string arm_name` | — | 启动单臂辨识。 |
| `/<robot_id>/Robot/Calibration/GetCalibrationStatus`<br>`modi_system_msgs/srv/GetCalibrationStatus` | `string arm_name` | `int32 status` · `int32 operation_error_code` | 读取辨识任务状态和操作错误码。 |
| `/<robot_id>/Robot/Calibration/GetFrictionIdentificationResult`<br>`modi_system_msgs/srv/GetFrictionIdentificationResult` | `string arm_name` | `DoubleArray[] identified_params` · `float64[] residuals_a` | 每关节五项摩擦参数和残差（A）。 |
| `/<robot_id>/Robot/Calibration/StartFrictionIdentification`<br>`modi_system_msgs/srv/StartFrictionIdentification` | `string[] arm_names` | — | 启动指定臂组的辨识任务。 |

## 4. 底盘服务

| 服务分组 | 接口数 | 功能 |
|---|---|---|
| [`Chassis/Model`](#41-chassismodel) | 24 | 底盘型号、轮组、运动限制、地图加载与编辑。 |
| [`Chassis/State`](#42-chassisstate) | 27 | 关节、定位、导航、电池和传感器状态。 |
| [`Chassis/Motion`](#43-chassismotion) | 12 | 速度控制、地图导航、停车和自动回充。 |
| [`Chassis/Manager`](#44-chassismanager) | 21 | 电源、安全、通信标识、建图和定位。 |
| [`Chassis/SLAM`](#45-chassisslam) | 2 | 充电桩位查询和设置。 |

### 4.1 Chassis/Model

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<chassis_id>/Chassis/Model/GetSteeringJointNames`<br>`modi_system_msgs/srv/GetChassisSteeringJointNames` | — | `string[] names` | 转向关节名称。 |
| `/<chassis_id>/Chassis/Model/GetWheelJointNames`<br>`modi_system_msgs/srv/GetChassisWheelJointNames` | — | `string[] names` | 轮关节名称。 |
| `/<chassis_id>/Chassis/Model/GetWheelCount`<br>`modi_system_msgs/srv/GetChassisWheelCount` | — | `int32 value` | 轮组数量。 |
| `/<chassis_id>/Chassis/Model/GetSteeringPositionLimits`<br>`modi_system_msgs/srv/GetChassisSteeringPositionLimits` | — | `float64[] lower_limits` · `float64[] upper_limits` | 各转向关节的下限和上限（rad）。 |
| `/<chassis_id>/Chassis/Model/GetWheelMountPoses`<br>`modi_system_msgs/srv/GetChassisWheelMountPoses` | — | `Vector3d[] poses` | 读取驱动轮在 `base_link` 坐标系中的轮心位置，单位 m。 |
| `/<chassis_id>/Chassis/Model/GetWheelRadius`<br>`modi_system_msgs/srv/GetChassisWheelRadius` | — | `float64 value` | 轮半径（m）。 |
| `/<chassis_id>/Chassis/Model/GetControlPeriod`<br>`modi_system_msgs/srv/GetChassisControlPeriod` | — | `float64 value` | 控制周期（s）。 |
| `/<chassis_id>/Chassis/Model/GetFirmwareVersions`<br>`modi_system_msgs/srv/GetChassisFirmwareVersions` | — | `string[] wheel_protocol_versions` · `string[] wheel_firmware_versions` · `string[] wheel_hardware_versions` · `string[] steering_protocol_versions` · `string[] steering_firmware_versions` · `string[] steering_hardware_versions` | 轮毂和转向关节各自的协议、固件和硬件版本。 |
| `/<chassis_id>/Chassis/Model/GetMaxBaseLinearSpeed`<br>`modi_system_msgs/srv/GetChassisMaxBaseLinearSpeed` | — | `float64 value` | 线速度上限（m/s）。 |
| `/<chassis_id>/Chassis/Model/GetMaxBaseAngularSpeed`<br>`modi_system_msgs/srv/GetChassisMaxBaseAngularSpeed` | — | `float64 value` | 角速度上限（rad/s）。 |
| `/<chassis_id>/Chassis/Model/GetMaxBaseLinearAccel`<br>`modi_system_msgs/srv/GetChassisMaxBaseLinearAccel` | — | `float64 value` | 线加速度上限（m/s²）。 |
| `/<chassis_id>/Chassis/Model/GetMaxBaseAngularAccel`<br>`modi_system_msgs/srv/GetChassisMaxBaseAngularAccel` | — | `float64 value` | 角加速度上限（rad/s²）。 |
| `/<chassis_id>/Chassis/Model/SetMaxBaseLinearSpeed`<br>`modi_system_msgs/srv/SetChassisMaxBaseLinearSpeed` | `float64 value` | — | 设置线速度上限。 |
| `/<chassis_id>/Chassis/Model/SetMaxBaseAngularSpeed`<br>`modi_system_msgs/srv/SetChassisMaxBaseAngularSpeed` | `float64 value` | — | 设置角速度上限。 |
| `/<chassis_id>/Chassis/Model/SetMaxBaseLinearAccel`<br>`modi_system_msgs/srv/SetChassisMaxBaseLinearAccel` | `float64 value` | — | 设置线加速度上限。 |
| `/<chassis_id>/Chassis/Model/SetMaxBaseAngularAccel`<br>`modi_system_msgs/srv/SetChassisMaxBaseAngularAccel` | `float64 value` | — | 设置角加速度上限。 |
| `/<chassis_id>/Chassis/Model/AddMapLine`<br>`modi_system_msgs/srv/AddMapLine` | `float64 start_x` · `float64 start_y` · `float64 end_x` · `float64 end_y` · `float64 line_width` | `int32 changed_cells` · `int32 current_sequence_id` | 添加线段障碍。 |
| `/<chassis_id>/Chassis/Model/AddMapPolygon`<br>`modi_system_msgs/srv/AddMapPolygon` | `bool fill` · `float64 line_width` · `modi_system_msgs/SlamPoint2D[] vertices` | `int32 changed_cells` · `int32 current_sequence_id` | 添加多边形障碍。 |
| `/<chassis_id>/Chassis/Model/AddMapRectangle`<br>`modi_system_msgs/srv/AddMapRectangle` | `float64 min_x` · `float64 min_y` · `float64 max_x` · `float64 max_y` · `bool fill` · `float64 line_width` | `int32 changed_cells` · `int32 current_sequence_id` | 添加矩形障碍。 |
| `/<chassis_id>/Chassis/Model/DeleteMapPolygon`<br>`modi_system_msgs/srv/DeleteMapPolygon` | `modi_system_msgs/SlamPoint2D[] vertices` | `int32 changed_cells` · `int32 current_sequence_id` | 删除多边形范围内的障碍。 |
| `/<chassis_id>/Chassis/Model/DeleteMapRectangle`<br>`modi_system_msgs/srv/DeleteMapRectangle` | `float64 min_x` · `float64 min_y` · `float64 max_x` · `float64 max_y` | `int32 changed_cells` · `int32 current_sequence_id` | 删除矩形范围内的障碍。 |
| `/<chassis_id>/Chassis/Model/GetMapInfo`<br>`modi_system_msgs/srv/GetChassisMapInfo` | — | `string map_name` · `float64 resolution` · `float64 origin_x` · `float64 origin_y` · `int32 width` · `int32 height` · `float64[] data` | 读取已加载地图的名称和二维栅格，占用值为 0～100，负值表示未知。 |
| `/<chassis_id>/Chassis/Model/GetRobotName`<br>`modi_system_msgs/srv/GetRobotName` | — | `string name` | 读取底盘型号名称。 |
| `/<chassis_id>/Chassis/Model/LoadMap`<br>`modi_system_msgs/srv/LoadMap` | `string map_name` | — | 加载指定地图，加载后需单独启动定位。 |

### 4.2 Chassis/State

合并返回轮关节和转向关节时，轮关节在前。读取地图位姿后须检查 `valid`。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<chassis_id>/Chassis/State/GetSteeringPositions`<br>`modi_system_msgs/srv/GetChassisSteeringPositions` | — | `float64[] steering_positions` | 转向角（rad）。 |
| `/<chassis_id>/Chassis/State/GetWheelPositions`<br>`modi_system_msgs/srv/GetChassisWheelPositions` | — | `float64[] wheel_positions` | 累计轮角（rad）。 |
| `/<chassis_id>/Chassis/State/GetWheelSpeeds`<br>`modi_system_msgs/srv/GetChassisWheelSpeeds` | — | `float64[] wheel_speeds` | 轮速（rad/s）。 |
| `/<chassis_id>/Chassis/State/GetBaseVelocity`<br>`modi_system_msgs/srv/GetChassisBaseVelocity` | — | `float64 linear_x` · `float64 linear_y` · `float64 angular_z` | 前向、左向速度（m/s）和角速度（rad/s）。 |
| `/<chassis_id>/Chassis/State/GetBasePose`<br>`modi_system_msgs/srv/GetChassisBasePose` | — | `float64 x` · `float64 y` · `float64 yaw` · `bool valid` | 读取地图系位姿，`valid` 为 `true` 时有效。 |
| `/<chassis_id>/Chassis/State/GetNavigationStatus`<br>`modi_system_msgs/srv/GetNavigationStatus` | — | `int32 value` | 读取[底盘导航任务状态](#56-系统状态机)。 |
| `/<chassis_id>/Chassis/State/GetGlobalPath`<br>`modi_system_msgs/srv/GetChassisGlobalPath` | — | `BasePose[] poses` | 全局路径。 |
| `/<chassis_id>/Chassis/State/GetLocalPath`<br>`modi_system_msgs/srv/GetChassisLocalPath` | — | `modi_system_msgs/BasePose[<=128] poses` | 读取局部参考路径，最多 128 个位姿。 |
| `/<chassis_id>/Chassis/State/GetMechanicalJoystickState`<br>`modi_system_msgs/srv/GetMechanicalJoystickState` | — | `bool configured` · `bool connected` · `bool enabled` · `bool center_required` · `uint16 mode` · `float64 axis_x` · `float64 axis_y` · `uint16 fault_word` · `float64 sample_age_ms` | 机械摇杆状态。 |
| `/<chassis_id>/Chassis/State/GetDirectionalSafetyStatus`<br>`modi_system_msgs/srv/GetChassisDirectionalSafetyStatus` | — | `int32[4] status` | 按前、右、后、左顺序读取[融合安全状态](#56-系统状态机)。 |
| `/<chassis_id>/Chassis/State/GetJointsCurrents`<br>`modi_system_msgs/srv/GetJointsCurrents` | — | `float64[] values` | 关节电流。 |
| `/<chassis_id>/Chassis/State/GetJointsVoltages`<br>`modi_system_msgs/srv/GetJointsVoltages` | — | `float64[] values` | 关节电压。 |
| `/<chassis_id>/Chassis/State/GetJointsTemperatures`<br>`modi_system_msgs/srv/GetJointsTemperatures` | — | `float64[] values` | 关节温度。 |
| `/<chassis_id>/Chassis/State/GetServoState`<br>`modi_system_msgs/srv/GetServoState` | — | `uint32[] values` | 读取关节[伺服状态](#53-servostate)。 |
| `/<chassis_id>/Chassis/State/GetJointFaultCode`<br>`modi_system_msgs/srv/GetJointFaultCode` | — | `uint32[] values` | 读取关节[故障码](#54-faultcode)。 |
| `/<chassis_id>/Chassis/State/GetJointEmcyCode`<br>`modi_system_msgs/srv/GetJointEmcyCode` | — | `uint32[] values` | 读取并消费关节紧急报文，无事件时对应值为 0。 |
| `/<chassis_id>/Chassis/State/GetJointWarningCode`<br>`modi_system_msgs/srv/GetJointWarningCode` | — | `uint32[] values` | 读取关节[警告码](#55-warningcode)。 |

#### 4.2.1 电池分项查询

电池数组按 `battery.id` 的舱位顺序排列。各分项独立读取，采样时间可能不同。详见[电池分项数据](#58-电池分项数据)。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<chassis_id>/Chassis/State/HasBattery`<br>`modi_system_msgs/srv/HasBattery` | — | `bool[] values` | 各电池舱在位状态。 |
| `/<chassis_id>/Chassis/State/GetBatteryCurrents`<br>`modi_system_msgs/srv/GetBatteryCurrents` | — | `float64[] values` | 电池电流（A）。 |
| `/<chassis_id>/Chassis/State/GetBatteryVoltages`<br>`modi_system_msgs/srv/GetBatteryVoltages` | — | `float64[] values` | 电压（V）。 |
| `/<chassis_id>/Chassis/State/GetBatterySoc`<br>`modi_system_msgs/srv/GetBatterySoc` | — | `float64[] values` | 读取各舱的相对 SOC，单位 %。 |
| `/<chassis_id>/Chassis/State/GetBatteryTemperatures`<br>`modi_system_msgs/srv/GetBatteryTemperatures` | — | `float64[] values` | 温度（℃）。 |
| `/<chassis_id>/Chassis/State/GetBatteryChargingStates`<br>`modi_system_msgs/srv/GetBatteryChargingStates` | — | `string[] values` | 读取各舱[充电状态](#531-chargingstate)。 |
| `/<chassis_id>/Chassis/State/GetBatteryErrorBits`<br>`modi_system_msgs/srv/GetBatteryErrorBits` | — | `uint32[] values` | 故障位图。 |
| `/<chassis_id>/Chassis/State/GetBatteryWarningBits`<br>`modi_system_msgs/srv/GetBatteryWarningBits` | — | `uint32[] values` | 警告位图。 |
| `/<chassis_id>/Chassis/State/GetChargerFaultCode`<br>`modi_system_msgs/srv/GetChargerFaultCode` | — | `uint8 fault_code` · `bool valid` | 仅在 `valid` 为 `true` 时读取充电器故障码，`fault_code` 为 0 表示无故障。 |

#### 4.2.2 超声波雷达距离查询

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<chassis_id>/Chassis/State/GetUltrasonicRadarData`<br>`modi_system_msgs/srv/GetUltrasonicRadarData` | — | `float64 distance_1` · `float64 distance_2` · `float64 distance_3` · `float64 distance_4` · `float64 distance_5` · `float64 distance_6` · `float64 distance_7` · `float64 distance_8` | 八路距离（m），无有效距离为 -1。 |

### 4.3 Chassis/Motion

地图导航要求定位有效。路径不能为空，循环导航至少需要两个目标点。回充会话的开始、取消和状态查询均使用本节的 `Chassis/Motion` 路径。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<chassis_id>/Chassis/Motion/moveTranslateInMap`<br>`modi_system_msgs/srv/MoveTranslateInMap` | `BasePose[] target_poses` · `bool loop_navigation` | — | 保持初始朝向平移导航。 |
| `/<chassis_id>/Chassis/Motion/moveAckermannInMap`<br>`modi_system_msgs/srv/MoveAckermannInMap` | `BasePose[] target_poses` · `bool loop_navigation` | — | 阿克曼导航。 |
| `/<chassis_id>/Chassis/Motion/moveHolonomicInMap`<br>`modi_system_msgs/srv/MoveHolonomicInMap` | `BasePose[] target_poses` · `bool loop_navigation` | — | 全向导航。 |
| `/<chassis_id>/Chassis/Motion/TraverseInMap`<br>`modi_system_msgs/srv/MoveHolonomicInMap` | `BasePose[] target_poses` · `bool loop_navigation` | — | 按边顺序传入矩形四角或首尾闭合的五个点，`loop_navigation` 设为 `false`。 |
| `/<chassis_id>/Chassis/Motion/SetNavigationSpeedScale`<br>`modi_system_msgs/srv/SetChassisNavigationSpeedScale` | `float64 scale` | — | 设置地图导航线速度和角速度上限比例，范围 0.01～1.0。 |
| `/<chassis_id>/Chassis/Motion/StopMotion`<br>`modi_system_msgs/srv/StopChassisMotion` | `float64 acceleration` | — | 停车，减速度单位 m/s²。 |
| `/<chassis_id>/Chassis/Motion/CancelDocking`<br>`modi_system_msgs/srv/CancelDocking` | — | — | 请求停止回充运动和充电，`active` 为 `false` 时会话结束。 |
| `/<chassis_id>/Chassis/Motion/GetDockingState`<br>`modi_system_msgs/srv/GetDockingState` | — | `string state` · `bool active` · `float64 target_distance_m` · `float64 travelled_distance_m` · `bool safety_override_active` · `bool charged_once` · `bool charging_enabled` · `float64 recharge_soc_threshold` · `int32 task_error_code` | 读取回充阶段及充电状态，任务错误码见 `task_error_code`。 |
| `/<chassis_id>/Chassis/Motion/SpeedAckermann`<br>`modi_system_msgs/srv/SpeedAckermann` | `float64 vx` · `float64 vz` | — | 设置阿克曼速度。 |
| `/<chassis_id>/Chassis/Motion/SpeedHolonomic`<br>`modi_system_msgs/srv/SpeedHolonomic` | `float64 vx` · `float64 vy` · `float64 wz` | — | 设置全向速度。 |
| `/<chassis_id>/Chassis/Motion/SpeedTranslate`<br>`modi_system_msgs/srv/SpeedTranslate` | `float64 vx` · `float64 vy` | — | 设置平移速度。 |
| `/<chassis_id>/Chassis/Motion/StartDocking`<br>`modi_system_msgs/srv/StartDocking` | — | — | 启动回充，未连接充电器时需要有效定位和充电桩位。 |

### 4.4 Chassis/Manager

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<chassis_id>/Chassis/Manager/PowerOn`<br>`modi_system_msgs/srv/PowerOn` | — | — | 上电。 |
| `/<chassis_id>/Chassis/Manager/PowerOff`<br>`modi_system_msgs/srv/PowerOff` | — | — | 下电。 |
| `/<chassis_id>/Chassis/Manager/ClearFaults`<br>`modi_system_msgs/srv/ClearChassisFaults` | — | — | 清故障。 |
| `/<chassis_id>/Chassis/Manager/Estop`<br>`modi_system_msgs/srv/Estop` | `bool trigger` | — | 触发或解除软件急停。 |
| `/<chassis_id>/Chassis/Manager/GetSafetyState`<br>`modi_system_msgs/srv/GetSafetyState` | — | `int32 state` | 读取[安全状态](#56-系统状态机)。 |
| `/<chassis_id>/Chassis/Manager/GetChassisState`<br>`modi_system_msgs/srv/GetRobotState` | — | `int32 state` | 读取[底盘电源状态](#56-系统状态机)。 |
| `/<chassis_id>/Chassis/Manager/GetChassisId`<br>`modi_system_msgs/srv/GetRobotId` | — | `string robot_id` | 读取底盘通信标识。 |
| `/<chassis_id>/Chassis/Manager/SetChassisId`<br>`modi_system_msgs/srv/SetRobotId` | `string robot_id` | — | 保存底盘通信标识，重启后生效。 |
| `/<chassis_id>/Chassis/Manager/SetSafetyParameters`<br>`modi_system_msgs/srv/SetChassisSafetyParameters` | `float64 danger_distance_m` · `float64 warning_distance_m` · `float64 warning_reduction_percent` | — | 设置危险距离和警告距离（m），以及警告区降速比例（0～100%）。 |
| `/<chassis_id>/Chassis/Manager/GetSafetyParameters`<br>`modi_system_msgs/srv/GetChassisSafetyParameters` | — | `float64 danger_distance_m` · `float64 warning_distance_m` · `float64 warning_reduction_percent` | 危险距离、警告距离和降速百分比。 |
| `/<chassis_id>/Chassis/Manager/SetSafetyStopEnabled`<br>`modi_system_msgs/srv/SetChassisSafetyStopEnabled` | `bool enabled` | — | 启用或关闭自动安全停车。 |
| `/<chassis_id>/Chassis/Manager/GetSafetyStopEnabled`<br>`modi_system_msgs/srv/GetChassisSafetyStopEnabled` | — | `bool enabled` | 自动安全停车开关。 |
| `/<chassis_id>/Chassis/Manager/DiscardMapping`<br>`modi_system_msgs/srv/DiscardMapping` | — | — | 丢弃尚未保存的建图结果。 |
| `/<chassis_id>/Chassis/Manager/GetMapList`<br>`modi_system_msgs/srv/GetSlamMapList` | — | `string[] maps` | 可用地图名称。 |
| `/<chassis_id>/Chassis/Manager/GetPointCloud`<br>`modi_system_msgs/srv/GetSlamPointCloud` | — | `modi_system_msgs/SlamPointCloud3D cloud` | 读取最新定位点云，时间戳为 0 时无有效帧。 |
| `/<chassis_id>/Chassis/Manager/GetRobotDomainId`<br>`modi_system_msgs/srv/GetRobotDomainId` | — | `int32 domain_id` | 读取配置的 DDS 域号。 |
| `/<chassis_id>/Chassis/Manager/GetSlamMode`<br>`modi_system_msgs/srv/GetSlamMode` | — | `bool running` · `string mode` · `string map_name` · `int32 state` | 读取当前 SLAM 模式和地图名称。 |
| `/<chassis_id>/Chassis/Manager/RemoveMap`<br>`modi_system_msgs/srv/RemoveMap` | `string map_name` | — | 删除指定地图，当前加载的地图不可删除。 |
| `/<chassis_id>/Chassis/Manager/SaveMapping`<br>`modi_system_msgs/srv/SaveSlamMap` | `string map_name` | — | 以新名称保存并启动定位。 |
| `/<chassis_id>/Chassis/Manager/SetRobotDomainId`<br>`modi_system_msgs/srv/SetRobotDomainId` | `int32 domain_id` | — | 保存 DDS 域号，重启后生效。 |
| `/<chassis_id>/Chassis/Manager/SetSlamMode`<br>`modi_system_msgs/srv/SetSlamMode` | `string mode` | — | `mapping` 建图，`localization` 定位，`idle` 空闲。 |

### 4.5 Chassis/SLAM

本组服务管理充电桩位。地图加载与编辑见[底盘模型](#41-chassismodel)，建图、定位与地图保存见[设备管理](#44-chassismanager)。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `/<chassis_id>/Chassis/SLAM/GetChargingStationPose`<br>`modi_system_msgs/srv/GetChargingStationPose` | — | `bool configured` · `float64 station_x` · `float64 station_y` · `float64 station_yaw` | 桩位是否已配置及位姿。 |
| `/<chassis_id>/Chassis/SLAM/SetChargingStationPose`<br>`modi_system_msgs/srv/SetChargingStationPose` | `bool configured` · `float64 station_x` · `float64 station_y` · `float64 station_yaw` | — | 设置人工桩位，或撤销人工桩位并恢复可用的自动桩位。 |

## 5. 数据结构与数值含义

本章列出服务和话题中状态、控制类型及关节诊断字段的取值。服务调用结果由 `error_code` 表示，设备状态由对应的业务字段表示。

### 5.1 PlannerStatus

| 数值 | 含义 |
|---|---|
| `0` | 规划器空闲，当前没有运动任务。 |
| `1` | 正在规划或执行运动。 |
| `2` | 当前运动任务已完成。 |
| `-1` | 规划失败、执行错误或状态查询失败。 |

### 5.2 ControllerType

| 数值 | 含义 |
|---|---|
| `0` | 笛卡尔空间导纳控制。 |
| `1` | 关节空间导纳控制。 |
| `2` | 笛卡尔空间阻抗控制。 |
| `3` | 关节空间阻抗控制。 |

### 5.3 ServoState

| 十六进制 | 十进制 | 含义 |
|---|---|---|
| `0x00` | `0` | 初始化中，尚未进入可使能状态。 |
| `0x01` | `1` | 伺服未使能。 |
| `0x02` | `2` | 已就绪，等待使能。 |
| `0x03` | `3` | 伺服已使能并处于运行状态。 |
| `0x04` | `4` | 正在执行快速停机。 |
| `0x06` | `6` | 正在执行故障响应。 |
| `0x07` | `7` | 处于故障状态，需排除并清除故障。 |
| `0x08` | `8` | 初始化阶段发生故障。 |
| `0xFF` | `255` | 未知、无效或当前后端不支持的状态。 |

#### 5.3.1 ChargingState

| 上报字符串 | 含义 |
|---|---|
| `kNotConnected` | 该舱无电池，或充电器未连接。 |
| `kConnected` | 充电器已连接，尚未检测到充电电流。 |
| `kCharging` | 充电器已连接，且检测到充电电流（大于 0.1 A）。 |
| `kFullyCharged` | BMS `0x180` 报告整组充电完成，映射当前参与充电的舱位。 |

### 5.4 FaultCode

| 十六进制 | 十进制 | 含义 |
|---|---|---|
| `0x0000` | `0` | 无故障。 |
| `0x2130` | `8496` | 相电流过流。 |
| `0x3210` | `12816` | 母线电压过高。 |
| `0x3220` | `12832` | 母线电压过低。 |
| `0x3230` | `12848` | 电机过载。 |
| `0x3331` | `13105` | 电机动力线缺相。 |
| `0x4310` | `17168` | 关节温度过高。 |
| `0x4320` | `17184` | 关节温度过低。 |
| `0x5520` | `21792` | 硬件参数存储异常。 |
| `0x7110` | `28944` | 抱闸异常。 |
| `0x7121` | `28961` | 电机堵转。 |
| `0x7303` | `29443` | 编码器 1 异常。 |
| `0x7304` | `29444` | 编码器 2 异常。 |
| `0x7385` | `29573` | 编码器 1 电池电压低。 |
| `0x7386` | `29574` | 编码器 2 电池电压低。 |
| `0x8100` | `33024` | 通信异常。 |
| `0x8400` | `33792` | 关节速度超过限制。 |
| `0x8611` | `34321` | 位置跟随误差过大。 |
| `0xFF00` | `65280` | 电流传感器异常。 |
| `0xFF01` | `65281` | 编码器 Z 信号丢失。 |
| `0xFF02` | `65282` | 关节峰值电流过载。 |
| `0xFF03` | `65283` | 硬件短路保护。 |
| `0xFF04` | `65284` | 编码器 Hall 信号异常。 |
| `0xFF05` | `65285` | 同步周期误差过大。 |
| `0xFF06` | `65286` | 电角度辨识失败。 |
| `0xFF07` | `65287` | 伺服程序运行超时。 |
| `0xFF08` | `65288` | 固件与硬件不匹配。 |
| `0xFF09` | `65289` | 同步指令中断或异常。 |

### 5.5 WarningCode

| 十六进制 | 十进制 | 含义 |
|---|---|---|
| `0x0000` | `0` | 无警告。 |
| `0x2101` | `8449` | PCB 温度偏高。 |
| `0x2102` | `8450` | 电机温度偏高。 |
| `0x2103` | `8451` | 减速器温度偏高。 |
| `0x2201` | `8705` | 相电流负载偏高。 |
| `0x2301` | `8961` | 速度接近或超过警告阈值。 |
| `0x2401` | `9217` | 位置超过限制值。 |
| `0x2601` | `9729` | Flash 擦除次数过高。 |
| `0x2701` | `9985` | 供电电压偏高。 |
| `0x2702` | `9986` | 供电电压偏低。 |

### 5.6 系统状态机

| 消息或服务字段 | 数值 | 含义 |
|---|---|---|
| `RobotState.state` | `0` | 初始化中。 |
| `RobotState.state` | `1` | 已下电。 |
| `RobotState.state` | `2` | 已上电。 |
| `RobotState.state` | `3` | 运行中。 |
| `ChassisSystemState.state` | `0` | 初始化中。 |
| `ChassisSystemState.state` | `1` | 已下电。 |
| `ChassisSystemState.state` | `2` | 上电中。 |
| `ChassisSystemState.state` | `3` | 上电完成。 |
| `SafetyState.state` | `0` | 正常。 |
| `SafetyState.state` | `1` | 急停。 |
| `SafetyState.state` | `2` | 故障。 |
| `SafetyState.state` | `3` | 恢复中。 |
| `SafetyState.state` | `4` | 碰撞停止。 |
| `DirectionalSafetyStatus.status` | `0` | 安全。 |
| `DirectionalSafetyStatus.status` | `1` | 警告。 |
| `DirectionalSafetyStatus.status` | `2` | 危险。 |
| `DirectionalSafetyStatus.status` | `3` | 未知，不能视为安全。 |
| `GetNavigationStatus.value` | `0` | 空闲。 |
| `GetNavigationStatus.value` | `1` | 导航中。 |
| `GetNavigationStatus.value` | `2` | 已完成。 |
| `GetNavigationStatus.value` | `3` | 错误。 |
| `GetNavigationStatus.value` | `255` | 未知。 |
| `ControlModeArray.modes` | `-1` | 未知。 |
| `ControlModeArray.modes` | `0` | 笛卡尔导纳。 |
| `ControlModeArray.modes` | `1` | 关节导纳。 |
| `ControlModeArray.modes` | `2` | 笛卡尔阻抗。 |
| `ControlModeArray.modes` | `3` | 关节阻抗。 |
| `ControlModeArray.modes` | `4` | 自由拖动。 |
| `ControlModeArray.modes` | `5` | 位置控制。 |
| `ToolGripperStateArray.statuses` | `0` | 未知。 |
| `ToolGripperStateArray.statuses` | `1` | 已张开。 |
| `ToolGripperStateArray.statuses` | `2` | 已闭合。 |
| `ToolGripperStateArray.statuses` | `3` | 已停止。 |
| `ToolGripperStateArray.statuses` | `4` | 夹取中。 |
| `ToolGripperStateArray.statuses` | `5` | 张开中。 |
| `ToolGripperStateArray.statuses` | `6` | 检测到物体。 |
| `GetCalibrationStatus.status` | `0` | 空闲。 |
| `GetCalibrationStatus.status` | `1` | 执行中。 |
| `GetCalibrationStatus.status` | `2` | 成功。 |
| `GetCalibrationStatus.status` | `3` | 取消。 |
| `GetCalibrationStatus.status` | `4` | 失败。 |

### 5.7 基础结构和数组顺序

| 类型或字段 | 单位或顺序 | 说明 |
|---|---|---|
| `BasePose` | m、rad | `x` 和 `y` 为地图系位置，`yaw` 为偏航角。仅在 `valid` 为 `true` 时使用反馈位姿。 |
| `BaseVelocity` | m/s、rad/s | `linear_x` 为前向速度，`linear_y` 为左向速度，`angular_z` 为偏航角速度。 |
| 机械臂关节数组 | `GetActuatorJointNames` | 按执行关节名称顺序排列。 |
| 多臂数组 | `GetArmNames` | 按机械臂名称顺序排列，含名称字段的消息按字段对应。 |
| 底盘关节数组 | 驱动轮、转向关节 | 合并返回轮关节和转向关节时，轮关节在前。 |
| `ToolGripperStateArray` | `arm_names` | 同一下标对应同一夹爪。先检查 `error_codes`，再读取开度、温度、设备故障位图和运行状态。 |

### 5.8 电池分项数据

| 数据项 | 含义 |
|---|---|
| 舱位顺序 | ID 0 对应舱 1，ID 1 对应舱 2。数组下标按控制器的 `battery.id` 顺序排列。 |
| 电池在位 | 在位标志表示该舱近期是否收到有效报文。剩余电量为零时仍可能有电池在位。 |
| 数据超时 | `jdbmscan` 超过 8 秒未收到某舱有效报文时，该舱数值清零，在位标志变为假。数组长度和顺序不变。 |
| 剩余电量 | 相对 SOC，单位 %。充满状态以电池管理系统上报的整组充满标志为准。 |
| 充电条件 | 至少一舱有电池，且所有在位电池均已连接充电器。 |

## 6. 实时话题参考

### 6.1 消息数据结构

下表列出 `modi_system_msgs/msg` 下的消息类型，包括服务和话题中使用的嵌套消息。

| 消息类型 | 字段（按定义顺序） | 数据结构与单位 |
|---|---|---|
| `BasePose` | `float64 x` · `float64 y` · `float64 yaw` · `bool valid` | 地图系位置（m）、偏航角（rad）和位姿有效标志。 |
| `BaseVelocity` | `float64 linear_x` · `float64 linear_y` · `float64 angular_z` | 车体系线速度（m/s）和偏航角速度（rad/s）。 |
| `BatteryChargingStates` | `string[] battery_charging_states` | 各舱[充电状态](#531-chargingstate)字符串。 |
| `BatteryCurrents` | `float64[] battery_currents` | 各舱电流，单位 A。 |
| `BatteryErrorBits` | `uint32[] battery_error_bits` | 各舱电池故障位图。 |
| `BatteryPresence` | `bool[] battery_present` | 各舱电池在位标志。 |
| `BatterySoc` | `float64[] battery_soc` | 各舱相对 SOC，单位 %。 |
| `BatteryTemperatures` | `float64[] battery_temperatures` | 各舱电池温度，单位 ℃。 |
| `BatteryVoltages` | `float64[] battery_voltages` | 各舱电池电压，单位 V。 |
| `BatteryWarningBits` | `uint32[] battery_warning_bits` | 各舱电池警告位图。 |
| `BoolArray` | `bool[] data` | 布尔值数组，含义由话题决定。 |
| `ChassisErrorCode` | `int32 error_code` | 底盘控制器错误码。 |
| `ChassisSystemState` | `int32 state` | 底盘电源状态。 |
| `CollisionInfoData` | `string body_a` · `string body_b` · `Vector3d[] contacts` | 发生碰撞的两个物体及接触点。 |
| `CollisionStatus` | `string[] joint_arm_names` · `string[] arm_names` · `string[] joint_names` · `bool[] collision_status` · `bool[] arm_latched` · `int32[] arm_errors` | 各关节碰撞标志、各臂锁存状态及错误码。 |
| `ControlModeArray` | `string[] arm_names` · `int32[] modes` | 按臂名称排列的控制模式。 |
| `DataFeatureData` | `float64 average` · `float64 std_dev` · `float64 max_val` · `float64 rms` | 均值、标准差、最大值和均方根值。 |
| `DirectionalSafetyStatus` | `int32[4] status` | 前、右、后、左四个方向的融合安全等级。 |
| `DockingStatus` | `string state` · `string message` · `bool active` · `float64 target_distance_m` · `float64 travelled_distance_m` · `bool safety_override_active` · `bool charged_once` · `bool charging_enabled` · `float64 recharge_soc_threshold` · `int32 task_error_code` | 回充阶段、距离（m）、充电状态和任务错误码。 |
| `DoubleArray` | `float64[] data` | 浮点数数组，含义和单位由接口决定。 |
| `JointAccelerations` | `float64[] joint_accelerations` | 关节角加速度，单位 rad/s²。 |
| `JointCurrents` | `float64[] joint_currents` | 关节电流，单位 A。 |
| `JointEmcyCodeArray` | `uint32[] values` | 关节紧急报文码。 |
| `JointPositions` | `float64[] joint_positions` | 关节位置，单位 rad。 |
| `JointTemperatures` | `float64[] joint_temperatures` | 关节温度，单位 ℃。 |
| `JointTorques` | `float64[] joint_torques` | 关节力矩，单位 N·m。 |
| `JointVelocities` | `float64[] joint_velocities` | 关节角速度，单位 rad/s。 |
| `JointVoltages` | `float64[] joint_voltages` | 关节电压，单位 V。 |
| `LidarPointCloud` | `LidarPointCloudFrame[<=2] frames` | 最多两路雷达的原始帧。 |
| `LidarPointCloudFrame` | `int64 timestamp_ns` · `string frame_id` · `SlamPoint3D[] points` | 单路雷达的时间戳（ns）、坐标系和原始点序列。 |
| `LocalizationState` | `int64 timestamp_ns` · `string map_id` · `float64 x` · `float64 y` · `float64 yaw` · `float64 confidence` · `int32 tracking_state` · `bool valid` | 时间戳（ns）、地图 ID、位姿、置信度、跟踪状态和有效标志。 |
| `PlannerStatus` | `int32 status` · `int32 error_code` | 运动规划状态和任务错误码。 |
| `Pose` | `float64[] data` | `[x, y, z, roll, pitch, yaw]`，前三项为 m，后三项为 rad。 |
| `PoseArray` | `Pose[] poses` | 按末端或机械臂顺序排列的位姿。 |
| `RobotState` | `int32 state` | 整机运行状态。 |
| `RotationMatrix` | `float64[] data` | 旋转矩阵数据。 |
| `SafetyState` | `int32 state` | 设备安全状态。 |
| `ServoJointCommand` | `float64[] target_joints` · `float64 period` · `float64[] target_velocity` · `float64[] target_acceleration` | 目标关节角（rad）、周期（s）、速度（rad/s）和加速度（rad/s²）。 |
| `ServoLineCommand` | `Pose[] target_poses` · `float64 period` | 世界系 TCP 目标位姿和伺服周期（s），用于位置伺服或笛卡尔阻抗。 |
| `ServoStateArray` | `uint32[] values` | 各关节的伺服状态。 |
| `SlamImu3D` | `int64 timestamp_ns` · `float64 accel_x` · `float64 accel_y` · `float64 accel_z` · `float64 gyro_x` · `float64 gyro_y` · `float64 gyro_z` | 时间戳（ns）、三轴加速度和三轴角速度。 |
| `SlamModeStatus` | `bool running` · `string mode` · `string map_name` · `string message` · `int32 state` | 运行标志、模式、地图名和状态信息。 |
| `SlamPoint2D` | `float64 x` · `float64 y` | 平面点坐标，单位 m。 |
| `SlamPoint3D` | `float32 x` · `float32 y` · `float32 z` · `float32 intensity` · `float32 offset_ms` | 点坐标（m）、强度和帧内时间偏移（ms）。 |
| `SlamPointCloud3D` | `int64 timestamp_ns` · `modi_system_msgs/SlamPoint3D[] points` | 采集时间戳（ns）和点序列。 |
| `ToolGripperCommand` | `string arm_name` · `string mode` · `uint16 opening` · `uint16 speed` · `uint16 force` · `bool continuous` | 机械臂名称、夹爪模式、开度、速度、力度和持续夹取标志。 |
| `ToolGripperCommandArray` | `ToolGripperCommand[] commands` | 按机械臂名称匹配的夹爪指令，每帧每臂最多一条。 |
| `ToolGripperStateArray` | `string[] arm_names` · `uint16[] openings` · `int16[] temperatures_c` · `uint16[] fault_codes` · `uint16[] statuses` · `int32[] error_codes` | 开度原始值、温度（℃）、故障位图、状态和读取错误码。 |
| `TwistArray` | `TwistData[] twists` | 按末端顺序排列的六维速度或加速度。 |
| `TwistData` | `float64[] data` | 前三项为线速度或线加速度，后三项为角速度或角加速度。 |
| `UltrasonicRadarState` | `float64 distance_1` · `float64 distance_2` · `float64 distance_3` · `float64 distance_4` · `float64 distance_5` · `float64 distance_6` · `float64 distance_7` · `float64 distance_8` | 地址 1～8 的距离，单位 m。无有效距离时为 `-1.0`。 |
| `Vector3d` | `float64[] data` | 三维向量，单位由接口决定。 |
| `WrenchArray` | `WrenchData[] wrenches` | 按末端顺序排列的六维力。 |
| `WrenchData` | `float64[] data` | `[fx, fy, fz, tx, ty, tz]`，前三项为 N，后三项为 N·m。 |

### 6.2 机器人实时订阅话题

| ROS 2 话题名 | 消息类型 | 数据内容 | 典型用途 |
|---|---|---|---|
| `/<robot_id>/Robot/Eef/ToolGripperState` | `modi_system_msgs/msg/ToolGripperStateArray` | `arm_names`、`openings`、`temperatures_c`、`fault_codes`、`statuses`、`error_codes` | 按臂读取夹爪反馈，先检查 `error_codes`。 |
| `/<robot_id>/Robot/Force/GoalWrenches` | `modi_system_msgs/msg/WrenchArray` | `wrenches` | 监控力控目标六维力。 |
| `/<robot_id>/Robot/Force/RefPointWrenches` | `modi_system_msgs/msg/WrenchArray` | `wrenches` | 监控力控参考点六维力。 |
| `/<robot_id>/Robot/Io/BoardDi` | `modi_system_msgs/msg/BoolArray` | `data` | 读取控制柜数字输入。 |
| `/<robot_id>/Robot/Io/ToolDi` | `modi_system_msgs/msg/BoolArray` | `data` | 读取工具端数字输入。 |
| `/<robot_id>/Robot/Manager/RobotState` | `modi_system_msgs/msg/RobotState` | `state` | 监控机器人上下电和运行状态。 |
| `/<robot_id>/Robot/Manager/SafetyState` | `modi_system_msgs/msg/SafetyState` | `state` | 监控 Normal、急停、故障和恢复状态。 |
| `/<robot_id>/Robot/Motion/PlannerStatus` | `modi_system_msgs/msg/PlannerStatus` | `status`、`error_code` | 判断规划器空闲、运行、完成或错误。 |
| `/<robot_id>/Robot/State/ArmAngles` | `modi_system_msgs/msg/DoubleArray` | `data` | 各臂臂角。 |
| `/<robot_id>/Robot/State/CollisionStatus` | `modi_system_msgs/msg/CollisionStatus` | `joint_arm_names`、`arm_names`、`joint_names`、`collision_status`、`arm_latched`、`arm_errors` | 碰撞检测结果。 |
| `/<robot_id>/Robot/State/ComPose` | `modi_system_msgs/msg/PoseArray` | `poses` | 获取各机型质心位姿。 |
| `/<robot_id>/Robot/State/ControlMode` | `modi_system_msgs/msg/ControlModeArray` | `arm_names`、`modes` | 各臂控制模式。 |
| `/<robot_id>/Robot/State/EndEffectorAccels` | `modi_system_msgs/msg/TwistArray` | `twists` | 各 TCP 在世界系的线加速度和角加速度（m/s²、rad/s²）。 |
| `/<robot_id>/Robot/State/EndEffectorPoses` | `modi_system_msgs/msg/PoseArray` | `poses` | 各 TCP 在世界系的 xyzRPY（m、rad）。 |
| `/<robot_id>/Robot/State/EndEffectorTwists` | `modi_system_msgs/msg/TwistArray` | `twists` | 各 TCP 在世界系的线速度和角速度（m/s、rad/s）。 |
| `/<robot_id>/Robot/State/EndEffectorWrenches` | `modi_system_msgs/msg/WrenchArray` | `wrenches` | 获取各末端六维力反馈。 |
| `/<robot_id>/Robot/State/FbasePose` | `modi_system_msgs/msg/PoseArray` | `poses` | 获取各机型浮动基位姿。 |
| `/<robot_id>/Robot/State/JointAccelerations` | `modi_system_msgs/msg/JointAccelerations` | `joint_accelerations` | 加速度监控与算法输入。 |
| `/<robot_id>/Robot/State/JointCurrents` | `modi_system_msgs/msg/JointCurrents` | `joint_currents` | 驱动电流监控。 |
| `/<robot_id>/Robot/State/JointEmcyCode` | `modi_system_msgs/msg/JointEmcyCodeArray` | `values` | 获取关节实时 EMCY 故障事件。 |
| `/<robot_id>/Robot/State/JointLimitFlags` | `modi_system_msgs/msg/BoolArray` | `data` | 监控关节限位状态。 |
| `/<robot_id>/Robot/State/JointPositions` | `modi_system_msgs/msg/JointPositions` | `joint_positions` | 实时关节位置反馈、轨迹监控。 |
| `/<robot_id>/Robot/State/JointTemperatures` | `modi_system_msgs/msg/JointTemperatures` | `joint_temperatures` | 关节温度和过热监控。 |
| `/<robot_id>/Robot/State/JointTorques` | `modi_system_msgs/msg/JointTorques` | `joint_torques` | 力矩监控、碰撞或负载分析。 |
| `/<robot_id>/Robot/State/JointVelocities` | `modi_system_msgs/msg/JointVelocities` | `joint_velocities` | 速度反馈和运动状态判断。 |
| `/<robot_id>/Robot/State/JointVoltages` | `modi_system_msgs/msg/JointVoltages` | `joint_voltages` | 驱动电压监控。 |
| `/<robot_id>/Robot/State/RegenStatuses` | `modi_system_msgs/msg/DoubleArray` | `data` | 再生制动状态。 |
| `/<robot_id>/Robot/State/ServoState` | `modi_system_msgs/msg/ServoStateArray` | `values` | 判断关节是否就绪、运行或故障。 |

### 6.3 机器人实时发布话题

| ROS 2 话题名 | 消息类型 | 数据内容 | 典型用途 |
|---|---|---|---|
| `/<robot_id>/Robot/Eef/ToolGripperCommand` | `modi_system_msgs/msg/ToolGripperCommandArray` | `commands` | 建议以 20 Hz 发送当前目标，`stop` 优先。参数和超时见[夹爪控制话题](MODI%20SDK%20C++%20接口文档.md#夹爪控制话题)。 |
| `/<robot_id>/Robot/Model/SetFbasePose` | `modi_system_msgs/msg/PoseArray` | `poses` | 周期更新各机型浮动基位姿。 |
| `/<robot_id>/Robot/Motion/ServoJoint` | `modi_system_msgs/msg/ServoJointCommand` | `target_joints`、`period`、`target_velocity`、`target_acceleration` | 实时关节伺服控制。 |
| `/<robot_id>/Robot/Motion/ServoLine` | `modi_system_msgs/msg/ServoLineCommand` | `target_poses`、`period` | 按世界系 TCP 位姿执行位置伺服或更新阻抗参考。切换模式前停止原发布端，切换成功后再发送新目标。 |

### 6.4 底盘实时订阅话题

| ROS 2 话题名 | 消息类型 | 数据内容 | 典型用途 |
|---|---|---|---|
| `/<chassis_id>/Chassis/Localization/BasePose` | `modi_system_msgs/msg/BasePose` | `x`、`y`、`yaw`、`valid` | 定位模块输出的底盘位姿。 |
| `/<chassis_id>/Chassis/Manager/ChassisState` | `modi_system_msgs/msg/ChassisSystemState` | `state` | 监控底盘初始化、上下电和运行状态。 |
| `/<chassis_id>/Chassis/Manager/DockingStatus` | `modi_system_msgs/msg/DockingStatus` | `state`、`message`、`active`、`target_distance_m`、`travelled_distance_m`、`safety_override_active`、`charged_once`、`charging_enabled`、`recharge_soc_threshold`、`task_error_code` | 跟踪回充阶段和任务结果。 |
| `/<chassis_id>/Chassis/Manager/SafetyState` | `modi_system_msgs/msg/SafetyState` | `state` | 监控底盘安全状态机。 |
| `/<chassis_id>/Chassis/Manager/SlamModeStatus` | `modi_system_msgs/msg/SlamModeStatus` | `running`、`mode`、`map_name`、`message`、`state` | 建图与定位模式。 |
| `/<chassis_id>/Chassis/State/BasePose` | `modi_system_msgs/msg/BasePose` | `x`、`y`、`yaw`、`valid` | 底盘定位位姿，使用前检查 `valid`。 |
| `/<chassis_id>/Chassis/State/BaseVelocity` | `modi_system_msgs/msg/BaseVelocity` | `linear_x`、`linear_y`、`angular_z` | 底盘里程计速度和运动监控。 |
| `/<chassis_id>/Chassis/State/BatteryChargingStates` | `modi_system_msgs/msg/BatteryChargingStates` | `battery_charging_states` | 读取各舱充电器连接和充电状态。 |
| `/<chassis_id>/Chassis/State/BatteryCurrents` | `modi_system_msgs/msg/BatteryCurrents` | `battery_currents` | 接收最新电流缓存。 |
| `/<chassis_id>/Chassis/State/BatteryErrorBits` | `modi_system_msgs/msg/BatteryErrorBits` | `battery_error_bits` | 接收最新错误位图缓存。 |
| `/<chassis_id>/Chassis/State/BatteryPresence` | `modi_system_msgs/msg/BatteryPresence` | `battery_present` | 该舱是否装有电池。 |
| `/<chassis_id>/Chassis/State/BatterySoc` | `modi_system_msgs/msg/BatterySoc` | `battery_soc` | 读取各舱相对 SOC。 |
| `/<chassis_id>/Chassis/State/BatteryTemperatures` | `modi_system_msgs/msg/BatteryTemperatures` | `battery_temperatures` | 接收最新温度缓存。 |
| `/<chassis_id>/Chassis/State/BatteryVoltages` | `modi_system_msgs/msg/BatteryVoltages` | `battery_voltages` | 接收最新电压缓存。 |
| `/<chassis_id>/Chassis/State/BatteryWarningBits` | `modi_system_msgs/msg/BatteryWarningBits` | `battery_warning_bits` | 接收最新警告位图缓存。 |
| `/<chassis_id>/Chassis/State/DirectionalSafetyStatus` | `modi_system_msgs/msg/DirectionalSafetyStatus` | `status` | 监控底盘四个方向的安全等级。 |
| `/<chassis_id>/Chassis/State/ErrorCode` | `modi_system_msgs/msg/ChassisErrorCode` | `error_code` | 监控底盘系统错误码。 |
| `/<chassis_id>/Chassis/State/GlobalPath` | `modi_system_msgs/msg/PoseArray` | `poses` | 全局路径。 |
| `/<chassis_id>/Chassis/State/JointCurrents` | `modi_system_msgs/msg/JointCurrents` | `joint_currents` | 关节电流。 |
| `/<chassis_id>/Chassis/State/JointEmcyCode` | `modi_system_msgs/msg/JointEmcyCodeArray` | `values` | 获取底盘关节 EMCY 故障事件。 |
| `/<chassis_id>/Chassis/State/JointPositions` | `modi_system_msgs/msg/JointPositions` | `joint_positions` | 获取转向关节位置等底盘关节位置。 |
| `/<chassis_id>/Chassis/State/JointTemperatures` | `modi_system_msgs/msg/JointTemperatures` | `joint_temperatures` | 关节温度。 |
| `/<chassis_id>/Chassis/State/JointVelocities` | `modi_system_msgs/msg/JointVelocities` | `joint_velocities` | 获取轮关节速度等底盘关节速度。 |
| `/<chassis_id>/Chassis/State/JointVoltages` | `modi_system_msgs/msg/JointVoltages` | `joint_voltages` | 关节电压。 |
| `/<chassis_id>/Chassis/State/LidarPointCloud` | `modi_system_msgs/msg/LidarPointCloud` | `frames` | 原始雷达点云。 |
| `/<chassis_id>/Chassis/State/LocalPath` | `modi_system_msgs/msg/PoseArray` | `poses` | 局部路径。 |
| `/<chassis_id>/Chassis/State/NavigationStatus` | `modi_system_msgs/msg/PlannerStatus` | `status`、`error_code` | 导航规划状态。 |
| `/<chassis_id>/Chassis/State/ServoState` | `modi_system_msgs/msg/ServoStateArray` | `values` | 监控轮关节和转向关节伺服状态。 |
| `/<chassis_id>/Chassis/State/SteeringVelocities` | `modi_system_msgs/msg/JointVelocities` | `joint_velocities` | 转向关节速度。 |
| `/<chassis_id>/Chassis/State/UltrasonicRadar` | `modi_system_msgs/msg/UltrasonicRadarState` | `distance_1` 至 `distance_8` | 接收当前八路距离。 |
| `/<chassis_id>/Chassis/State/WheelPositions` | `modi_system_msgs/msg/JointPositions` | `joint_positions` | 轮毂角度反馈，按轮关节顺序，不做单圈归一化，不支持时为空。 |
| `/<chassis_id>/Localization/State` | `modi_system_msgs/msg/LocalizationState` | `timestamp_ns`、`map_id`、`x`、`y`、`yaw`、`confidence`、`tracking_state`、`valid` | 定位置信度、地图与位姿。 |
| `/<chassis_id>/Slam/ImuBaseLink` | `modi_system_msgs/msg/SlamImu3D` | `timestamp_ns`、`accel_x`、`accel_y`、`accel_z`、`gyro_x`、`gyro_y`、`gyro_z` | 底盘坐标系下的惯性测量值。 |
| `/<chassis_id>/Slam/LocalMap` | `modi_system_msgs/msg/SlamPointCloud3D` | `timestamp_ns`、`points` | 局部地图点云。 |
| `/<chassis_id>/Slam/LocalizationCloud` | `modi_system_msgs/msg/SlamPointCloud3D` | `timestamp_ns`、`points` | 定位点云。 |

### 6.5 底盘实时发布话题

| ROS 2 话题名 | 消息类型 | 数据内容 | 典型用途 |
|---|---|---|---|
| `/<chassis_id>/Chassis/Motion/JoystickCommand` | `modi_system_msgs/msg/BaseVelocity` | `linear_x`、`linear_y`、`angular_z` | 摇杆速度指令，会驱动底盘。 |


## 7. 相机接口

`rclcpp` 使用 `modi_camera_msgs::srv` 和 `modi_camera_msgs::msg` 中的类型，`rclpy` 使用 `modi_camera_msgs.srv` 和 `modi_camera_msgs.msg`。服务前缀为 `/<chassis_id>/Camera`；空 ID 的前缀为 `/Camera`。

共有 11 个服务：

| 服务后缀 | ROS 服务类型 |
| --- | --- |
| `GetCameraNames` | `modi_camera_msgs/srv/GetCameraNames` |
| `GetCameraInfo` | `modi_camera_msgs/srv/GetCameraInfo` |
| `GetCameraState` | `modi_camera_msgs/srv/GetCameraState` |
| `GetIntrinsics` | `modi_camera_msgs/srv/GetCameraIntrinsics` |
| `GetExtrinsics` | `modi_camera_msgs/srv/GetCameraExtrinsics` |
| `SetCameraResolution` | `modi_camera_msgs/srv/SetCameraResolution` |
| `SetCameraFrameRate` | `modi_camera_msgs/srv/SetCameraFrameRate` |
| `StartCamera` | `modi_camera_msgs/srv/StartCamera` |
| `StopCamera` | `modi_camera_msgs/srv/StopCamera` |
| `StartRecording` | `modi_camera_msgs/srv/StartCameraRecording` |
| `StopRecording` | `modi_camera_msgs/srv/StopCameraRecording` |

请求中的 `name` 为服务端配置的逻辑名称，枚举请求不含 `name`。响应的 `error_code` 为本次调用结果，读取其他字段前须先确认其为 0。服务类型名称与路径后缀在内参、外参、录制启停四项上不同，以表中映射为准。

数据话题位于服务前缀下的 `/<name>/`，共两路；发布端使用 Best Effort、Volatile、Keep Last 深度 2。

| 话题后缀 | ROS 消息类型 |
| --- | --- |
| `Color` | `modi_camera_msgs/msg/CameraImage` |
| `Depth` | `modi_camera_msgs/msg/CameraImage` |

原生 ROS 2 没有单独的 FrameSet 服务或话题。调用方根据 `GetCameraInfo.enabled_streams` 选择图像通道，按同一相机、相同 `group_id` 组合完整帧组；丢帧时跳过不完整组，不按到达时间混合图像。


两个设置服务仅允许停止采集后调用，每次只改对应参数，下次 `StartCamera` 生效；宽高须同时为 `0` 或同时为正数，帧率不得为负数，`0` 表示 SDK 默认值。
客户端与服务端必须使用包含这两个设置服务的同版 `modi_camera_msgs` 和 DDS 类型注册。数据只在显式启动采集后发布，录制只由显式录制服务控制。
