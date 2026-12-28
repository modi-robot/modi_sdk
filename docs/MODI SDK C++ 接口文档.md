# MODI SDK C++ 接口文档

本文以表格形式说明 `modi_sdk` 的公开 C++ 接口。函数签名和默认值以
`include/modi_sdk/` 下的头文件为准。

## 目录

| 章节 | 接口与主题 |
|---|---|
| [1. 通用约定](#1-通用约定) | 头文件、命名空间、返回值和单位 |
| [2. 客户端 RobotClient](#2-robotclient) | [连接配置](#21-config) · [客户端接口](#22-客户端接口) · [实时回调](#23-实时回调辅助接口) |
| [3. 机械臂 RobotApi](#3-robotapi) | [模型](#31-modelapi) · [状态](#32-stateapi) · [运动控制](#33-motionapi) · [力控](#34-forceapi) · [算法](#35-algoapi) · [设备管理](#36-managerapi) · [固件升级](#关节再生制动板和工具-io-板固件升级) · [数字 IO](#37-ioapi) · [工具板夹爪接口](#38-eefapi) |
| [4. 底盘 ChassisApi](#4-chassisapi) | [模型](#41-chassismodelapi) · [状态](#42-chassisstateapi) · [电池查询](#421-电池分项查询) · [超声波雷达](#422-超声波雷达距离查询) · [运动控制](#43-chassismotionapi) · [设备管理与回充](#44-chassismanagerapi) · [建图与定位](#45-chassisslamapi) |
| [5. 数据结构与数值含义](#5-数据结构与数值含义) | [规划状态](#51-plannerstatus) · [控制器类型](#52-controllertype) · [伺服状态](#53-servostate) · [充电状态](#531-chargingstate) · [故障码](#54-faultcode) · [警告码](#55-warningcode) · [系统状态机](#56-系统状态机) · [基础结构和数组顺序](#57-基础结构和数组顺序) · [电池数据](#58-电池分项数据) |
| [6. 实时话题参考](#6-实时话题参考) | [消息结构](#61-消息数据结构) · [机器人订阅](#62-机器人实时订阅话题) · [机器人发布](#63-机器人实时发布话题) · [底盘订阅](#64-底盘实时订阅话题) · [使用注意事项](#65-使用注意事项) · [四方向融合安全状态](#66-四方向融合安全状态) |

| [7. 相机 CameraApi](#7-cameraapi) | [相机方法](#71-相机方法) · [相机结果类型](#72-相机结果类型) · [等待与生命周期](#73-等待与生命周期) |

## 1. 通用约定

| 项目 | 说明 |
|---|---|
| 命名空间 | `modi_sdk` |
| 主头文件 | `#include "modi_sdk/robot_client.hpp"` |
| 控制/配置返回值 | 通常 `0` 表示成功，负值表示参数、通信、超时或服务端拒绝等错误 |
| 状态查询失败 | 可能返回空向量、负值或 `valid=false` |
| 关节单位 | rad、rad/s、rad/s²、N·m |
| 位姿 | `[x,y,z,roll,pitch,yaw]`，单位 m/rad |
| 六维速度 | `[vx,vy,vz,wx,wy,wz]`，单位 m/s、rad/s |
| 六维力 | `[fx,fy,fz,tx,ty,tz]`，单位 N/N·m |

**机械臂 TCP 约定**

末端状态、正解、逆解目标和笛卡尔运动都使用世界系下的工具中心点（TCP），按配置的末端顺序排列。
未挂工具时 TCP 与法兰重合。位姿为 `[x, y, z, roll, pitch, yaw]`（m、rad），旋转顺序为 `Rz(yaw) Ry(pitch) Rx(roll)`。
线速度和经典线加速度取 TCP 处的值，线量和角量均沿世界轴表示。原始力传感器数据仍按传感器的参考点和坐标系返回。

位置伺服和笛卡尔阻抗可直接使用当前 TCP 位姿作为保持目标。工具偏移是法兰到 TCP 的相对变换，不能再次叠加到反馈上。
切换工具或更新偏移后，请重新读取 TCP 位姿并核对已保存的目标。旧版使用法兰目标的程序需先将目标转换为世界系 TCP 位姿。

## 2. RobotClient

### 2.1 Config

连接机械臂时，按[机械臂快速开发指南](机械臂快速开发指南.md#运行-c-示例)加载环境后，应用可读取
`MODI_ROBOT_ID` 和 `ROS_DOMAIN_ID` 并写入下面两个配置字段。
连接底盘时，请使用[底盘快速开发指南](底盘快速开发指南.md#获取底盘-id-和-dds-域号)中的底盘 ID 和 DDS 域号。

| 字段 | 默认值 | 参数说明 |
|---|---:|---|
| `target_robot_id` | 空字符串 | 机械臂填写 `system.robot_id`，底盘填写 `system.chassis_id`。 |
| `domain_id` | `0` | DDS Domain ID，必须与 `modi_system` 一致。 |
| `spin_frequency_hz` | `1000.0` | 实时话题线程频率，单位 Hz。 |
| `spin_cpu_id` | `-1` | 实时线程绑定的逻辑 CPU 编号，负值表示不绑定。 |
| `spin_priority` | `0` | 实时线程 `SCHED_FIFO` 优先级，非正值使用普通调度。 |
| `logger` | `nullptr` | 外部 spdlog 日志器；为空时 SDK 创建默认日志器。 |

### 2.2 客户端接口

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `RobotClient()` | 无 | 客户端对象 | 使用默认配置。 |
| `RobotClient(int domain_id)` | `domain_id`：DDS Domain ID | 客户端对象 | 使用指定 Domain ID。 |
| `RobotClient(const Config& config)` | `config`：完整客户端配置 | 客户端对象 | 使用完整配置。 |
| `RegisterSubscriber(topic_names, callback)` | `topic_names`：订阅话题列表；`callback`：实时回调 | `0` 成功，负值失败 | 必须在 `Start()` 前调用。 |
| `RemoveSubscriber(topic_name)` | `topic_name`：待移除话题 | `0` 成功，负值失败 | 移除订阅。 |
| `RegisterPublisher(topic_names, callback)` | `topic_names`：发布话题列表；`callback`：样本填充回调 | `0` 成功，负值失败 | 必须在 `Start()` 前调用。 |
| `RemovePublisher(topic_name)` | `topic_name`：待移除话题 | `0` 成功，负值失败 | 移除发布。 |
| `Start()` | 无 | `true` 成功，`false` 失败 | 启动 DDS 与实时线程。 |
| `Stop()` | 无 | 无 | 停止客户端，可重复调用。 |
| `Robot()` | 无 | `std::shared_ptr<RobotApi>` | 获取机器人功能门面。 |
| `Chassis()` | 无 | `std::shared_ptr<ChassisApi>` | 获取底盘功能门面。 |
| `Camera()` | 无 | `std::shared_ptr<CameraApi>` | 获取相机功能接口。 |

`Parser::Value<MsgT>(topic_name)` 返回指定订阅话题的最新消息副本；名称无效、未注册
或类型不匹配时返回 `MsgT{}`。`Publisher::Mutable<MsgT>(topic_name, value)` 成功返回
`0`，话题无效或类型不匹配返回 `-1`。

### 2.3 实时回调辅助接口

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `Parser::Value<MsgT>(topic_name)` | `MsgT`：话题消息类型；`topic_name`：已注册订阅话题 | 最新 `MsgT` 副本；失败返回 `MsgT{}` | 在订阅回调内读取最新消息。 |
| `Publisher::Mutable<MsgT>(topic_name, value)` | `MsgT`：话题消息类型；`topic_name`：已注册发布话题；`value`：本周期样本 | `0` 成功，`-1` 失败 | 在发布回调内更新待发送消息。 |

## 3. RobotApi

| 获取方法 | 返回值 | 功能 |
|---|---|---|
| `Model()` | `std::shared_ptr<ModelApi>` | 模型、工具和安装位姿。 |
| `State()` | `std::shared_ptr<StateApi>` | 关节、末端和故障状态。 |
| `Motion()` | `std::shared_ptr<MotionApi>` | 轨迹、速度和伺服控制。 |
| `Force()` | `std::shared_ptr<ForceApi>` | 力控配置。 |
| `Algo()` | `std::shared_ptr<AlgoApi>` | 运动学、动力学和标定。 |
| `Manager()` | `std::shared_ptr<ManagerApi>` | 电源、安全和故障管理。 |
| `Io()` | `std::shared_ptr<IoApi>` | 数字 IO。 |
| `Eef()` | `std::shared_ptr<EefApi>` | [工具板 EG2 夹爪](#38-eefapi)。 |

### 3.1 ModelApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `GetAllJointDOF()` | 无 | 全部关节自由度；失败为负值 | 包含非驱动关节。 |
| `GetActuatorJointDOF()` | 无 | 驱动关节自由度；失败为负值 | 运动目标长度应与此一致。 |
| `GetAllJointNames()` | 无 | 全部关节名；失败为空 | 顺序与系统配置一致。 |
| `GetActuatorJointNames()` | 无 | 驱动关节名；失败为空 | 与状态和目标数组顺序一致。 |
| `GetActuatorJointLimits(lower, upper)` | `lower`、`upper`：输出上下限 | `0` 成功，负值失败 | 单位 rad。 |
| `GetActuatorJointVelocityLimits(limits)` | 输出每关节最大速度幅值 | `0` 成功，失败清空输出 | rad/s，来自 WBC Model 的 URDF velocity。 |
| `GetActuatorJointCurrentLimits(limits)` | 输出每关节最大电流幅值 | `0` 成功，失败清空输出 | A，来自 WBC Model 的 URDF effort 原值（本项目约定）。 |
| `GetActuatorJointAccelerationLimits(limits)` | 输出每关节最大加速度幅值 | `0` 成功，失败清空输出 | rad/s²，来自 RobotConfig 注入的 WBC 配置。 |
| `GetEndEffectorVelocityLimits(translation, rotation)` | 输出各末端平移和旋转速度模长上限 | `0` 成功，失败清空两个输出 | m/s、rad/s，来自 RobotConfig 注入的 WBC 配置；单臂一项、双臂两项。 |
| `GetEndEffectorNames()` | 无 | 末端坐标系名称；失败为空 | 外层末端数组顺序依据。 |
| `GetRobotName()` | 无 | 顶层描述配置名称；失败为空 | 对应 `modi_config.yaml` 的 `system.robot_name`。 |
| `GetArmNames()` | 无 | 机械臂模型名称；失败为空 | 按 `arm.groups[]` 配置顺序返回。 |
| `AddToolModel(tool_name, ee_name, frame_xyzrpy, mass, com, inertia)` | 工具名、末端名、位姿、质量 kg、质心 m、惯量 | `0` 成功，负值失败 | 添加工具与负载模型。 |
| `RemoveToolModel(tool_name)` | `tool_name`：工具名 | `0` 成功，负值失败 | 删除工具模型。 |
| `GetTcpOffset(end_effector_name, pose, tool_name="")` | 末端名称、输出位姿、可选工具名 | `0` 成功，负值失败 | 省略工具名时读取该末端挂载工具的 TCP 偏移。未挂载时返回零偏移。 |
| `GetPayload(end_effector_name, mass, com, inertia, tool_name="")` | 末端名称、输出质量、质心和惯量、可选工具名 | `0` 成功，负值失败 | 省略工具名时读取该末端挂载的负载。未挂载时返回零负载。 |
| `GetControlPeriod()` | 无 | 控制周期，单位 s；失败时非正值 | 获取系统控制周期。 |
| `LoadCollisionPairs(path)` | `path`：碰撞对配置文件 | `0` 成功，负值失败 | 加载自碰撞检测对。 |
| `RemoveAllCollisionPairs()` | 无 | `0` 成功，负值失败 | 清空碰撞检测对。 |
| `GetFbasePosition()` | 无 | 每条机械臂的基座位姿；失败为空 | 外层顺序与 `GetArmNames()` 一致。 |
| `SetInstallationPosition(poses)` | `poses`：每条机械臂一个六维位姿 | `0` 成功，负值失败 | 顺序与 `GetArmNames()` 一致。 |

### 3.2 StateApi

以上关节限制按 `GetActuatorJointNames()` 排列，末端限制按 `GetEndEffectorNames()`
排列，双臂依次拼接。任一臂数据不可用则整个查询失败，不返回部分结果。
新增接口只提供限制数据，不增加运动规划器的速度或加速度限速行为。

以下关节数组按机器人、臂组、关节的系统配置顺序排列。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `GetControlMode()` | 无 | `std::vector<ControlMode>`；失败为空 | 每臂一个模式，与 `ModelApi::GetArmNames()` 同序；未知值为 `kUnknown`。 |
| `GetActuatorJointPositions()` | 无 | 关节位置数组，rad；失败为空 | 驱动关节位置。 |
| `GetActuatorJointVelocities()` | 无 | 关节速度数组，rad/s；失败为空 | 驱动关节速度。 |
| `GetActuatorJointAccelerations()` | 无 | 关节加速度数组，rad/s²；失败为空 | 驱动关节加速度。 |
| `GetActuatorJointTorquesData()` | 无 | 关节力矩数组，N·m；失败为空 | 驱动关节力矩。 |
| `GetJointsCurrents()` | 无 | 关节实际转矩电流数组，A；失败为空 | 数据来自驱动器实际电流反馈。 |
| `GetJointsVoltages()` | 无 | 关节母线电压数组，V；失败为空 | 数据来自驱动器母线电压反馈。 |
| `GetJointsTemperatures()` | 无 | 关节电机温度数组，℃；失败为空 | 数据来自驱动器电机温度反馈。 |
| `CheckActuatorJointLimits()` | 无 | 每关节限位标志；失败为空 | `true` 表示触发限位。 |
| `GetServoState()` | 无 | `ServoState` 数组；失败为空 | 每个数值含义见 5.3 节。 |
| `GetJointFaultCode()` | 无 | `FaultCode` 数组；失败为空 | 当前故障，每个故障码见 5.4 节。 |
| `GetJointEmcyCode()` | 无 | `FaultCode` 数组；无事件为 `kNone` | 读取后消费 EMCY 事件，故障码见 5.4 节。 |
| `GetJointWarningCode()` | 无 | `WarningCode` 数组；失败为空 | 每个警告码见 5.5 节。 |
| `GetEndEffectorPoses()` | 无 | 每末端一个六维位姿；失败为空 | 各 TCP 在世界系的 xyzRPY（m、rad）。 |
| `GetEndEffectorTwists()` | 无 | 每末端一个六维速度；失败为空 | 各 TCP 在世界系的线速度和角速度（m/s、rad/s）。 |
| `GetEndEffectorAccels()` | 无 | 每末端一个六维加速度；失败为空 | 各 TCP 在世界系的线加速度和角加速度（m/s²、rad/s²）。 |
| `GetEndEffectorWrenchesData()` | 无 | 每末端一个六维力；失败为空 | 单位 N/N·m。 |
| `GetComPose()` | 无 | 每机型的质心位姿；失败为空 | 外层顺序与配置一致。 |
| `GetFbasePosition()` | 无 | 每机型的浮动基位姿；失败为空 | 外层顺序与配置一致。 |
| `SelfCollisionsDetection()` | 无 | 碰撞对象名称对数组 | 当前 WBC 不支持几何自碰撞查询，接口返回空数组并记录错误。空数组不能作为无碰撞的判据。 |

### 3.3 MotionApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `MoveJoint(target_joints, velocity, acceleration, blocked=false)` | 目标关节 rad；速度 rad/s；加速度 rad/s²；是否阻塞 | `0` 成功，负值失败 | 关节点到点运动。 |
| `MoveLine(target_poses, velocity, acceleration, blocked=false)` | 每末端目标位姿；速度；加速度；是否阻塞 | `0` 成功，负值失败 | 笛卡尔直线运动。 |
| `MoveLineWaypoints(waypoints, velocity, acceleration, blend_radius=0.0)` | 每行按末端顺序填写各组 world 位姿 xyzRPY（m、rad），单末端 6 个数，双末端 12 个数。等效路径速度上限 m/s，加速度上限 m/s²，圆角半径 m | `0` 表示规划已接受，负值为错误码 | 一次提交整条轨迹。半径为 0 时逐段直线到点，正值时以相切圆弧过渡并到达最终目标。圆角空间不足时返回规划错误。 |
| `MoveSpline(waypoints, velocity, acceleration)` | 每行按末端顺序填写 world 位姿 xyzRPY（m、rad），单末端 6 个数，双末端 12 个数。等效路径速度上限 m/s、加速度上限 m/s²，均须为有限正数 | `0` 表示规划已接受，负值为错误码 | 各末端沿样条同步经过对应路点，点间可偏离折线。相邻重复行只处理一次，单个有效目标按直线规划。通过 `GetPlannerStatus()` 查询完成状态。 |
| `MovePose(target_poses, velocity, acceleration, blocked=false)` | 每末端目标位姿；速度；加速度；是否阻塞 | `0` 成功，负值失败 | 笛卡尔点到点运动。 |
| `MoveCircle(via1, via2, alpha, velocity, acceleration, blocked=false)` | 两组途经点；各末端圆弧角；速度；加速度；是否阻塞 | `0` 成功，负值失败 | 圆弧或整圆运动。 |
| `SpeedLine(target_twists, acceleration=0.2)` | 每末端六维速度；加速度 | `0` 成功，负值失败 | 控制世界系 TCP 线速度和角速度。 |
| `SpeedJoint(joint_velocities, acceleration=0.5)` | 关节速度；加速度 | `0` 成功，负值失败 | 关节速度控制。 |
| `ServoLine(target_poses, period)` | 每末端目标位姿；周期 s | `0` 成功，负值失败 | 世界系 TCP 目标位姿和伺服周期（s），用于位置伺服或笛卡尔阻抗。 |
| `ServoJoint(target_joints, period, target_velocity={}, target_acceleration={})` | 位置；周期 s；可选速度和加速度 | `0` 成功，负值失败 | 周期关节控制。 |
| `StopMotion(acceleration=8.0)` | 停止减速度 | `0` 成功，负值失败 | 停止当前运动。 |
| `GetPlannerStatus()` | 无 | `PlannerStatus` 整数值；失败 `-1` | 获取规划器状态。 |

### 3.4 ForceApi

二维参数外层顺序与 `GetEndEffectorNames()` 一致。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `FcEnable(type = ControllerType::kCartesianAdmittance)` | `ControllerType` 枚举 | `0` 成功，负值失败 | 启用力控。 |
| `FcDisable()` | 无 | `0` 成功，负值失败 | 禁用力控。 |
| `EnableFreeDrive(arm_name)` | `arm_name` 必须来自 `ModelApi::GetArmNames()` | `0` 成功，负值失败 | 为指定机械臂启用拖动示教；顶层聚合型号不可作为臂名。 |
| `DisableFreeDrive(arm_name)` | `arm_name` 必须来自 `ModelApi::GetArmNames()` | `0` 成功，负值失败 | 关闭拖动示教，并以退出瞬间实测位置切回 CSP 保持。 |
| `IsFreeDriveEnabled(arm_name)` | `arm_name` 必须来自 `ModelApi::GetArmNames()` | 完整进入 CST 且实时力矩持续有效时为 `true`；查询失败也为 `false` | 查询指定机械臂拖动示教状态。 |
| `GetBaseGravity(arm_name)` | `arm_name` 必须来自 `ModelApi::GetArmNames()` | `{gx, gy, gz}`，失败为空 | 从 HAL 获取指定机械臂 URDF `base_link` 中的测量重力，单位 `m/s²`；已应用 `gravity_sensor_position` 的 sensor→base 旋转。拖动启用时后端再结合 `T_world_base` 转为 world 重力传给 WBC。DDS 服务为 `/Robot/Force/GetBaseGravity`。 |
| `SetTaskFrame(types, frame_offsets)` | 坐标系类型；每末端六维偏移 | `0` 成功，负值失败 | 设置任务坐标系。 |
| `SetRefPoint(ref_points)` | 每末端参考点 | `0` 成功，负值失败 | 设置力控参考点。 |
| `SetGoalWrench(wrenches)` | 每末端六维目标力 | `0` 成功，负值失败 | 设置目标力。 |
| `SetWrenchThreshold(wrenches)` | 每末端六维阈值 | `0` 成功，负值失败 | 设置力阈值。 |
| `SetWrenchOffset(wrenches)` | 每末端六维偏移 | `0` 成功，负值失败 | 设置力传感器偏移。 |
| `SetCartesianSelectVector(selects)` | 每末端六自由度选择标志 | `0` 成功，负值失败 | 选择笛卡尔力控自由度。 |
| `SetJointSelectVector(selects)` | 每关节选择标志 | `0` 成功，负值失败 | 选择关节力控自由度。 |
| `SetCartesianFcParams(damps, stiffnesses)` | 每末端阻尼、刚度 | `0` 成功，负值失败 | 设置笛卡尔力控参数。 |
| `SetJointFcParams(damps, stiffnesses)` | 每关节阻尼、刚度 | `0` 成功，负值失败 | 设置关节力控参数。 |
| `SetNullSpaceParams(damps, stiffnesses)` | 零空间阻尼、刚度 | `0` 成功，负值失败 | 设置零空间参数。 |
| `GetGoalWrenches(wrenches)` | `wrenches`：输出参数 | `0` 成功，负值失败 | 获取目标六维力。 |
| `GetRefPointWrenches(wrenches)` | `wrenches`：输出参数 | `0` 成功，负值失败 | 获取参考点六维力。 |

拖动示教按机械臂独立启停。聚合运动或传统力控命令会跳过已经进入拖动示教的臂，
其余臂仍可运行；所有目标臂均处于拖动示教时返回模式冲突。
`ManagerApi::PowerOff()`、`BrakeLock()`、急停、故障和进程退出都会先关闭所有臂的
拖动示教，停止 CST 力矩输出，再继续抱闸和断使能。

### 3.5 AlgoApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `SolveIkPos(ref_q, target_poses, options, result_q, psi_selected)` | 参考关节位置、目标位姿、求解参数、输出关节位置和臂角 | `0` 成功，负值失败 | 使用非奇异的参考姿态。双臂模型的臂角输出为空。 |
| `SolveIk(ref_q, ref_dq, target_poses, options, result_q, result_dq, result_ddq, psi_selected)` | 参考关节位置和速度、目标位姿、求解参数及输出 | `0` 成功，负值失败 | 输出关节位置、速度、加速度和臂角。双臂模型的臂角输出为空。 |
| `FkPosSolver(joint_positions, result_poses)` | 关节位置；输出末端位姿 | `0` 成功，负值失败 | 正解返回世界系 TCP 位姿。 |
| `FkSolver(q, dq, ddq, poses, twists, accelerations)` | 关节状态；输出末端位姿、速度、加速度 | `0` 成功，负值失败 | 正解返回世界系 TCP 位姿、速度和加速度。 |
| `IdSolver(q, dq, ddq, torques)` | 关节状态；输出力矩 | `0` 成功，负值失败 | 逆动力学。 |
| `SetFrameTaskWeight(frame_name, task_type, position_weight, orientation_weight)` | 坐标系名、任务类型、位置/姿态权重 | `0` 成功，负值失败 | 设置坐标系任务权重。 |
| `GetFrameTaskWeight(frame_name, task_type, position_weight, orientation_weight)` | 末端名称，其余为输出 | 当前 WBC 返回负值 | 当前求解器不支持坐标系任务权重查询。 |
| `SetPostureJointWeight(joint_name, weight)` | 关节名、权重 | `0` 成功，负值失败 | 设置姿态关节权重。 |
| `GetPostureJointWeight(joint_name)` | 关节名 | 当前返回 `-1` | 当前求解器不支持姿态关节权重查询。 |
| `SetKineticEnergyTaskWeight(weight)` | 权重 | `0` 成功，负值失败 | 设置动能任务权重。 |
| `GetKineticEnergyTaskWeight()` | 无 | 当前返回 `-1` | 当前求解器不支持动能权重查询。 |
| `SetComConstraintSquareSize(side_length)` | 正方形边长，单位 m | `0` 成功，负值失败 | 设置质心约束范围。 |
| `GetComConstraintSquareSize()` | 无 | 边长（m），约束未启用或查询失败返回 `-1` | 获取质心约束范围。 |
| `MaskDof(joint_name)` | 关节名 | `0` 成功，负值失败 | 屏蔽自由度。 |
| `UnmaskDof(joint_name)` | 关节名 | `0` 成功，负值失败 | 解除屏蔽。 |
| `CalibrationPayload(sensor_in_flange, poses, sensor_datas, mass, com, inertia, offsets)` | 安装位姿及各样本均含 6 个有限数值，采样位姿与力传感器数据一一对应 | `0` 成功，负值失败 | 仅计算负载参数和力偏移，不写入工具模型。 |

### 3.6 ManagerApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `PowerOn()` / `PowerOff()` | 无 | `0` 成功，负值失败 | 机器人上下电。 |
| `BrakeRelease()` / `BrakeLock()` | 无 | `0` 成功，负值失败 | 释放或锁定抱闸。 |
| `ClearFaults()` | 无 | `0` 成功，负值失败 | 清除可恢复故障。 |
| `GetCollisionSensitivity(arm_name, sensitivity)` | 机械臂名称；`CollisionSensitivity&` 输出 | `0` 成功，负值失败；失败输出 -1 | 读取指定臂碰撞等级：Off=0、Low=1、Medium=2、High=3；空名称要求各臂等级一致，否则返回错误。 |
| `SetCollisionSensitivity(arm_name, sensitivity)` | 机械臂名称；`CollisionSensitivity` | `0` 成功，负值失败 | 立即应用到指定臂；显式传入空名称时应用到全部臂。Scope 按臂保存到 `config/robot_config.yaml`，与安装位姿同一路径，并在启动时通过 SDK 恢复。 |
| `GetRobotDomainId()` | 无 | Domain ID；失败 `-1` | 获取配置中的 Domain ID。 |
| `SetRobotDomainId(domain_id)` | 新 Domain ID | `0` 成功，负值失败 | 修改后需重启 System/SDK。 |
| `Estop(trigger)` | `true` 触发，`false` 清除 | `0` 成功，负值失败 | 控制急停。 |
| `GetSafetyState()` | 无 | `SafetyState` 整数；失败 `-1` | 获取安全状态机。 |
| `GetRobotState()` | 无 | `RobotState` 整数；失败 `-1` | 获取机器人状态机。 |

#### 关节、再生制动板和工具 IO 板固件升级

通过 `client.Robot()->Manager()` 调用。先将整机下使能并确认安全状态正常。所有升级任务串行执行，调用应放在非实时线程。

| 接口 | 参数说明 | 返回值 |
|---|---|---|
| `StartJointFirmwareUpgrade(joint_name, firmware, job_id, message)` | 关节名、完整关节固件字节，输出任务号和受理或拒绝说明。 | `0` 已受理，失败时任务号为 0。 |
| `StartBoardFirmwareUpgrade(arm_name, board_type, firmware, job_id, message)` | `GetArmNames()` 返回的机械臂名称、板卡类型、完整板卡固件字节，输出任务号和受理或拒绝说明。 | `0` 已受理，失败时任务号为 0。 |
| `GetJointFirmwareUpgradeStatus(job_id, status, operation_error_code, message)` | 关节与板卡共用此接口，按任务号读状态、任务错误码和结果说明。 | `0` 查询成功，负值表示查询失败。 |

三个 C++ 接口都要求传入 `std::string& message` 作为最后一个输出参数。每次调用会覆盖原有内容，参数无效或未收到有效应答时会清空。使用旧签名的程序需要补传该参数并重新编译。

板卡类型沿用 CanEvo 模块编号。传 `2` 升级指定机械臂的再生制动板（镜像型号 `MD_BASE_V1`），传 `3` 升级该臂的工具 IO 板（`MD_TOOL_V1`）。请使用对应设备的完整 `.bin` 文件，保留 128 字节 MODI 文件头，文件总大小不超过 512 KiB。目标版本从镜像头读取。SDK 会检查板卡类型与镜像型号是否一致，修改文件名不会改变镜像型号。

受理后用任务号查询，状态为 `1` 已排队、`2` 正在传输、`3` 正在验证、`4` 成功或 `5` 失败。只有状态为 `4` 才表示升级成功。若状态为 `5`，查看 `operation_error_code` 和 `message` 了解失败原因。

Python 调用的输入参数保持不变。返回元组末尾增加了 `message`，请按下表解包。

| 调用 | 返回值 |
|---|---|
| `manager.start_joint_firmware_upgrade(joint_name, list(image_bytes))` | `ret, job_id, message` |
| `manager.start_board_firmware_upgrade(arm_name, board_type, list(image_bytes))` | `ret, job_id, message` |
| `manager.get_joint_firmware_upgrade_status(job_id)` | `ret, status, operation_error_code, message` |

### 3.7 IoApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `SetBoardDo(channel, value)` | 控制柜通道号、输出值 | `0` 成功，负值失败 | 设置控制柜 DO。 |
| `GetBoardDi()` / `GetBoardDo()` | 无 | DI/DO 状态数组；失败为空 | 获取控制柜 IO。 |
| `SetToolDo(channel, value)` | 工具端通道号、输出值 | `0` 成功，负值失败 | 设置工具端 DO。 |
| `GetToolDi()` / `GetToolDo()` | 无 | DI/DO 状态数组；失败为空 | 获取工具端 IO。 |

### 3.8 EefApi

通过 `client.Robot()->Eef()` 查询和控制工具板上的 EG2 夹爪。`arm_name` 使用 `ModelApi::GetArmNames()` 返回的机械臂名称。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `GetToolGripperOpening(arm_name, opening)` | `std::uint16_t&` 输出开度 | `0` 成功，非零失败 | 读取实际开度，标称范围 0～1000，除以 10 得到百分比。 |
| `GetToolGripperTemperature(arm_name, temperature_c)` | `std::int16_t&` 输出温度 | `0` 成功，非零失败 | 读取驱动器温度，单位 ℃。 |
| `GetToolGripperFaultCode(arm_name, fault_code)` | `std::uint16_t&` 输出故障位图 | `0` 成功，非零失败 | 读取故障位图，`fault_code` 为 0 表示无故障。 |
| `GetToolGripperStatus(arm_name, status)` | `ToolGripperStatus&` 输出状态 | `0` 成功，非零失败 | 读取夹爪运行状态。 |
| `SetToolGripperPosition(arm_name, opening)` | 目标开度 1～100% | `0` 已受理，非零失败 | 沿用当前速度和力度，仅保留最新目标。 |
| `SetToolGripperPositionWithParameters(arm_name, opening, force, speed, continuous)` | 开度 1～100%、力度原始值 100～1000、速度 1～100%、夹取模式 | `0` 已受理，非零失败 | 同时设置开度、力度、速度和夹取模式。仅支持 CanEvo。 |
| `SetToolGripperForceAndSpeed(arm_name, force, speed)` | 力度原始值 100～1000、速度 1～100% | `0` 已受理，非零失败 | 设置开度模式下的力度和速度，不触发开合。 |
| `SetToolGripperCatch(arm_name, speed, force, continuous = false)` | 速度 1～100%、夹持力阈值 50～1000 gf、夹取模式 | `0` 已受理，非零失败 | 按指定速度和夹持力阈值夹取。 |
| `SetToolGripperRelease(arm_name, speed)` | 速度 1～100% | `0` 已受理，非零失败 | 张开至最大开口。 |
| `SetToolGripperStop(arm_name, stop = true)` | `stop` 仅支持 `true` | `0` 已受理，非零失败 | 优先停止夹爪，取消尚未发送的开度目标。 |
| `ClearToolGripperFault(arm_name)` | 机械臂名称 | `0` 已受理，非零失败 | 清除可恢复故障。过温故障在降温后自动恢复。 |

查询失败时输出参数保持原值。尚无反馈或反馈超过 500 ms 时返回 `-402010`。
开度和速度指令使用整数百分比。`continuous` 为 `false` 时夹取一次，为 `true` 时持续夹取。

设置开度、夹取和松开要求安全状态为 `Normal`、机器人状态为 `Running`。写入后需通过状态反馈确认执行结果。
关节急停和清故障不会自动停止夹爪或清除夹爪故障，须分别调用 `SetToolGripperStop` 和 `ClearToolGripperFault`。

## 4. ChassisApi

| 获取方法 | 返回值 | 功能 |
|---|---|---|
| `Model()` | `std::shared_ptr<ChassisModelApi>` | [底盘型号、轮组和运动限制](#41-chassismodelapi)。 |
| `State()` | `std::shared_ptr<ChassisStateApi>` | [关节、定位、导航、电池和传感器状态](#42-chassisstateapi)。 |
| `Motion()` | `std::shared_ptr<ChassisMotionApi>` | [速度控制、地图导航和停车](#43-chassismotionapi)。 |
| `Manager()` | `std::shared_ptr<ChassisManagerApi>` | [电源、安全、通信标识和自动回充](#44-chassismanagerapi)。 |
| `Slam()` | `std::shared_ptr<ChassisSlamApi>` | [建图、定位、地图编辑和充电桩位](#45-chassisslamapi)。 |

### 4.1 ChassisModelApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `GetChassisName(chassis_name)` | `std::string&` 输出型号 | `0` 成功，非零失败 | 读取当前底盘型号。通信标识由 `GetChassisId` 查询。 |
| `GetSteeringJointNames(names)` | `std::vector<std::string>&` 输出名称 | `0` 成功，非零失败 | 读取转向关节名。无转向关节时为空。 |
| `GetWheelJointNames(names)` | `std::vector<std::string>&` 输出名称 | `0` 成功，非零失败 | 按模型配置顺序读取驱动轮关节名。 |
| `GetWheelCount(wheel_count)` | `int&` 输出轮组数量 | `0` 成功，非零失败 | 读取轮组数量，与轮心安装位置的条目数一致。 |
| `GetSteeringPositionLimits(limits)` | `std::vector<std::pair<double, double>>&` 输出限位 | `0` 成功，非零失败 | 按转向关节顺序返回下限和上限，单位 rad。 |
| `GetWheelMountPoses(poses)` | `std::vector<std::vector<double>>&` 输出轮心位置 | `0` 成功，非零失败 | 按驱动轮顺序返回 `base_link` 坐标系中的 `[x, y, z]`，单位 m。 |
| `GetWheelRadius(wheel_radius)` | `double&` 输出半径 | `0` 成功，非零失败 | 读取驱动轮半径，单位 m。 |
| `GetControlPeriod(control_period)` | `double&` 输出周期 | `0` 成功，非零失败 | 读取底盘控制周期，单位 s。 |
| `GetFirmwareVersions(wheel_protocol_versions, wheel_firmware_versions, wheel_hardware_versions, steering_protocol_versions, steering_firmware_versions, steering_hardware_versions)` | 六个 `std::vector<std::string>&` 输出版本号 | `0` 成功，非零失败 | 先返回轮毂，再返回转向关节的协议、固件和硬件版本。设备不支持的版本数组可为空。 |
| `GetMaxBaseLinearSpeed(speed)` | `double&` 输出速度 | `0` 成功，非零失败 | 读取最大线速度，单位 m/s。 |
| `GetMaxBaseAngularSpeed(speed)` | `double&` 输出速度 | `0` 成功，非零失败 | 读取最大角速度，单位 rad/s。 |
| `GetMaxBaseLinearAccel(accel)` | `double&` 输出加速度 | `0` 成功，非零失败 | 读取最大线加速度，单位 m/s²。 |
| `GetMaxBaseAngularAccel(accel)` | `double&` 输出加速度 | `0` 成功，非零失败 | 读取最大角加速度，单位 rad/s²。 |
| `SetMaxBaseLinearSpeed(speed)` | 最大线速度，单位 m/s | `0` 成功，非零失败 | 设置运行时线速度上限。 |
| `SetMaxBaseAngularSpeed(speed)` | 最大角速度，单位 rad/s | `0` 成功，非零失败 | 设置运行时角速度上限。 |
| `SetMaxBaseLinearAccel(accel)` | 最大线加速度，单位 m/s² | `0` 成功，非零失败 | 设置运行时线加速度上限。 |
| `SetMaxBaseAngularAccel(accel)` | 最大角加速度，单位 rad/s² | `0` 成功，非零失败 | 设置运行时角加速度上限。 |

### 4.2 ChassisStateApi

查询成功后读取输出参数。除机械摇杆状态外，查询失败时保留输出原值。轮关节与转向关节合并返回时，轮关节在前。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `GetSteeringPositions(positions)` | `std::vector<double>&` 输出舵角 | `0` 成功，非零失败 | 按转向关节顺序返回实际舵角，单位 rad。 |
| `GetWheelPositions(positions)` | `std::vector<double>&` 输出轮角 | `0` 成功，非零失败 | 按驱动轮顺序返回累计轮角，单位 rad。 |
| `GetWheelSpeeds(speeds)` | `std::vector<double>&` 输出轮速 | `0` 成功，非零失败 | 按驱动轮顺序返回角速度，单位 rad/s。 |
| `GetBaseVelocity(velocity)` | `ChassisBaseVelocity&` 输出速度 | `0` 成功，非零失败 | 读取车体坐标系下的线速度（m/s）和偏航角速度（rad/s）。 |
| `GetBasePose(pose)` | `ChassisBasePose&` 输出位姿 | `0` 成功，非零失败 | 读取地图坐标系下的位姿。仅在 `pose.valid` 为 `true` 时使用。 |
| `GetNavigationStatus(status)` | `ChassisNavigationStatus&` 输出导航状态 | `0` 成功，非零失败 | 任务状态包括 `kIdle`、`kRunning`、`kFinished`、`kError` 和 `kUnknown`。 |
| `GetGlobalPath(path)` | `Path2D&` 输出全局路径 | `0` 成功，非零失败 | 读取地图坐标系下的全局路径。 |
| `GetLocalPath(path)` | `Path2D&` 输出局部路径 | `0` 成功，非零失败 | 最多返回 128 个位姿，无有效路径时为空。 |
| `GetMechanicalJoystickState(state)` | `MechanicalJoystickState&` 输出摇杆状态 | `0` 成功，非零失败 | 读取连接、接管、回中、档位、轴值和故障信息。失败时清空状态。 |
| `GetDirectionalSafetyStatus(status)` | `std::array<SafetyStatus, 4>&` 输出安全等级 | `0` 成功，非零失败 | 按前、右、后、左顺序返回[融合安全状态](#66-四方向融合安全状态)。 |
| `GetJointsCurrents(currents)` | `std::vector<double>&` 输出电流 | `0` 成功，非零失败 | 读取各关节电流，单位以设备上报为准。 |
| `GetJointsVoltages(voltages)` | `std::vector<double>&` 输出电压 | `0` 成功，非零失败 | 读取各关节电压，单位以设备上报为准。 |
| `GetJointsTemperatures(temperatures)` | `std::vector<double>&` 输出温度 | `0` 成功，非零失败 | 读取各关节温度，单位以设备上报为准。 |
| `GetServoState(states)` | `std::vector<ServoState>&` 输出伺服状态 | `0` 成功，非零失败 | 读取各关节的[伺服状态](#53-servostate)。 |
| `GetJointFaultCode(fault_codes)` | `std::vector<FaultCode>&` 输出故障码 | `0` 成功，非零失败 | 按设备上报顺序返回当前[故障码](#54-faultcode)。 |
| `GetJointEmcyCode(emcy_codes)` | `std::vector<FaultCode>&` 输出紧急报文码 | `0` 成功，非零失败 | 读取后消费事件，无事件时为 `kNone`。超时后重试可能无法读到同一事件。 |
| `GetJointWarningCode(warning_codes)` | `std::vector<WarningCode>&` 输出警告码 | `0` 成功，非零失败 | 按设备上报顺序返回当前[警告码](#55-warningcode)。 |

#### 4.2.1 电池分项查询

电池数组按 `battery.id` 的舱位顺序排列。各分项独立读取，数据有效性见[电池分项数据](#58-电池分项数据)。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `HasBattery(present)` | `std::vector<bool>&` 输出在位状态 | `0` 成功，非零失败 | 无电池或数据超时时为 `false`。 |
| `GetBatteryCurrents(currents)` | `std::vector<double>&` 输出电流 | `0` 成功，非零失败 | 读取各舱电流，单位 A。 |
| `GetBatteryVoltages(voltages)` | `std::vector<double>&` 输出电压 | `0` 成功，非零失败 | 读取各舱电压，单位 V。 |
| `GetBatterySoc(soc)` | `std::vector<double>&` 输出剩余电量 | `0` 成功，非零失败 | 读取各舱相对 SOC，单位 %。 |
| `GetBatteryTemperatures(temperatures)` | `std::vector<double>&` 输出温度 | `0` 成功，非零失败 | 读取各舱温度，单位 ℃。 |
| `GetBatteryChargingStates(states)` | `std::vector<ChargingState>&` 输出充电状态 | `0` 成功，非零失败 | 读取各舱[充电状态](#531-chargingstate)。无电池时为 `kNotConnected`。 |
| `GetBatteryErrorBits(error_bits)` | `std::vector<std::uint32_t>&` 输出故障位图 | `0` 成功，非零失败 | 读取各舱的电池故障位。 |
| `GetBatteryWarningBits(warning_bits)` | `std::vector<std::uint32_t>&` 输出警告位图 | `0` 成功，非零失败 | 读取各舱的电池警告位。 |
| `GetChargerFaultCode(fault_code)` | `std::optional<std::uint8_t>&` 输出充电器故障码 | `0` 成功，非零失败 | 无有效数据时为空，值为 `0` 表示充电器无故障。 |

#### 4.2.2 超声波雷达距离查询

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `GetUltrasonicRadarData(data)` | `UltrasonicRadarData&` 输出八路距离 | `0` 成功，非零失败 | `distance_1` 至 `distance_8` 对应地址 1～8，单位 m。无有效距离时为 `-1.0`。 |

### 4.3 ChassisMotionApi

`vx` 和 `vy` 分别为车体前向和左向速度，单位 m/s。`wz` 为绕车体 Z 轴的角速度，单位 rad/s。
地图导航要求定位有效。路径不能为空，循环导航至少需要两个目标点。任务进度通过 `GetNavigationStatus` 查询。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `SetTranslationVelocity(vx, vy)` | 前向、左向速度 | `0` 成功，非零失败 | 控制底盘平移，角速度为零。 |
| `SetAckermannVelocity(vx, wz)` | 前向速度、偏航角速度 | `0` 成功，非零失败 | 控制底盘前进和转向，横向速度为零。 |
| `SetHolonomicVelocity(vx, vy, wz)` | 前向、左向速度和偏航角速度 | `0` 成功，非零失败 | 控制底盘全向运动。 |
| `MoveTranslateInMap(target_pose)` | 地图系目标 `ChassisBasePose` | `0` 已受理，非零失败 | 保持起始朝向平移，忽略目标偏航角。 |
| `MoveTranslateInMap(target_path, loop_navigation = false)` | `Path2D` 目标序列、是否循环 | `0` 已受理，非零失败 | 保持起始朝向依次平移至各目标点。 |
| `MoveAckermannInMap(target_pose)` | 地图系目标 `ChassisBasePose` | `0` 已受理，非零失败 | 以阿克曼运动方式导航至目标位姿。 |
| `MoveAckermannInMap(target_path, loop_navigation = false)` | `Path2D` 目标序列、是否循环 | `0` 已受理，非零失败 | 按顺序执行阿克曼导航，保留各点朝向。 |
| `MoveHolonomicInMap(target_pose)` | 地图系目标 `ChassisBasePose` | `0` 已受理，非零失败 | 以全向运动方式导航至目标位姿。 |
| `MoveHolonomicInMap(target_path, loop_navigation = false)` | `Path2D` 目标序列、是否循环 | `0` 已受理，非零失败 | 按顺序执行全向导航，保留各点朝向。 |
| `TraverseInMap(rectangle)` | `Path2D`，按边排列的四个角点或首尾闭合的五个点 | `0` 已受理，非零失败 | 由控制器规划并遍历矩形区域。角点定义区域边界。 |
| `SetNavigationSpeedScale(scale)` | 比例 0.01～1.0 | `0` 成功，非零失败 | 调整导航线速度和偏航角速度上限。自动任务执行期间不可调整，不影响直接速度控制。 |
| `StopMotion(deceleration = 0.5)` | 有限正数，单位 m/s² | `0` 成功，非零失败 | 取消当前运动并停车。对接进行中时取消对接。 |

### 4.4 ChassisManagerApi

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `PowerOn()` / `PowerOff()` | 无 | `0` 成功，非零失败 | 底盘上电或下电。 |
| `ClearFaults()` | 无 | `0` 成功，非零失败 | 清除可恢复故障。 |
| `Estop(trigger)` | `true` 触发，`false` 请求清除 | `0` 成功，非零失败 | 控制底盘急停。 |
| `GetSafetyState(state)` | `SafetyState&` 输出安全状态 | `0` 成功，非零失败 | 读取底盘安全状态。 |
| `GetChassisState(state)` | `ChassisFsmState&` 输出电源状态 | `0` 成功，非零失败 | 读取底盘上下电状态。实际速度由 `GetBaseVelocity` 查询。 |
| `GetDomainId(domain_id)` | `int&` 输出域号 | `0` 成功，非零失败 | 读取保存的 DDS 域号，重启前可能与当前通信域不同。 |
| `SetDomainId(domain_id)` | DDS 域号 0～232 | `0` 成功，非零失败 | 保存新域号，重启底盘节点和 SDK 后生效。 |
| `GetChassisId(chassis_id)` | `std::string&` 输出底盘 ID | `0` 成功，非零失败 | 读取通信标识，空字符串表示未使用标识前缀。 |
| `SetChassisId(chassis_id)` | 底盘 ID 字符串 | `0` 成功，非零失败 | 保存通信标识，重启后生效。传入空字符串关闭标识前缀。 |
| `SetSafetyParameters(danger_m, warning_m, reduction_percent)` | 0 ≤ 危险距离 ≤ 警告距离（m），降速比例 0～100% | `0` 成功，非零失败 | 参数须为有限值。导航、任务收尾或回充期间无法更改。重启后恢复配置值。 |
| `GetSafetyParameters(danger_m, warning_m, reduction_percent)` | 三个 `double&` 输出距离和降速比例 | `0` 成功，非零失败 | 读取危险距离、警告距离和警告区降速百分比。 |
| `SetSafetyStopEnabled(enabled)` | `true` 启用，`false` 关闭 | `0` 成功，非零失败 | 设置自动安全停车开关，不改变手动急停状态。 |
| `GetSafetyStopEnabled(enabled)` | `bool&` 输出开关状态 | `0` 成功，非零失败 | 读取自动安全停车开关。 |
| `StartDocking()` | 无 | `0` 已受理，非零失败 | 启动回充。充电器已连接时停稳后直接充电，否则需有效定位和充电桩位。 |
| `CancelDocking()` | 无 | `0` 已受理，非零失败 | 请求停止回充运动和充电，保留定位。`active` 变为 `false` 后会话结束。 |
| `GetDockingState(state)` | `ChassisDockingState&` 输出回充状态 | `0` 成功，非零失败 | 读取会话状态。查询成功后仍需检查 `state.task_error_code`。 |

| `ChassisDockingState` 字段 | 含义 |
|---|---|
| `state` / `message` | 当前回充阶段及说明。 |
| `active` | 回桩、充电、满电待机及关闭确认期间为 `true`，会话结束后为 `false`。 |
| `charged_once` | 本次会话是否已充满过。 |
| `charging_enabled` | 是否已允许本轮充电。实际电流由 `GetBatteryCurrents` 查询。 |
| `recharge_soc_threshold` | 满电待机后重新充电的 SOC 阈值，单位 %。 |
| `task_error_code` | 回充任务错误码，独立于查询接口的返回码。 |
| `target_distance_m` / `travelled_distance_m` | 精对接目标距离和已行进距离，单位 m。 |
| `safety_override_active` | 回充期间是否使用临时安全距离设置。 |

### 4.5 ChassisSlamApi

通过 `client.Chassis()->Slam()` 或 `client.Slam()` 获取接口。`map_name` 为控制器上的地图名称。
地图坐标和线宽单位为 m，偏航角单位为 rad。

| 接口 | 参数说明 | 返回值 | 说明 |
|---|---|---|---|
| `GetMapList(maps)` | `std::vector<std::string>&` 输出地图名称 | `0` 成功，非零失败 | 读取可用地图列表，允许为空。 |
| `GetCurrentMapInfo(map)` | `GridMapInfo&` 输出地图信息 | `0` 成功，非零失败 | 读取当前地图名称和二维栅格。占用值为 0～100，负值表示未知。未加载地图时返回错误。 |
| `LoadMap(map_name)` | 已有地图名称 | `0` 成功，非零失败 | 加载指定地图，加载后需单独启动定位。 |
| `SetSlamMode(mode)` | `SlamMode` 枚举 | `0` 成功，非零失败 | `kMapping` 建图，`kLocalization` 定位，`kIdle` 空闲。退出建图前需保存或丢弃结果。 |
| `GetSlamMode(mode)` | `SlamMode&` 输出模式 | `0` 成功，非零失败 | 读取当前模式。定位是否有效由 `GetBasePose` 返回的 `pose.valid` 判断。 |
| `SaveMapping(map_name)` | 新地图名称 | `0` 成功，非零失败 | 保存地图并启动定位，不覆盖已有地图。调用可能长时间阻塞，失败后应检查地图是否已生成。 |
| `DiscardMapping()` | 无 | `0` 成功，非零失败 | 丢弃本次未保存的建图结果并停止 SLAM。 |
| `RemoveMap(map_name)` | 待删除的地图名称 | `0` 成功，非零失败 | 删除指定地图，当前加载的地图不可删除。 |
| `GetPointCloud(cloud)` | `PointCloud3D&` 输出点云 | `0` 成功，非零失败 | 读取定位时最新一帧地图系点云，最多 5000 点。`timestamp_ns` 为 0 表示无有效帧。 |
| `GetChargingStationPose(configured, pose)` | `bool&` 和 `ChassisBasePose&` 输出配置状态与桩位 | `0` 成功，非零失败 | 读取当前地图中生效的桩位。未配置时 `configured` 为 `false`，位姿无效。 |
| `SetChargingStationPose(configured, pose)` | 是否指定人工桩位、地图系位姿 | `0` 成功，非零失败 | `true` 时按坐标和偏航角设置桩位，忽略 `pose.valid`。`false` 时恢复首个自动桩位，无自动桩位时清除配置。 |
| `AddMapLine(start_x, start_y, end_x, end_y, line_width, result)` | 起点、终点、线宽和编辑结果 | `0` 成功，非零失败 | 添加线段障碍。线宽无效时使用一格宽度。 |
| `AddMapRectangle(min_x, min_y, max_x, max_y, fill, line_width, result)` | 矩形对角坐标、填充标志、线宽和编辑结果 | `0` 成功，非零失败 | 添加矩形障碍。 |
| `AddMapPolygon(vertices, fill, line_width, result)` | 有序顶点、填充标志、线宽和编辑结果 | `0` 成功，非零失败 | 添加多边形障碍。 |
| `DeleteMapRectangle(min_x, min_y, max_x, max_y, result)` | 矩形对角坐标和编辑结果 | `0` 成功，非零失败 | 将矩形内部栅格设为空闲，无法撤销。 |
| `DeleteMapPolygon(vertices, result)` | 有序顶点和编辑结果 | `0` 成功，非零失败 | 将多边形内部栅格设为空闲。 |

`vertices` 为 `std::vector<std::pair<double, double>>`，至少包含三个顶点。
`fill` 为 `true` 时填充内部并忽略线宽，为 `false` 时仅绘制边框。
`result` 为 `MapEditResult&` 输出参数，包含变更栅格数、序号和结果说明。

## 5. 数据结构与数值含义

本章集中说明 SDK 公共类型中每个数字的含义。关节状态、故障和警告数组按系统配置中的
机器人、臂组、关节顺序排列；底盘 `ServoState`、故障和警告数组按“轮关节在前、
转向关节在后”排列。

### 5.1 PlannerStatus

| 枚举值 | 数值 | 含义 |
|---|---:|---|
| `kError` | `-1` | 规划失败、执行错误或状态查询失败。 |
| `kIdle` | `0` | 规划器空闲，当前没有运动任务。 |
| `kPlanning` | `1` | 正在规划或执行运动。 |
| `kFinished` | `2` | 当前运动任务已完成。 |

### 5.2 ControllerType

| 枚举值 | 数值 | 含义 |
|---|---:|---|
| `kCartesianAdmittance` | `0` | 笛卡尔空间导纳控制。 |
| `kJointAdmittance` | `1` | 关节空间导纳控制。 |
| `kCartesianImpedance` | `2` | 笛卡尔空间阻抗控制。 |
| `kJointImpedance` | `3` | 关节空间阻抗控制。 |

### 5.3 ServoState

`GetServoState()` 返回的每个数字都应转换为 `modi_sdk::ServoState` 后判断。

| 枚举值 | 十六进制 | 十进制 | 含义 |
|---|---:|---:|---|
| `kInit` | `0x00` | `0` | 初始化中，尚未进入可使能状态。 |
| `kDisabled` | `0x01` | `1` | 伺服未使能。 |
| `kReady` | `0x02` | `2` | 已就绪，等待使能。 |
| `kRunning` | `0x03` | `3` | 伺服已使能并处于运行状态。 |
| `kQuickStop` | `0x04` | `4` | 正在执行快速停机。 |
| `kFaultReaction` | `0x06` | `6` | 正在执行故障响应。 |
| `kFault` | `0x07` | `7` | 处于故障状态，需排除并清除故障。 |
| `kInitFault` | `0x08` | `8` | 初始化阶段发生故障。 |
| `kUnknown` | `0xFF` | `255` | 未知、无效或当前后端不支持的状态。 |

### 5.3.1 ChargingState

`GetBatteryChargingStates()` 返回 `modi_sdk::ChargingState` 枚举，直接按枚举判断；DDS 话题和服务按字符串名上报，SDK 负责解析。

| 枚举值 | 数值 | 含义 |
|---|---:|---|
| `kNotConnected` | `0` | 该舱无电池，或充电器未连接。 |
| `kConnected` | `1` | 充电器已连接，尚未检测到充电电流。 |
| `kCharging` | `2` | 充电器已连接，且检测到充电电流（大于 0.1 A）。 |
| `kFullyCharged` | `3` | BMS `0x180` 报告整组充电完成，映射当前参与充电的舱位。 |

### 5.4 FaultCode

`GetJointFaultCode()` 查询设备当前故障；`GetJointEmcyCode()` 读取待处理 EMCY 事件，
成功读取后事件会被消费。未收录的设备故障应保留原始 16 位数值，并结合对应设备手册
解释。

| 枚举值 | 故障码 | 含义 |
|---|---:|---|
| `kNone` | `0x0000` | 无故障。 |
| `kOverCurrent` | `0x2130` | 相电流过流。 |
| `kBusOverVoltage` | `0x3210` | 母线电压过高。 |
| `kBusUnderVoltage` | `0x3220` | 母线电压过低。 |
| `kMotorOverload` | `0x3230` | 电机过载。 |
| `kPhaseLoss` | `0x3331` | 电机动力线缺相。 |
| `kOverTemperature` | `0x4310` | 关节温度过高。 |
| `kUnderTemperature` | `0x4320` | 关节温度过低。 |
| `kParameterStorage` | `0x5520` | 硬件参数存储异常。 |
| `kBrake` | `0x7110` | 抱闸异常。 |
| `kMotorStall` | `0x7121` | 电机堵转。 |
| `kEncoder1` | `0x7303` | 编码器 1 异常。 |
| `kEncoder2` | `0x7304` | 编码器 2 异常。 |
| `kEncoder1Battery` | `0x7385` | 编码器 1 电池电压低。 |
| `kEncoder2Battery` | `0x7386` | 编码器 2 电池电压低。 |
| `kCommunication` | `0x8100` | 通信异常。 |
| `kOverSpeed` | `0x8400` | 关节速度超过限制。 |
| `kFollowingError` | `0x8611` | 位置跟随误差过大。 |
| `kCurrentSensor` | `0xFF00` | 电流传感器异常。 |
| `kEncoderZLoss` | `0xFF01` | 编码器 Z 信号丢失。 |
| `kPeakOverload` | `0xFF02` | 关节峰值电流过载。 |
| `kHardwareShortCircuit` | `0xFF03` | 硬件短路保护。 |
| `kEncoderHall` | `0xFF04` | 编码器 Hall 信号异常。 |
| `kSyncPeriod` | `0xFF05` | 同步周期误差过大。 |
| `kElectricalAngleIdentification` | `0xFF06` | 电角度辨识失败。 |
| `kServoTimeout` | `0xFF07` | 伺服程序运行超时。 |
| `kFirmware` | `0xFF08` | 固件与硬件不匹配。 |
| `kSyncCommand` | `0xFF09` | 同步指令中断或异常。 |

### 5.5 WarningCode

警告通常不立即触发停机，但应记录并根据状态降载或停机检查。

| 枚举值 | 警告码 | 含义 |
|---|---:|---|
| `kNone` | `0x0000` | 无警告。 |
| `kPcbHighTemperature` | `0x2101` | PCB 温度偏高。 |
| `kMotorHighTemperature` | `0x2102` | 电机温度偏高。 |
| `kGearboxHighTemperature` | `0x2103` | 减速器温度偏高。 |
| `kPhaseOverload` | `0x2201` | 相电流负载偏高。 |
| `kHighSpeed` | `0x2301` | 速度接近或超过警告阈值。 |
| `kPositionLimit` | `0x2401` | 位置超过限制值。 |
| `kFlashEraseCount` | `0x2601` | Flash 擦除次数过高。 |
| `kHighVoltage` | `0x2701` | 供电电压偏高。 |
| `kLowVoltage` | `0x2702` | 供电电压偏低。 |

### 5.6 系统状态机

| 数据类型 | 数值 | 含义 |
|---|---:|---|
| `SafetyState` | `0` | Normal：安全状态正常。 |
| `SafetyState` | `1` | Estop：急停已触发。 |
| `SafetyState` | `2` | Fault：安全系统处于故障。 |
| `SafetyState` | `3` | Recovery：安全系统正在恢复。 |
| `RobotState` / `ChassisSystemState` | `0` | Init：系统初始化中。 |
| `RobotState` / `ChassisSystemState` | `1` | PowerOff：系统已下电。 |
| `RobotState` / `ChassisSystemState` | `2` | PowerOn：系统已上电。 |
| `RobotState` / `ChassisSystemState` | `3` | Running：系统正在运行。 |

### 5.7 基础结构和数组顺序

| 类型/字段 | 单位或取值 | 含义 |
|---|---|---|
| `ChassisBaseVelocity::linear_x` | m/s | 底盘 x 方向线速度。 |
| `ChassisBaseVelocity::linear_y` | m/s | 底盘 y 方向线速度。 |
| `ChassisBaseVelocity::angular_z` | rad/s | 底盘绕 z 轴角速度。 |
| `ChassisBasePose::x` / `y` | m | 底盘二维位置。 |
| `ChassisBasePose::yaw` | rad | 底盘偏航角。 |
| `ChassisBasePose::valid` | `true` / `false` | 位姿是否有效；为 `false` 时不要使用 x/y/yaw。 |
| `Pose::data` | `[x,y,z,roll,pitch,yaw]` | 前三项 m，后三项 rad。 |
| `TwistData::data` | `[vx,vy,vz,wx,wy,wz]` | 前三项 m/s，后三项 rad/s。 |
| `WrenchData::data` | `[fx,fy,fz,tx,ty,tz]` | 前三项 N，后三项 N·m。 |
| `BoolArray::data` | `bool[]` | 含义由话题决定，例如限位标志或数字输入。 |
| 机器人关节数组 | `double[]` / 枚举数组 | 按机器人、臂组、关节的系统配置顺序。 |
| 底盘伺服/故障数组 | 枚举数组 | 轮关节在前，转向关节在后。 |
| 末端数组 | 二维数组 | 按 `GetEndEffectorNames()` 顺序。 |

### 5.8 电池分项数据

[电池分项查询](#421-电池分项查询)读取各舱的最新缓存，数据可能来自不同采样时刻。返回 `-113002` 表示底盘服务不可用。

| 数据项 | 含义 |
|---|---|
| 舱位顺序 | ID 0 对应舱 1，ID 1 对应舱 2。数组下标按配置顺序排列。 |
| 电池在位 | `HasBattery` 表示该舱近期是否收到有效报文。电量为零时仍可能有电池在位。 |
| 数据超时 | `jdbmscan` 超过 8 秒未收到某舱有效报文时，该舱数值清零，在位状态为 `false`，充电状态为 `kNotConnected`。数组长度和顺序不变。 |
| 剩余电量 | `GetBatterySoc` 返回 BMS 上报的相对 SOC，单位 %。 |
| 充电状态 | 取值见 [ChargingState](#531-chargingstate)。`kConnected` 仅表示已连接，`kFullyCharged` 表示整组充满，适用于当前参与充电的舱位。 |
| 充电条件 | 至少一舱有电池，且所有在位电池均已连接充电器。 |

## 6. 实时话题参考

以下名称是传给 `RegisterSubscriber()`、`Parser::Value()`、
`RegisterPublisher()` 和 `Publisher::Mutable()` 的 SDK 话题名。SDK 会在内部映射为
DDS 实时话题，用户不需要手动添加 `rt/` 前缀。

### 6.1 消息数据结构

消息类型由 `modi_system_msgs` 生成，使用时包含 `modi_type_def.h`。

| 消息类型 | 关键字段 | 数据结构与单位 |
|---|---|---|
| `JointPositions` | `joint_positions()` | `double[]`，关节位置，rad。 |
| `JointVelocities` | `joint_velocities()` | `double[]`，关节速度，rad/s。 |
| `JointAccelerations` | `joint_accelerations()` | `double[]`，关节加速度，rad/s²。 |
| `JointTorques` | `joint_torques()` | `double[]`，关节力矩，N·m。 |
| `JointCurrents` | `joint_currents()` | `double[]`，关节实际转矩电流，A。 |
| `JointVoltages` | `joint_voltages()` | `double[]`，关节母线电压，V。 |
| `JointTemperatures` | `joint_temperatures()` | `double[]`，关节电机温度，℃。 |
| `ServoStateArray` | `values()` | `uint32[]`，数值对应 `modi_sdk::ServoState`。 |
| `JointEmcyCodeArray` | `values()` | `uint32[]`，数值对应 `modi_sdk::FaultCode`。 |
| `BoolArray` | `data()` | `bool[]`，布尔状态数组。 |
| `Pose` | `data()` | `[x,y,z,roll,pitch,yaw]`，m/rad。 |
| `PoseArray` | `poses()` | `Pose[]`，按机器人或末端配置顺序排列。 |
| `TwistData` | `data()` | `[vx,vy,vz,wx,wy,wz]`；速度话题为 m/s、rad/s，加速度话题为 m/s²、rad/s²。 |
| `TwistArray` | `twists()` | `TwistData[]`，按末端配置顺序排列，单位由对应速度/加速度话题决定。 |
| `WrenchData` | `data()` | `[fx,fy,fz,tx,ty,tz]`，N/N·m。 |
| `WrenchArray` | `wrenches()` | `WrenchData[]`，按末端配置顺序排列。 |
| `PlannerStatus` | `status()` | `int32`：Idle=0、Planning=1、Finished=2、Error=-1。 |
| `SafetyState` | `state()` | `int32`：Normal=0、Estop=1、Fault=2、Recovery=3。 |
| `RobotState` | `state()` | `int32`：Init=0、PowerOff=1、PowerOn=2、Running=3。 |
| `DoubleArray` | `data()` | `double[]`，单位由话题决定：角度 rad、力 N、速度 rad/s、电流 A、温度 ℃。 |
| `ServoJointCommand` | `target_joints()`、`period()`、`target_velocity()`、`target_acceleration()` | 关节位置 rad、周期 s、速度 rad/s、加速度 rad/s²。 |
| `ServoLineCommand` | `target_poses()`、`period()` | 世界系 TCP 目标位姿和伺服周期（s），用于位置伺服或笛卡尔阻抗。 |
| `BaseVelocity` | `linear_x()`、`linear_y()`、`angular_z()` | 底盘速度，m/s、rad/s。 |
| `BasePose` | `x()`、`y()`、`yaw()`、`valid()` | 底盘二维位姿，m/rad；`valid` 表示数据有效。 |
| `ChassisErrorCode` | `error_code()` | `int32`，底盘控制器错误码。 |
| `ChassisSystemState` | `state()` | `int32`：Init=0、PowerOff=1、PowerOn=2、Running=3。 |
| `BatteryCurrents` | `battery_currents()` | 电流数组，A，顺序为 `battery.id`。 |
| `BatteryVoltages` | `battery_voltages()` | 电压数组，V，顺序为 `battery.id`。 |
| `BatterySoc` | `battery_soc()` | 相对 SOC数组，%，顺序为 `battery.id`。 |
| `BatteryTemperatures` | `battery_temperatures()` | 温度数组，℃，顺序为 `battery.id`。 |
| `BatteryPresence` | `battery_present()` | 该舱是否有电池，bool 数组，顺序为 `battery.id`。 |
| `BatteryChargingStates` | `battery_charging_states()` | 字符串数组，取值 `kNotConnected`/`kConnected`/`kCharging`/`kFullyCharged`，顺序为 `battery.id`。 |
| `BatteryErrorBits` | `battery_error_bits()` | 错误位图数组，uint32，顺序为 `battery.id`。 |
| `BatteryWarningBits` | `battery_warning_bits()` | 警告位图数组，uint32，顺序为 `battery.id`。 |
| `UltrasonicRadarState` | `distance_1()` ... `distance_8()` | 地址 1 到 8 的最新距离，单位 m，无有效距离为 -1.0。 |

### 6.2 机器人实时订阅话题

这些话题可传给 `RobotClient::RegisterSubscriber()`。

| SDK 话题名 | 消息类型 | 数据内容 | 典型用途 |
|---|---|---|---|
| `/Robot/State/JointPositions` | `JointPositions` | `joint_positions: double[]`，rad | 实时关节位置反馈、轨迹监控。 |
| `/Robot/State/JointVelocities` | `JointVelocities` | `joint_velocities: double[]`，rad/s | 速度反馈和运动状态判断。 |
| `/Robot/State/JointAccelerations` | `JointAccelerations` | `joint_accelerations: double[]`，rad/s² | 加速度监控与算法输入。 |
| `/Robot/State/JointTorques` | `JointTorques` | `joint_torques: double[]`，N·m | 力矩监控、碰撞或负载分析。 |
| `/Robot/State/JointCurrents` | `JointCurrents` | `joint_currents: double[]`，A | 驱动电流监控。 |
| `/Robot/State/JointVoltages` | `JointVoltages` | `joint_voltages: double[]`，V | 驱动电压监控。 |
| `/Robot/State/JointTemperatures` | `JointTemperatures` | `joint_temperatures: double[]`，℃ | 关节温度和过热监控。 |
| `/Robot/State/ServoState` | `ServoStateArray` | `values: uint32[]` | 判断关节是否就绪、运行或故障。 |
| `/Robot/State/JointEmcyCode` | `JointEmcyCodeArray` | `values: uint32[]` | 获取关节实时 EMCY 故障事件。 |
| `/Robot/State/JointLimitFlags` | `BoolArray` | `data: bool[]` | 监控关节限位状态。 |
| `/Robot/Io/BoardDi` | `BoolArray` | `data: bool[]` | 读取控制柜数字输入。 |
| `/Robot/Io/ToolDi` | `BoolArray` | `data: bool[]` | 读取工具端数字输入。 |
| `/Robot/State/EndEffectorPoses` | `PoseArray` | `poses: Pose[]` | 各 TCP 在世界系的 xyzRPY（m、rad）。 |
| `/Robot/State/EndEffectorTwists` | `TwistArray` | `twists: TwistData[]` | 各 TCP 在世界系的线速度和角速度（m/s、rad/s）。 |
| `/Robot/State/EndEffectorAccels` | `TwistArray` | `twists: TwistData[]`，m/s²、rad/s² | 各 TCP 在世界系的线加速度和角加速度（m/s²、rad/s²）。 |
| `/Robot/State/EndEffectorWrenches` | `WrenchArray` | `wrenches: WrenchData[]` | 获取各末端六维力反馈。 |
| `/Robot/State/ComPose` | `PoseArray` | `poses: Pose[]` | 获取各机型质心位姿。 |
| `/Robot/State/FbasePose` | `PoseArray` | `poses: Pose[]` | 获取各机型浮动基位姿。 |
| `/Robot/Force/GoalWrenches` | `WrenchArray` | `wrenches: WrenchData[]` | 监控力控目标六维力。 |
| `/Robot/Force/RefPointWrenches` | `WrenchArray` | `wrenches: WrenchData[]` | 监控力控参考点六维力。 |
| `/Robot/Motion/PlannerStatus` | `PlannerStatus` | `status: int32` | 判断规划器空闲、运行、完成或错误。 |
| `/Robot/Manager/SafetyState` | `SafetyState` | `state: int32` | 监控 Normal、急停、故障和恢复状态。 |
| `/Robot/Eef/ToolGripperState` | `ToolGripperStateArray` | 各臂名称、开度、温度、故障位图、运行状态和读取错误码 | 按臂名检查 `error_codes`，读取成功后确认夹爪动作和故障状态。 |
| `/Robot/Manager/RobotState` | `RobotState` | `state: int32` | 监控机器人上下电和运行状态。 |

关节数组按系统配置中的机器人、臂组、关节顺序排列；末端数组按
`ModelApi::GetEndEffectorNames()` 的顺序排列。

### 6.3 机器人实时发布话题

这些话题可传给 `RobotClient::RegisterPublisher()`，并在回调中通过
`Publisher::Mutable<MsgT>()` 填充本周期样本。

| SDK 话题名 | 消息类型 | 数据内容 | 典型用途 |
|---|---|---|---|
| `/Robot/Model/SetFbasePose` | `PoseArray` | `poses: Pose[]` | 周期更新各机型浮动基位姿。 |
| `/Robot/Motion/ServoJoint` | `ServoJointCommand` | 目标关节、周期、可选速度/加速度 | 实时关节伺服控制。 |
| `/Robot/Eef/ToolGripperCommand` | `ToolGripperCommandArray` | 物理臂名、模式、开度、速度、力度、连续夹取标志 | 按 20 Hz 发送当前目标，停止优先。参数范围与超时见[夹爪控制话题](#夹爪控制话题)。 |
| `/Robot/Motion/ServoLine` | `ServoLineCommand` | 世界系 TCP 位姿数组、周期 | 按世界系 TCP 位姿执行位置伺服或更新阻抗参考。切换模式前停止原发布端，切换成功后再发送新目标。 |

`ServoJointCommand::target_joints` 的长度必须与驱动关节自由度一致；
`ServoLineCommand::target_poses` 的外层顺序必须与末端配置一致。`period` 单位为秒，
应与调用方实际发送周期匹配。

`ServoLine` 话题仅发送当前周期通过 `Publisher::Mutable` 写入的有效目标。
持续跟随时每个发送周期都要填写完整指令，例如 200 Hz 对应 `period=0.005`。
跳过填写、目标数组为空或周期无效时暂停发送。没有匹配订阅者或刚匹配后的
5 ms 内会丢弃该周期目标，后续不会补发。依赖旧版本自动重发的调用方需要改为逐周期写入。
本地写入成功不代表服务端已经执行，请观察规划器状态和实测位姿。

结束笛卡尔阻抗时，先停止发布，再调用 `FcDisable()`。服务端停止接收
阻抗参考，待关节停稳后按实测位置恢复 CSP，确认各臂驱动模式后返回。
指令流中断时，控制器保持最后的阻抗参考。再次跟踪需要显式退出并重新启用。

#### 夹爪控制话题

`/Robot/Eef/ToolGripperCommand` 按 `arm_name` 匹配夹爪，每帧每臂最多一条指令，`stop` 优先。

| `mode` | 有效字段 | 说明 |
|---|---|---|
| `position` | `opening` 为 1～100%，可同时指定 `speed` 和 `force` | 设置目标开度。速度和力度均为 0 时沿用当前设置。 |
| `parameters` | `speed` 为 1～100%，`force` 为原始值 100～1000 | 成对设置速度和力度，不触发开合。 |
| `force` | `speed` 为 1～100%，`force` 为 50～1000 gf，`continuous` 默认为 `false` | 夹取一次，`continuous` 为 `true` 时持续夹取。 |
| `release` | `speed` 为 1～100% | 张开至最大开口。 |
| `stop` | 无需数值参数 | 停止夹爪并取消待发目标。 |

每个夹爪同时只使用一个控制来源。建议以 20 Hz 发送当前目标，结束时发送 `stop`。
有效动作指令中断 150 ms、失去运动许可或运动代次改变时，控制器请求停止已接管的夹爪。
通过 `/Robot/Eef/ToolGripperState` 确认执行结果。

### 6.4 底盘实时订阅话题

当前 SDK 没有注册底盘实时发布话题，仅提供以下实时订阅话题。

| SDK 话题名 | 消息类型 | 数据内容 | 典型用途 |
|---|---|---|---|
| `/Chassis/State/JointPositions` | `JointPositions` | `joint_positions: double[]`，rad | 获取转向关节位置等底盘关节位置。 |
| `/Chassis/State/WheelPositions` | `JointPositions` | `joint_positions: double[]`，rad | 轮毂角度反馈，按轮关节顺序，不做单圈归一化；不支持时为空。 |
| `/Chassis/State/JointVelocities` | `JointVelocities` | `joint_velocities: double[]`，rad/s | 获取轮关节速度等底盘关节速度。 |
| `/Chassis/State/BaseVelocity` | `BaseVelocity` | `linear_x/y`、`angular_z` | 底盘里程计速度和运动监控。 |
| `/Chassis/State/BasePose` | `BasePose` | `x`、`y`、`yaw`、`valid` | 底盘定位位姿；使用前检查 `valid`。 |
| `/Chassis/State/BatteryCurrents` | `BatteryCurrents` | `battery_currents` 数组，A | 接收最新电流缓存。 |
| `/Chassis/State/BatteryVoltages` | `BatteryVoltages` | `battery_voltages` 数组，V | 接收最新电压缓存。 |
| `/Chassis/State/BatterySoc` | `BatterySoc` | `battery_soc` 数组，% | 接收最新相对 SOC缓存。 |
| `/Chassis/State/BatteryTemperatures` | `BatteryTemperatures` | `battery_temperatures` 数组，℃ | 接收最新温度缓存。 |
| `/Chassis/State/BatteryPresence` | `BatteryPresence` | `battery_present` 数组，bool | 该舱是否装有电池。 |
| `/Chassis/State/BatteryChargingStates` | `BatteryChargingStates` | `battery_charging_states` 字符串数组 | `kNotConnected`/`kConnected`/`kCharging`/`kFullyCharged`；无电池时为 `kNotConnected`。 |
| `/Chassis/State/BatteryErrorBits` | `BatteryErrorBits` | `battery_error_bits` 数组，uint32 | 接收最新错误位图缓存。 |
| `/Chassis/State/BatteryWarningBits` | `BatteryWarningBits` | `battery_warning_bits` 数组，uint32 | 接收最新警告位图缓存。 |
| `/Chassis/State/UltrasonicRadar` | `UltrasonicRadarState` | 地址 1 到 8 的最新距离，单位 m | 接收当前八路距离。 |
| `/Chassis/State/DirectionalSafetyStatus` | `DirectionalSafetyStatus` | `status: int32[4]` | 超声波与激光雷达融合安全状态，前、右、后、左。 |
| `/Chassis/State/ErrorCode` | `ChassisErrorCode` | `error_code: int32` | 监控底盘系统错误码。 |
| `/Chassis/State/ServoState` | `ServoStateArray` | `values: uint32[]` | 监控轮关节和转向关节伺服状态。 |
| `/Chassis/State/JointEmcyCode` | `JointEmcyCodeArray` | `values: uint32[]` | 获取底盘关节 EMCY 故障事件。 |
| `/Chassis/Manager/SafetyState` | `SafetyState` | `state: int32` | 监控底盘安全状态机。 |
| `/Chassis/Manager/ChassisState` | `ChassisSystemState` | `state: int32` | 监控底盘初始化、上下电和运行状态。 |

电池各分项话题与对应查询接口读取同一缓存，固定以 1000 ms 周期发布，
Best Effort、历史深度 1；无电池配置时不注册或发布电池话题。
单块电池超过 8 秒未收到有效 CAN 报文时，该块各分项话题发布零值。

### 6.5 使用注意事项

- 话题注册必须在 `RobotClient::Start()` 前完成。
- SDK 话题名必须以单个 `/` 开头，并严格匹配表格中的大小写。
- `Parser::Value<MsgT>()` 和 `Publisher::Mutable<MsgT>()` 的类型必须与表格一致。
- 回调运行在 SDK 实时线程，应避免终端/文件 I/O、服务调用、长时间持锁和不可控分配。
- 回调与主线程共享数据时，应使用互斥量、无锁队列或其他线程安全机制。
- `GetJointEmcyCode()` 对应的 EMCY 是事件数据；读取后会被消费，不应当作持续状态使用。
- 电池数组按服务端 `battery.id` 排列；单块电池超过 8 秒未收到有效 CAN 报文时，
  该块各分项返回零值，表示电池仓断联或未插入。

### 6.6 四方向融合安全状态

`GetDirectionalSafetyStatus` 和 `/Chassis/State/DirectionalSafetyStatus` 均按前、右、后、左的顺序返回四个方向的融合安全等级。
查询失败时保留输出原值。角落的障碍物可能同时影响相邻两个方向。超声波测距接口仅返回原始距离。

| `SafetyStatus` | 数值 | 含义 |
|---|---|---|
| `kSafe` | `0` | 安全。 |
| `kWarning` | `1` | 警告。 |
| `kDanger` | `2` | 危险。 |
| `kUnknown` | `3` | 状态未知，不能视为安全。 |



## 7. CameraApi

通过 `RobotClient::Camera()` 获取 `CameraApi`，头文件为 `modi_sdk/camera/camera_api.hpp`，数据类型定义在 `modi_sdk/type_def.hpp`。
客户端使用与 `modi_camera_system` 相同的 DDS 域号，`target_robot_id` 填写服务端公共配置的 `system.chassis_id`；空 ID 使用无前缀。
SDK 依赖 `modi_camera_msgs` 和 DDS，厂商 SDK 仅由服务端 HAL 使用。原生 ROS 2 路径见 [ROS 2 相机接口](MODI%20SDK%20ROS%202%20接口文档.md#7-相机接口)。

### 7.1 相机方法

共有 14 个方法，返回 `0` 表示成功，失败返回负错误码；查询失败时不修改调用方原有输出。调用方必须先检查错误码，再读取输出。

| 接口 | 说明 |
|---|---|
| `GetCameraNames(names)` | 所有配置名，包含离线设备；Python 返回 `(rc, names)` |
| `GetCameraInfo(name, info)` | 型号、序列号、固件、挂载坐标系、支持流和启用流 |
| `GetCameraState(name, state)` | 在线、运行、录制、帧率、帧数和设备错误 |
| `GetColorImage(name, image)` | 按需订阅 Color，保留格式和行跨度 |
| `GetDepthImage(name, image)` | 按需订阅 Depth，原始深度值乘 `depth_unit_m` 得米 |
| `GetFrameSet(name, frames)` | 按 `group_id` 配对彩色和深度，不做空间对齐 |
| `GetIntrinsics(name, stream, intrinsics)` | 视频流名为 Color 或 Depth；需先启动对应流 |
| `GetExtrinsics(name, from, to, extrinsics)` | 源流到目标流的变换，旋转按行排列，平移单位米；需先启动对应流 |
| `SetCameraResolution(name, width, height)` | 单独设置宽高；同时为 `0` 由 SDK 选择尺寸，或同时为正数 |
| `SetCameraFrameRate(name, fps)` | 单独设置帧率，`fps >= 0`，`0` 由 SDK 选择帧率 |
| `StartCamera(name)` | 显式开始指定相机采集，对所有订阅者生效，返回整数错误码 |
| `StopCamera(name)` | 停止指定相机采集和录制，其他设备不受影响，返回整数错误码 |
| `StartRecording(name, path)` | 显式开始服务端录制，`path` 为新的 `.bag` 文件名，不能包含目录或路径分隔符 |
| `StopRecording(name)` | 结束服务端录制，保持相机采集，返回整数错误码 |

两个设置接口均须先停止采集，下次 `StartCamera` 时生效；接口不自动停止或重启设备。每次调用只更新对应参数，失败时保留原配置。宽高作为一对设置，须同时为 `0` 或同时为正数；帧率独立设置，不能为负数，分辨率与帧率互不覆盖。具体档位是否被硬件支持由下次启动时的厂商 SDK 检查。参数设置和启动成功后，SDK 清除此设备的订阅缓存，下次读取重新确认启用流。

### 7.2 相机结果类型

| 类型 | 主要字段与约定 |
| --- | --- |
| `CameraInfo` | `model`、`serial_number`、`firmware`、`link_name`、`streams`、`enabled_streams` |
| `CameraState` | `online`、`running`、`recording`、`fps`、`frames`、`device_error_code` |
| `CameraStamp` | `group_id`、传感器原始 `frame_number`、毫秒 `timestamp_ms`、`time_domain` |
| `CameraImage` | `stamp`、`width`、`height`、`stride`、`format`、`depth_unit_m`、`data`；缓冲字节数为 `height × stride` |
| `CameraFrameSet` | `color`、`depth`，具有相同的 `group_id` |
| `CameraIntrinsics` | `width`、`height`、`fx`、`fy`、`cx`、`cy`、`distortion`、`coefficients` |
| `CameraExtrinsics` | `rotation` 为按行排列的 3×3 矩阵，`translation_m` 为三轴米制平移 |

图像结合 `format` 和 `stride` 解释，缓冲由结果独立持有。帧组配对不做空间对齐，也不保证不同相机同步。

### 7.3 等待与生命周期

服务调用最多等待 5 秒。彩色和深度图像通过独立 DDS 话题按需订阅，等候样本预算为 2 秒；数据读取时首次及之后每秒至多一次的自动元数据确认可能额外查询服务，再等待最多 5 秒，不能将整个读取调用视为固定 2 秒超时。客户端按最新样本读取，重复调用可能跳帧。同一 `CameraApi` 实例调用串行，请避免在实时控制回调中等待图像。单独读取两路图像不保证同组。

设备状态说明：`online` 表示正在输出新鲜完整图像组，停止或完整帧超时为 `false`；`running` 表示采集管线已启动。`device_error_code` 使用公共错误码目录的 `CameraHalError`，0 表示设备无异常；查询接口返回 0 不代表设备正在输出，必须检查查询结果的设备状态。异常文本通过错误码目录解析，不随状态重复传输。

`RobotClient::Start()` / Python `client.start()` 和 `Stop()` / `client.stop()` 只管理本地通信生命周期，不自动调用 `StartCamera` 或 `StopCamera`。图像查询不自动开始采集；录制只由显式录制接口控制。

停止或销毁 RobotClient 会释放本实例的相机订阅和独立服务通道。外部保留的 CameraApi 句柄随后返回 `SdkError::kServiceUnavailable`，包括从未调用 Start 的客户端。该操作不向服务端发送 StopCamera，其他客户端仍可使用相机。

支持同一底盘下按 `name` 区分多台相机，不同底盘按 `target_robot_id` 对应的 `system.chassis_id` 隔离。SDK 不绑定 D435i，未启用或不支持的流返回 `SdkError::kUnsupportedOperation`。图像缓冲由返回值独立持有。


相机服务通道和数据订阅复用 `RobotClient` 的 `modi_logger::LoggerPtr`。`Config.log_file_path` 在进程首次初始化公共日志器时生效，空值沿用 `log/modi.log`；SDK 会记录远端服务返回的错误原文，诊断日志不包含图像。
