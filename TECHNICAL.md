# LENS110 RL Controller — 技术文档
```bash
使用前先手动关闭inferzero服务：
sudo systemctl stop infer_zero
```
> 版本 V2.1 | 2026-07-16 | ROS2 Humble (Ubuntu 22.04)

---

## 目录

1. [工程概述](#1-工程概述)
2. [目录结构](#2-目录结构)
3. [模块说明](#3-模块说明)
4. [坐标系与转换](#4-坐标系与转换)
5. [控制架构](#5-控制架构)
6. [数据流](#6-数据流)
7. [安全保护](#7-安全保护)
8. [编译与运行](#8-编译与运行)
9. [参数速查表](#9-参数速查表)
10. [依赖清单](#10-依赖清单)

---

## 1. 工程概述

`lens110_rl_controller` 是 LENS110 人形机器人强化学习控制器的 ROS2 Humble 工程包。本项目将 YIS320 IMU 驱动、EtherCAT 电机控制和 ONNX 策略推理集成为一个完整 pipeline，支持从站立到策略行走的渐进式部署。

**节点一览：**

| 阶段 | 节点 | 功能 |
|---|---|---|
| 1 | `yis320_imu_node` | 发布 `/imu` (`sensor_msgs/msg/Imu`) |
| 2 | `imu_debug_node` | 调试 IMU 数据（gyro + roll/pitch/yaw） |
| 3 | `test_stand_node` | PD 站立测试（stand_kp/stand_kd） |
| 4 | `keyboard_rl_cmd_node` | 键盘速度命令节点，发布 `/rl_cmd` (`geometry_msgs/Twist`) |
| 5 | `onnx_dryrun_node` | 固定命令策略节点：warmup (stand PD) → policy (walk PD + ONNX) |
| 6 | `onnx_keyboard_node` | 键盘控制策略节点：通过 `/rl_cmd` 实时控制行走速度和方向 |

**关键特性：**
- 两阶段控制：warmup 使用高刚度 stand PD，policy 使用低刚度 walk PD + ONNX action
- `policy_alpha` 机制：按比例混合 ONNX action，支持从 0.3 → 1.0 渐进加大策略影响
- `dyaw_bias` 直行偏航补偿：`policy_cmd.dyaw = user_cmd.dyaw + dyaw_bias`（默认 -0.008），解决机器人直行一侧偏航问题
- 双层安全保护：IMU 超时退出 + roll/pitch 过大 disable + NaN/Inf 检测
- 坐标系分离：policy 坐标（仿真训练）↔ real 坐标（真机电机），通过 `joint_direction` 转换
- 独立 IMU spin 线程，确保 ROS 回调不受电机控制循环阻塞

**未实现：**
- ONNX 模型不包含 `torso_yaw_joint`（始终目标 0）
- ONNX 模型和 `onnx_dryrun_node` 不控制手臂关节；新版 `onnx_keyboard_node` 通过 `/arm_cmd` 控制 8 个手臂关节
- `onnx_dryrun_node` 的命令参数为编译期 `constexpr`，需重新编译才能修改
- `onnx_keyboard_node` 通过 `/rl_cmd` 话题实时接收速度命令，由 `keyboard_rl_cmd_node` 发布
- `onnx_keyboard_node` 新增 21 关节控制路径：12 个腿部策略关节 + 8 个手臂关节 + `torso_yaw_joint`
- 新增 `/arm_cmd` (`sensor_msgs/msg/JointState`) 手臂目标输入和 `tools/arm_pd_panel/` 独立手臂控制面板
- 新增 `/joint_states` 发布路径，按 URDF/RViz 可视化名称输出 21 关节反馈

---

## 2. 目录结构

```
lens110_rl_controller/                     ← workspace 根目录
├── TECHNICAL.md                           ← 本技术文档
├── CMakeLists.txt                         ← 构建配置
├── package.xml                            ← ROS2 包清单
├── config/
│   └── robot_humanoid_lens110_config.yaml ← 主配置文件（关节、姿态、增益、缩放参数）
├── launch/
│   ├── imu_yis320.launch.py               ← 正式 IMU launch
│   └── imu_yis320_launch_reference.py     ← 旧版参考（not compiled）
├── models/
│   └── L110_policy_0101.onnx              ← ONNX 策略模型 (input [1,720] → output [1,12])
├── install/                               ← colcon 安装输出（含 setup.bash）
├── include/lens110_rl_controller/
│   ├── imu/
│   │   └── imu_subscriber.hpp             ← IMU 订阅封装
│   ├── motor/
│   │   └── lens110_motor_interface.hpp    ← 电机接口封装
│   ├── controller/
│   │   └── stand_controller.hpp           ← 站立控制器状态机
│   └── policy/
│       ├── onnx_policy.hpp                ← ONNX 策略包装
│       └── obs_builder.hpp                ← 观测构造器
├── src/
│   ├── imu/
│   │   ├── yis320_imu_node.cpp            ← YIS320 IMU 正式节点 **
│   │   ├── yis320_node_reference.cpp      ← 旧版参考 (not compiled)
│   │   └── imu_subscriber.cpp             ← IMU 订阅实现 **
│   ├── motor/
│   │   └── lens110_motor_interface.cpp    ← 电机接口实现 **
│   ├── controller/
│   │   └── stand_controller.cpp           ← 站立控制器实现 **
│   ├── policy/
│   │   ├── onnx_policy.cpp                ← ONNX 策略实现 **
│   │   └── obs_builder.cpp                ← 观测构造器实现 **
│   └── nodes/
│       ├── imu_debug_node.cpp             ← IMU 调试节点 **
│       ├── test_stand_node.cpp            ← PD 站立测试节点 **
│       ├── keyboard_rl_cmd_node.cpp       ← 键盘速度命令节点 **
│       ├── onnx_dryrun_node.cpp           ← 固定命令策略节点 **
│       └── onnx_keyboard_node.cpp         ← 键盘控制策略节点 **
├── third_party/
│   ├── yis320/                            ← YIS320 IMU 底层库
│   │   ├── include/robot_sensors/         ← 协议解析头文件
│   │   └── src/                           ← 协议解析/串口通信源文件
│   ├── actuator_controller/               ← 电机控制器
│   │   ├── actuator_controller.h          ← API 头文件
│   │   ├── motor_mode_enum.h              ← 控制模式枚举
│   │   ├── libactuator_controller.a       ← 预编译静态库
│   │   └── libsoem.a                      ← EtherCAT SOEM 静态库
│   └── config/
│       ├── actuator_params_config.json     ← 电机参数限制
│       └── actuator_config.json           ← 电机 CAN ID / EtherCAT 映射
└── tools/
    ├── reference_test_ramp_to_default.cpp  ← 旧版站立测试参考 (not compiled)
    ├── sim2sim_reference.py               ← 仿真参考 (not compiled)
    ├── web_panel/                         ← Web 远程控制面板 (Flask)
    └── arm_pd_panel/                      ← 独立手臂控制面板，发布 /arm_cmd
```

带 `**` 的文件被 CMake 编译为可执行文件或库。

---

## 3. 模块说明

### 3.1 IMU 模块

#### `yis320_imu_node.cpp` — YIS320 IMU 驱动节点

- **节点名**: `yis320_imu_node`
- **发布话题**: `/imu` (`sensor_msgs/msg/Imu`)
- **串口参数**: `serial_port` (默认 `/dev/ttyACM0`), `topic_name`, `frame_id`
- **实现**: 后台线程通过 `CommunicationProxy` 读取 67 字节协议帧，调用 `analysis_data()` 解析，发布四元数 (orientation)、角速度 (rad/s)、线加速度 (m/s²)
- **QoS**: 默认 (`KeepLast(10)`, RELIABLE)

#### `imu_subscriber.cpp` — IMU 订阅封装

- **类**: `lens110_rl_controller::ImuSubscriber`
- **订阅 QoS**: `KeepLast(10)`, **RELIABLE**, `VOLATILE`（匹配 yis320_imu_node）
- **接口**:
  - `hasData()` — 是否已收到数据
  - `getGyro(gx, gy, gz)` — 角速度 [rad/s]
  - `getAccel(ax, ay, az)` — 线加速度 [m/s²]
  - `getQuaternion(qx, qy, qz, qw)` — 四元数
  - `getEuler(roll, pitch, yaw)` — 欧拉角 [rad]
  - `getLatestImu()` — 完整 `sensor_msgs::msg::Imu` 消息
- **线程安全**: 所有 getter 使用 `std::mutex` 保护

#### `imu_debug_node.cpp` — IMU 调试节点

- **功能**: 订阅 `/imu`，每 0.2s 打印 `gyro_x gyro_y gyro_z roll pitch yaw` [rad]
- **用途**: 验证 IMU 数据正常

---

### 3.2 电机模块

#### `lens110_motor_interface.cpp` — 电机接口封装

- **类**: `lens110_rl_controller::Lens110MotorInterface`
- **包装**: `ActuatorController` (third_party)
- **接口**:
  - `loadActuatorParamsConfig(json_path)` — 加载电机参数限制
  - `initCanIdAndEthercatRelation(ifname, config_json, hz)` — EtherCAT 初始化
  - `disableMotor(joints)` / `enableMotor(joints)`
  - `setMotorMode(joints, modes)` — 设置控制模式 (`MODE_MIT`)
  - `getCurrentPosition(joints)` → rad
  - `setTargetMit(joints, pos, vel, tau, kp, kd)` — MIT 模式控制

#### `stand_controller.cpp` — 站立控制器

- **类**: `lens110_rl_controller::StandController`
- **状态机**: `HOLD_CURRENT` (1s) → `RAMP` (8s) → `HOLD_DEFAULT` (20s) → `FINISHED`
- **控制频率**: 100 Hz
- **关节集合**:
  - `policyJointNames()`：12 个腿部策略关节，供 ONNX observation/action 使用
  - `controlledJointNames13()`：旧版 12 腿 + torso_yaw
  - `armJointNames()`：8 个手臂关节
  - `controlledJointNames21()`：12 腿 + 8 手臂 + torso_yaw，供新版 `onnx_keyboard_node` 下发电机命令
- **ramp 算法**: `target[i] = (1-α)*start_q[i] + α*default_real_q[i]`
- **静态常量**:
  - 13 个关节名称 (`leg_joints` + `torso_yaw_joint`)
  - 默认站姿 (`default_policy_q`): 踝关节 0.26 rad
  - 默认行走姿态 (`walk_default_policy_q`): 踝关节 0.29 rad
  - 方向映射 (`joint_direction`): policy → real 坐标转换
  - 站姿增益 (`stand_kp/kd`): 髋/膝 400-500, 踝 100
  - 行走增益参考值: 髋/膝 40, 踝 5
  - 手臂默认 raw 姿态: 左臂 `[0.4, 0.2, 0.0, 0.8]`，右臂 `[-0.4, -0.2, 0.0, 0.8]`
  - 21 关节 PD: 手臂 stand Kp/Kd=100/2，walk Kp/Kd=20/1

---

### 3.3 ONNX 策略模块

#### `onnx_policy.cpp` — ONNX 策略推理

- **类**: `lens110_rl_controller::OnnxPolicy`
- **模型**: `models/L110_policy_0101.onnx`
- **输入**: `[1, 720]` = `[1, frame_stack × 48]` (frame_stack=15)
- **输出**: `[1, 12]` (12 维 action)
- **实现**: 使用 C API 读取 shape (避免 C++ ABI 问题), CPU 推理
- **验证**: `input_dim % 48 == 0`, `output_dim == 12`

#### `obs_builder.cpp` — 观测构造器

- **类**: `lens110_rl_controller::ObsBuilder`
- **frame_stack**: 从 ONNX 模型动态获取 (15)
- **单帧维度**: 48 (见下表)
- **堆叠方式**: oldest_first, 循环缓冲, 未满时重复最老帧填充
- **缩放常量**: `lin_vel_scale=2.0`, `ang_vel_scale=1.0`, `dof_pos_scale=1.0`, `dof_vel_scale=0.05`
- **周期时间**: `cycle_time=1.28s`

**单帧观测布局 (48 维)：**

| 索引 | 内容 | 公式 |
|---|---|---|
| 0 | sin phase | `sin(2π·phase_time/cycle_time)` |
| 1 | cos phase | `cos(2π·phase_time/cycle_time)` |
| 2 | cmd vx | `cmd_vx × lin_vel_scale` |
| 3 | cmd vy | `cmd_vy × lin_vel_scale` |
| 4 | cmd dyaw | `(user_cmd.dyaw + dyaw_bias) × ang_vel_scale` |
| 5 | static_stand | `1.0` (站) / `0.0` (走) |
| 6-17 | DOF pos delta | `(policy_q − default_policy_q) × dof_pos_scale` |
| 18-29 | DOF vel | `policy_dq × dof_vel_scale` |
| 30-41 | last action | 上一次下发的 clipped_action (dry-run 时为 0) |
| 42-44 | gyro | `gx, gy, gz` [rad/s] |
| 45-47 | RPY | `roll, pitch, yaw` [rad] |

---

### 3.4 主控节点

#### `onnx_dryrun_node.cpp` — 策略控制节点

**两阶段架构：**

```
┌─────────────────────────────────────────────────────┐
│ 阶段 1: WARMUP (stand PD 高刚度)                     │
│   hold current 1s  →  ramp to default 8s             │
│   →  hold default 2s                                 │
│   目标: default_real_q (踝 0.26)                     │
│   PD:   stand_kp (400~500) / stand_kd (5)            │
├─────────────────────────────────────────────────────┤
│ 阶段 2: POLICY (walk PD 低刚度 + ONNX action)        │
│   walk_default_real_q (踝 0.29)                      │
│   PD:   walk_kp (40~100) / walk_kd (5)               │
│   + ONNX delta × policy_alpha × action_scale         │
└─────────────────────────────────────────────────────┘
```

**目标角计算链：**
```
raw_action[12]                       ← ONNX 推理输出
    ↓ clamp(±kActionClipReal)
clipped[12]                          ← 真机限幅
    ↓ × kActionScale (0.25)
policy_delta[12]                     ← 策略坐标偏移 [rad]
    ↓ + walk_default_policy_q
policy_target[12]                    ← 策略坐标目标
    ↓ × joint_direction[i]
real_target[12]                      ← 真机坐标目标
    ↓ × kPolicyAlpha + (1−α) × walk_default_real_q
target_pos[12]                       ← 实际下发电机位置

target_pos[12] = 0.0                 ← torso_yaw 不参与策略
```

**ROS 架构**：专用 `SingleThreadedExecutor` 在独立线程中 spin，确保 IMU 回调不受 100Hz 电机控制循环阻塞。

**当前参数 (`main` 中 constexpr)：**

| 参数 | 值 | 说明 |
|---|---|---|
| `kCmdVx` | 0.0 | 前进速度命令 [m/s]（dryrun 默认静止） |
| `kCmdVy` | 0.0 | 侧向速度命令 |
| `kCmdDyaw` | 0.0 | 用户转向速度命令（user_cmd.dyaw），最终送入 ONNX 为 `kCmdDyaw + kDyawBias` |
| `kDyawBias` | -0.008 | 直行偏航补偿，抵消机器人直行时的一侧偏航（TODO: move to config） |
| `kStaticStand` | 0.0 | 站立模式（0.0=行走，1.0=站立） |
| `kEnablePolicyControl` | true | ONNX action 实际下发 |
| `kPolicyAlpha` | 1.0 | action 混合系数 |
| `kActionClipReal` | 3.0 | action 真机限幅 [rad] |
| `kActionScale` | 0.25 | action → 关节角度缩放 |
| `kObsClip` | 50.0 | 观测限幅 |

#### `onnx_keyboard_node.cpp` — 键盘控制版策略节点

与 `onnx_dryrun_node` 架构相同（warmup → policy），但速度命令来自 `/rl_cmd` 话题而非硬编码常量；当前版本同时接入 8 个手臂关节。

- **订阅话题**: `/imu`（IMU 数据）, `/rl_cmd`（`geometry_msgs/msg/Twist`）, `/arm_cmd`（`sensor_msgs/msg/JointState`）
- **发布话题**: `/joint_states`（21 关节，面向 RViz 和手臂面板反馈）
- **命令接收**: `linear.x → vx`, `linear.y → vy`, `angular.z → dyaw`
- **命令限幅**: vx ∈ [-0.2, 0.3], vy ∈ [-0.1, 0.1], dyaw ∈ [-0.4, 0.4]
- **超时保护**: `/rl_cmd` 超过 0.5s 无数据 → 所有命令自动归零（停止）
- **dyaw_bias**: 同样应用 `kDyawBias = -0.008`，公式 `cmd_dyaw + kDyawBias`
- **kActionClipReal**: 3.0（与 dryrun 一致）
- **腿部策略维度**: ONNX 仍只输出 12 维腿部 action，手臂不进入 ONNX observation/action
- **手臂命令**: `/arm_cmd` 使用 8 个手臂关节绝对 raw 目标，按关节名匹配；非手臂关节、NaN/Inf、长度不一致消息会被忽略
- **手臂保护**: 每关节机械限位夹紧，最大速度 0.5 rad/s，命令超时 1.0s 后平滑回默认姿态
- **torso_yaw**: 固定为默认值，不参与 ONNX 和 `/arm_cmd`

#### `keyboard_rl_cmd_node.cpp` — 键盘速度命令节点

独立的键盘控制节点，通过终端键盘输入发布 `/rl_cmd` 话题。

- **节点名**: `keyboard_rl_cmd_node`
- **发布话题**: `/rl_cmd` (`geometry_msgs/msg/Twist`)
- **步进值**: vx ±0.05, vy ±0.03, dyaw ±0.10
- **范围限制**: vx [-0.2, 0.3], vy [-0.1, 0.1], dyaw [-0.4, 0.4]
- **按键**: `w/s` vx, `a/d` vy, `q/e` dyaw, `x/空格` 全部清零

#### `test_stand_node.cpp` — PD 站立测试节点

独立的纯 PD 站立测试，使用 `StandController` 状态机完成 ramp → hold 序列。不使用 ONNX 策略。用于验证电机通信和站立功能。

---

## 4. 坐标系与转换

### 4.1 两个坐标系

| 坐标系 | 定义 | 用途 |
|---|---|---|
| **policy 坐标** | 仿真训练时的关节角度 | ONNX 模型输入/输出 |
| **real 坐标** | 真机电机实际位置 | 电机命令/反馈 |

### 4.2 转换关系

```
real_q[i] = joint_direction[i] × policy_q[i]
policy_q[i] = joint_direction[i] × real_q[i]    (direction[i] ∈ {+1, -1})
```

**joint_direction (12 维，仿真的 12 个腿关节):**

```cpp
{1, 1, -1, -1, 1, -1, -1, 1, -1, 1, -1, 1}
```

### 4.3 默认姿态对比

| 关节 | stand policy_q | stand real_q | walk policy_q | walk real_q |
|---|---|---|---|---|
| L hip_pitch | -0.14 | -0.14 | -0.14 | -0.14 |
| L hip_roll | -0.01 | -0.01 | -0.01 | -0.01 |
| L hip_yaw | -0.10 | **0.10** | -0.10 | **0.10** |
| L knee | 0.36 | **-0.36** | 0.36 | **-0.36** |
| L ankle_upper | 0.26 | 0.26 | 0.29 | 0.29 |
| L ankle_lower | 0.26 | **-0.26** | 0.29 | **-0.29** |
| R hip_pitch | -0.14 | **0.14** | -0.14 | **0.14** |
| R hip_roll | 0.01 | 0.01 | 0.01 | 0.01 |
| R hip_yaw | 0.10 | **-0.10** | 0.10 | **-0.10** |
| R knee | 0.36 | 0.36 | 0.36 | 0.36 |
| R ankle_upper | 0.26 | **-0.26** | 0.29 | **-0.29** |
| R ankle_lower | 0.26 | 0.26 | 0.29 | 0.29 |
| torso_yaw | 0.0 | 0.0 | 0.0 | 0.0 |

> 粗体表示 policy ↔ real 符号反转的关节。

---

## 5. 控制架构

### 5.1 PD 增益对比

| 关节 | stand Kp | walk Kp | stand Kd | walk Kd |
|---|---|---|---|---|
| hip_pitch (L/R) | 400 | 40 | 5 | 5 |
| hip_roll (L/R) | 500 | 40 | 5 | 5 |
| hip_yaw (L/R) | 300 | 40 | 5 | 5 |
| knee (L/R) | 400 | 40 | 5 | 5 |
| ankle_upper (L/R) | 100 | **5** | 5 | 5 |
| ankle_lower (L/R) | 100 | **5** | 5 | 5 |
| arm joints | 100 | 20 | 2 | 1 |
| torso_yaw | 100 | 100 | 5 | 5 |

> walk PD 踝关节增益显著低于 stand PD (5 vs 100)，策略通过 ONNX action 补偿。手臂 walk PD 当前为固定常量，Web 面板里的 Kp/Kd 暂为调参记录，不会实时写入 C++ 控制器。

### 5.2 控制频率

| 节点 | 频率 | 说明 |
|---|---|---|
| ONNX 策略推理 | 100 Hz | RL 策略训练频率 |
| 电机控制 (MIT) | 100 Hz | 与推理同频 |
| IMU 发布 | ~200 Hz | 取决于 YIS320 传感器输出 |

### 5.3 executor 架构

```
┌─ 主线程 ─────────────────────────────────┐
│  motor.init() → warmup → policy loop     │
│  (100 Hz, blocking sleep_for)             │
└──────────────────────────────────────────┘

┌─ spin 线程 ──────────────────────────────┐
│  SingleThreadedExecutor::spin()          │
│    └→ ImuSubscriber::imuCallback()       │
│       (非阻塞，每收到 IMU 消息触发)          │
└──────────────────────────────────────────┘
```

---

## 6. 数据流

```
┌──────────┐    /imu       ┌───────────────┐
│ YIS320   │───(serial)───▶│ yis320_imu_   │
│ IMU HW   │               │ node           │
└──────────┘               └───┬───────────┘
                               │ sensor_msgs/Imu
                               ▼            /rl_cmd (Twist)
┌──────────┐               ┌───────────────┐ ◀─────────────┐
│ LENS110  │◀──(EtherCAT)──│ onnx_xxx      │◀── /imu ──┤  │ keyboard_rl_
│ Motors   │  MIT cmd      │ node           │ ImuSubscriber│ cmd_node
└──────────┘               └───┬───────────┘              │  (键盘输入)
                               │                          │
                    ┌──────────┴──────────┐               │
                    │    主循环 100Hz       │               │
                    │                      │               │
                    │  real_q → policy_q   │               │
                    │  real_dq → policy_dq │               │
                    │  + IMU gyro/rpy      │               │
                    │  + phase_time        │               │
                    │  + cmd_vx, cmd_vy    │               │
                    │  + dyaw_bias         │               │
                    │    (cmd_dyaw =        │               │
                    │     user_cmd.dyaw     │               │
                    │     + dyaw_bias)      │               │
                    │  + last_action       │               │
                    │      ↓               │               │
                    │  ObsBuilder → obs    │               │
                    │      ↓               │
                    │  OnnxPolicy.infer()  │
                    │      ↓               │
                    │  action → target_pos │
                    │      ↓               │
                    │  setTargetMit(walk)  │
                    └─────────────────────┘
```

> `onnx_dryrun_node` 使用硬编码的 `kCmdVx/kCmdVy/kCmdDyaw`（均为 0.0），`onnx_keyboard_node` 通过 `/rl_cmd` 动态接收行走速度，并通过 `/arm_cmd` 动态接收 8 个手臂目标。

---

## 7. 安全保护

| 保护机制 | 触发条件 | 动作 | 位置 |
|---|---|---|---|
| IMU 超时 | `imu_age > 0.1s` | 立即 disable motors + 退出 | policy loop |
| 倾覆检测 | `|roll| > 0.8` 或 `|pitch| > 0.8` rad | 立即 disable motors + 退出 | policy loop |
| NaN/Inf | action 中出现非有限值 | 立即 disable motors + 退出 | policy loop |
| 关节读取异常 | `real_q.size() < controlledJointNames21().size()` | disable motors + 退出控制循环 | policy loop |
| `/arm_cmd` 非法消息 | name/position 长度不一致、非手臂关节或 NaN/Inf | 忽略非法项，保持上次有效目标 | `/arm_cmd` callback |
| 手臂目标越界 | 超过每关节软件限位 | clamp 到安全范围并打印 warning | `/arm_cmd` callback |
| 手臂命令超时 | `/arm_cmd` 超过 1.0s 无新消息 | 手臂目标平滑回默认姿态 | policy loop |
| Ctrl+C | SIGINT | SpinGuard 析构 → executor.cancel() → thread.join() → disable motors | 全局 |

**注意：** IMU 超时时直接 `disableMotor` 并 `break`，不使用 walk PD 保持姿态（避免 IMU 失效后继续运行）。

---

## 8. 编译与运行

### 8.1 编译

```bash
cd ~/lens110_rl_controller
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select lens110_rl_controller
source install/setup.bash
```

ONNX Runtime 不在默认路径时：
```bash
colcon build --symlink-install --cmake-args -DONNXRUNTIME_ROOT=/path/to/onnxruntime
```

### 8.2 运行

> 所有运行命令、终端设置、验证步骤已统一整理在 **[README.md](README.md)** 中，请以 README 为准。
> 
> 节点启动顺序：IMU → (可选)键盘命令 → ONNX 策略节点。
> 真机运行时全部使用 `sudo -E`，详见 README 第 2 节「重要运行原则」。

### 8.3 运行输出示例

```
================================================
  LENS110 ONNX Policy Node
  policy_alpha=1.0  action_clip_real=3.0  (ONNX → motors)
================================================
[1/5] Initialising motors...
       OK
[2/5] Switching to MIT mode...
[3/5] Warmup (stand PD): holding current → ramp → hold...
       Hold current 1s...
       Ramp to default 8s...
       Hold default 2s...
       Warmup complete.
[4/5] Loading ONNX model: ...
       frame_stack=15  input_dim=720  output_dim=12
[5/5] Setting up IMU subscriber...
       imu topic: /imu
       publishers: 1
       *** IMU data received ***
================================================
  POLICY phase: walk PD + ONNX action
================================================
step=0 | imu=OK age=0.012s | obs=[-1.2, 2.3] act=[-0.5, 0.8] tgt=[-0.16, 0.14]
  rpy=0.01,-0.02,0.00 | gyro=0.001,0.002,-0.001 | policy_alpha=1.0
  act[0:3]=0.123,-0.045,0.008 | tgt[0:3]=-0.109,0.002,0.102
```

---

## 9. 参数速查表

### 9.1 模型参数

| 参数 | 值 |
|---|---|
| 模型文件 | `models/L110_policy_0101.onnx` |
| ONNX 框架 | PyTorch 1.13.1 |
| 输入维度 | 720 (15 × 48) |
| 输出维度 | 12 |
| frame_stack | 15 |
| action_scale | 0.25 |
| cycle_time | 1.28 s |
| 控制频率 | 100 Hz |

### 9.2 观测缩放

| 参数 | 值 |
|---|---|
| lin_vel_scale | 2.0 |
| ang_vel_scale | 1.0 |
| dof_pos_scale | 1.0 |
| dof_vel_scale | 0.05 |
| obs_clip | 50.0 |
| dyaw_bias | -0.008（直行偏航补偿，TODO: move to config） |

### 9.3 安全参数

| 参数 | 值 |
|---|---|
| IMU 超时阈值 | 0.1 s |
| 倾覆检测阈值 | 0.8 rad |
| action 输入限幅 | 3.0 (`kActionClipReal`，可调) |
| obs 输入限幅 | 50.0 |
| 手臂目标最大速度 | 0.5 rad/s |
| `/arm_cmd` 超时 | 1.0 s |

---

## 10. 依赖清单

### 10.1 ROS2 依赖 (package.xml)

| 包 | 类型 |
|---|---|
| `rclcpp` | build + exec |
| `sensor_msgs` | build + exec |
| `geometry_msgs` | build + exec |
| `std_msgs` | build + exec |
| `ros2launch` | exec |

### 10.2 系统库 (CMake)

| 库 | 来源 | 说明 |
|---|---|---|
| `libonnxruntime.so` | 系统安装 (1.23.0) | ONNX CPU 推理 |
| `libspdlog.so` | 系统 (apt) | 日志 (actuator 依赖) |
| `libfmt.so` | 系统 (apt) | 格式化 (actuator 依赖) |
| `pthread` | 系统 | 多线程 |

### 10.3 预编译静态库 (third_party)

| 库 | 说明 |
|---|---|
| `libactuator_controller.a` | 电机控制器 API |
| `libsoem.a` | EtherCAT SOEM 协议栈 |

### 10.4 硬件依赖

| 设备 | 说明 |
|---|---|
| `/dev/ttyACM0` | YIS320 IMU 串口 |
| `enp3s0` | EtherCAT 网卡 |
| LENS110 电机 × 21 | 12 个腿部 + 8 个手臂 + 1 个 torso_yaw（新版 `onnx_keyboard_node`） |

---

## 11. 最近新增内容（2026-07-15 至 2026-07-16）

本节按当前工作区未提交改动整理，便于后续提交或回滚时核对范围。

1. `StandController` 拆分关节集合：新增 `policyJointNames()`、`controlledJointNames13()`、`armJointNames()`、`controlledJointNames21()`，并保留 `jointNames()` 作为旧 13 关节接口别名。
2. `onnx_keyboard_node` 从 13 关节扩展到 21 关节 MIT 控制，腿部仍走 12 维 ONNX policy，手臂通过 `/arm_cmd` 接收绝对目标，`torso_yaw_joint` 固定默认值。
3. 新增手臂默认姿态、21 关节 stand/walk PD 增益、手臂关节机械限位、0.5 rad/s 目标速度限制和 1.0s `/arm_cmd` 超时回默认逻辑。
4. 新增 `/joint_states` 发布，支持 21 关节反馈，并通过 `joint_state_visual_name_map` 参数把控制器踝关节名映射到 URDF/RViz 可视化关节名。
5. 新增 `tools/arm_pd_panel/` 独立手臂 Web 面板，默认通过 `http://192.168.8.10:8081/` 访问，发布 `/arm_cmd`，订阅 `/joint_states`，Kp/Kd 当前仅保存为调参笔记。
6. `tools/web_panel/` 近期也有备份和界面改动记录，仍作为整机进程启动/停止面板；它和 `arm_pd_panel` 是两个独立工具。
