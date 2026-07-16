# lens110_rl_controller 使用说明

## 1. 项目简介

LENS110 人形机器人 RL 行走控制包（ROS2 Humble / Ubuntu 22.04）。

包含：

- YIS320 IMU 驱动（`yis320_imu_node`）
- IMU 调试节点（`imu_debug_node`）
- EtherCAT 电机控制接口（`Lens110MotorInterface`）
- 站立 PD 控制（`test_stand_node` / `StandController`）
- ONNX 强化学习策略推理（`OnnxPolicy` / `ObsBuilder`）
- 固定命令 ONNX 测试节点（`onnx_dryrun_node`）
- 键盘速度控制节点（`keyboard_rl_cmd_node`）
- 键盘控制版 ONNX 行走节点（`onnx_keyboard_node`）
- 21 关节全身控制扩展：腿部 ONNX 行走 + 8 个手臂关节 + torso_yaw
- 独立手臂 Web 面板（`tools/arm_pd_panel/`），通过 `/arm_cmd` 发布 8 个手臂目标

---

## 2. 重要运行原则

**真机运行阶段统一使用 `sudo -E` 启动所有关键节点。**

原因：

- IMU / EtherCAT 电机控制需要设备权限（串口、raw socket）
- root 和普通用户下的 ROS2 DDS 通信可能互相不可见
- 为避免 `/imu`、`/rl_cmd` 在不同用户之间通信失败，IMU、键盘节点、ONNX 策略节点**全部在 root 环境运行**

**禁止混用：** 不要普通用户运行 `keyboard_rl_cmd_node` 同时 root 运行 `onnx_keyboard_node`，会导致收不到消息。

---

## 3. 编译方法

```bash
cd ~/lens110_rl_controller
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select lens110_rl_controller
source install/setup.bash
```

如果修改了 C++ 源码，需要重新编译并重新 `source install/setup.bash`。

---

## 4. 通用环境变量

**所有终端都要设置：**

```bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1    (0的时候可以在同局域网的其他设备看到topic)
```

---

## 5. 启动 IMU 节点

```bash
cd ~/lens110_rl_controller
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1

sudo -E bash -c "
source /opt/ros/humble/setup.bash
source /home/lens/lens110_rl_controller/install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1
ros2 launch lens110_rl_controller imu_yis320.launch.py
"
```

该终端需要保持运行，不要 Ctrl+C。

验证 `/imu` 正常发布：

```bash
sudo -E bash -c "
source /opt/ros/humble/setup.bash
source /home/lens/lens110_rl_controller/install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1
ros2 topic hz /imu
"
```

正常应看到稳定的发布频率（约 200 Hz）。

---

## 6. 启动键盘速度控制节点

```bash
cd ~/lens110_rl_controller
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1

sudo -E bash -c "
source /opt/ros/humble/setup.bash
source /home/lens/lens110_rl_controller/install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1
ros2 run lens110_rl_controller keyboard_rl_cmd_node
"
```

键盘控制规则：

| 按键 | 功能 |
|---|---|
| `w` | 前进（vx +0.05） |
| `s` | 后退（vx -0.05） |
| `a` | 左横移（vy +0.03） |
| `d` | 右横移（vy -0.03） |
| `q` | 左转（dyaw +0.10） |
| `e` | 右转（dyaw -0.10） |
| `x` 或 空格 | 速度全部清零 |
| `Ctrl+C` | 退出 |

验证 `/rl_cmd`：

```bash
sudo -E bash -c "
source /opt/ros/humble/setup.bash
source /home/lens/lens110_rl_controller/install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1
ros2 topic echo /rl_cmd
"
```

按键时应看到 `linear.x` / `linear.y` / `angular.z` 数值变化。

---

## 7. 启动键盘控制版 ONNX 行走节点

```bash
cd ~/lens110_rl_controller
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1

sudo -E bash -c "
source /opt/ros/humble/setup.bash
source /home/lens/lens110_rl_controller/install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1
ros2 run lens110_rl_controller onnx_keyboard_node
"
```

`onnx_keyboard_node` 订阅：

- `/imu`（IMU 数据，gyro + RPY，用于构造 obs 和安全检测）
- `/rl_cmd`（键盘速度命令，控制行走速度和方向）
- `/arm_cmd`（`sensor_msgs/msg/JointState`，8 个手臂关节绝对目标，单位 rad）

`onnx_keyboard_node` 发布：

- `/joint_states`（21 个关节，用于 RViz / Web 面板反馈；踝关节名称映射为 URDF 可视化名称）

执行流程：

1. 电机初始化（EtherCAT `enp3s0`）
2. MIT 模式切换（当前版本为 21 关节：12 腿 + 8 手臂 + torso_yaw）
3. Warmup（stand PD）：hold current 1s → ramp to default 8s → hold 2s
4. Policy 阶段：腿部使用 walk PD + ONNX action，手臂跟随 `/arm_cmd` 平滑目标，torso_yaw 固定默认值
5. Ctrl+C / 安全触发 → disable motors → 退出

验证成功的典型日志：

```text
step=900 | imu=OK age=0.001s | obs=[...] act=[...] tgt=[...]
  cmd vx=0.3000 vy=0.0000 dyaw=0.0000 stand=0.0000
  rpy=0.01,-0.02,0.00 | gyro=0.001,0.002,-0.001 | policy_alpha=1.0
```

按 `x` 或空格后应看到 `cmd vx=0.0000` 且机器人停止行走。

---

## 8. 启动固定命令原版 ONNX 节点

原来的固定命令版本仍然保留，用于原始固定速度测试：

```bash
cd ~/lens110_rl_controller
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1

sudo -E bash -c "
source /opt/ros/humble/setup.bash
source /home/lens/lens110_rl_controller/install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1
ros2 run lens110_rl_controller onnx_dryrun_node
"
```

`onnx_dryrun_node` 和 `onnx_keyboard_node` 互不影响，各自独立运行。

---

## 9. 推荐运行顺序

1. **终端 1**：启动 IMU（第 5 节）
2. **终端 2**：启动键盘速度控制节点（第 6 节）
3. **终端 3**：启动 ONNX 键盘控制策略节点（第 7 节）
4. （可选）**终端 4**：用 root 视角 `ros2 topic echo /imu` 或 `/rl_cmd` 验证

---

## 9.1 独立手臂控制面板（新增）

`tools/arm_pd_panel/` 是独立 Flask 面板，只负责 8 个手臂关节：

- 发布 `/arm_cmd` (`sensor_msgs/msg/JointState`)，默认 20 Hz
- 订阅 `/joint_states` 显示手臂实际反馈
- 不启动/停止 IMU、键盘、ONNX、老 Web 面板或电机进程
- Kp/Kd 输入目前是调参记录，保存到 `tools/arm_pd_panel/arm_pd_notes.json`，不会实时改变 C++ 控制器 PD 增益

启动方式（机器人上）：

```bash
cd /home/lens/lens110_rl_controller
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=111
export ROS_LOCALHOST_ONLY=0
python3 tools/arm_pd_panel/app.py --host 0.0.0.0 --port 8081
```

推荐通过有线地址访问：

```text
http://192.168.8.10:8081/
```

`/arm_cmd` 使用控制器 raw 坐标，`onnx_keyboard_node` 内部会做以下保护：

- 只接受 8 个手臂关节名，忽略非手臂关节
- 忽略 NaN/Inf 和 name/position 长度不一致的消息
- 按每个手臂关节机械限位夹紧目标（两侧保留约 0.1 rad 缓冲）
- 目标变化速度限制为 0.5 rad/s
- `/arm_cmd` 超过 1.0s 无新消息时，手臂平滑回默认姿态

---

## 10. 常见问题

### 问题 1：`/imu` 有 publisher，但策略节点提示 `WARNING: No IMU data`

- 确认 IMU 终端没有被 Ctrl+C 停止
- 用 root 视角验证：

```bash
sudo -E bash -c "
source /opt/ros/humble/setup.bash
source /home/lens/lens110_rl_controller/install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1
ros2 topic hz /imu
"
```

- 如果 root 有数据、普通用户没数据，说明混用了用户。**统一用 sudo -E 运行所有节点**。

### 问题 2：`/rl_cmd` 有数据，但 ONNX 节点打印 `cmd vx=0`

- 确认 `keyboard_rl_cmd_node` 也是 `sudo -E` 运行
- 用 root 视角 `ros2 topic echo /rl_cmd` 确认
- 确认 `Publisher count=1`，`Subscription count=1`

### 问题 3：普通用户看不到 root 发布的话题

这是当前已知现象。真机调试阶段统一使用 root 运行，不再混用普通用户和 root。

### 问题 4：重新编译后节点找不到

```bash
source /opt/ros/humble/setup.bash
source ~/lens110_rl_controller/install/setup.bash
```

### 问题 5：重新编译后仍运行旧版本

```bash
colcon build --symlink-install --packages-select lens110_rl_controller
source install/setup.bash
```

(`--symlink-install` 模式下二进制是 symlink 到 build 目录的，重新编译后直接生效）

---

## 11. 安全提醒

- 真机测试前确保机器人有支撑或吊装保护
- 初次测试键盘控制时先不要让机器人自由行走
- 先确认 `/imu` 和 `/rl_cmd` 都正常再开策略节点
- 按 `x` 或空格将速度清零
- 出现 IMU stale、倾倒、异常关节动作时立即 Ctrl+C
- 策略节点退出时自动 disable motors
- 如果节点异常退出未 disable，手动运行 `test_stand_node` 后立即 Ctrl+C 触发一次完整的 disable 流程

---

## 12. 节点关系图

```text
YIS320 IMU HW                     keyboard_rl_cmd_node
     │                                    │
     ▼ serial                             ▼ /rl_cmd (geometry_msgs/Twist)
yis320_imu_node                           │
     │                                    │
     ▼ /imu (sensor_msgs/Imu)             │
     │                                    │
     └──────────┬─────────────────────────┘
                ▼
       onnx_keyboard_node ◀──── /arm_cmd (sensor_msgs/JointState) ─── arm_pd_panel
         ├─ obs_builder (48-dim → stacked)
         ├─ OnnxPolicy (L110_policy_0101.onnx)
         ├─ leg action → target_pos (policy_alpha blend)
         ├─ arm targets → rate-limit + clamp
         ├─ /joint_states → RViz / arm_pd_panel feedback
         └─ walk PD → EtherCAT → LENS110 motors
```

---

## 13. Web 控制面板

通过浏览器远程控制节点启动/停止，无需在机器人上开多个终端。

注意：这是 `tools/web_panel/` 的整机进程面板；新增的 `tools/arm_pd_panel/` 是独立手臂面板，见第 9.1 节。

### 安装 Flask

```bash
sudo apt install python3-flask
```

### 启动 Web 面板

```bash
cd ~/lens110_rl_controller
sudo -E python3 tools/web_panel/app.py
```

### 浏览器访问

**局域网直接访问（工控机有显示器或同网段内）：**

```
http://<机器人IP>:8080
```

**SSH 端口转发访问（远程连接）：**

```bash
ssh -L 8080:localhost:8080 lens@<机器人IP>
```

然后本地浏览器打开：

```
http://localhost:8080
```

### 页面功能

| 区域 | 按钮 | 功能 |
|---|---|---|
| 状态栏 | — | 实时显示 IMU / Keyboard / ONNX 运行状态 |
| Start | Start IMU | 启动 YIS320 IMU 节点 |
| Start | Start Keyboard | 启动键盘速度节点 |
| Start | Start ONNX Keyboard Policy | 启动键盘控制版 ONNX 策略 |
| Start | Start ONNX Fixed Policy | 启动固定命令版 ONNX 策略 |
| Stop | Stop IMU / Keyboard / ONNX | 停止单个节点 |
| Stop | **Stop ALL** | 停止全部节点（红色按钮） |
| Check | Check /imu freq | 运行 5 秒 `ros2 topic hz /imu` |
| Check | Check /rl_cmd | 运行 5 秒 `ros2 topic echo /rl_cmd` |
| Check | Node Status | 运行 `ros2 node list` + `topic list` + `topic info` |
| Check | Refresh Log | 手动刷新日志 |
| 日志区 | — | 实时显示子进程 stdout/stderr（最近 300 行） |

### 推荐启动顺序

1. **Start IMU** → 等待日志出现 "YIS320 IMU node initialized successfully"
2. **Start Keyboard** → 等待日志出现 "Keyboard RL command node started"
3. **Start ONNX Keyboard Policy** → 等待 warmup 完成进入 POLICY phase

### 停止方式

测试结束必须点击页面上的红色 **Stop ALL** 按钮。直接关闭浏览器窗口不会自动停止后端进程。

### 安全限制

- 不允许同时启动两个 ONNX 策略节点
- 停止节点时先发 SIGINT、等 2 秒、再 SIGTERM、最后 SIGKILL
- 后端收到 Ctrl+C 时自动停止所有子进程
