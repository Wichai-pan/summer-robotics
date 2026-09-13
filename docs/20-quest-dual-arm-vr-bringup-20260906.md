# Meta Quest 3S 双臂 VR 遥操作工作总结（2026-09-06）

## 目标

在 Jetson 上接入 Meta Quest 3S，通过左右 Touch 手柄分别控制 XLeRobot
黑、白两条 SO100 机械臂，为后续双臂示范采集和 ACT 训练建立安全的遥操作链路。

## 今日结论

- Quest 浏览器能够打开 Jetson 上的 WebXR 页面并显示左右手柄位置和姿态。
- 已确认 `LEFT -> 黑臂`、`RIGHT -> 白臂`，两块舵机板和 1–6 号舵机在线。
- 已完成黑臂、白臂和双臂同时的小幅度实机动作验证；测试范围限制为启动姿态附近
  `±3°`，速度限制为 `5°/s`，每次结束自动松开扭矩。
- 肩部平移映射已得到现场确认；白臂肩部上下幅度在复验后正常。
- 肘部前后映射尚未通过：Quest Browser 在同一侧同时暴露 Touch 控制器和手部追踪
  输入源，当前页面偶尔选到错误输入源，导致一侧位姿冻结或握持键失效。
- 今日没有进行正式示范录制、ACT 训练或 ACT 实机推理。
- 收尾时已停止 VR relay；未发现 VR 控制、舵机扫描、主从臂或 ACT rollout 进程。

## 硬件与端口映射

| 设备 | USB 序列号 | 当前端口 | 用途 |
|---|---|---|---|
| 黑色控制板 | `5B3D043224` | `/dev/ttyACM1` | 左臂 1–6，云台 7–8 |
| 白色控制板 | `5B3D040988` | `/dev/ttyACM0` | 右臂 1–6，底盘 7–9 |

校准 ID：

- 黑臂：`black_arm`
- 白臂：`white_arm_leader_follow`

白臂与黑臂的 `wrist_roll` 原始位置分别曾位于约 4053 和 22，跨越编码器
0/4095 回绕边界。今日 VR 控制没有启用该关节；后续必须继续沿用速度模式或显式的
回绕安全算法，不能直接发送普通位置目标。

12 V 电机电源来自 Anker SOLIX C300X 的 PD-to-DC 供电线。Jetson 电源独立；紧急时
可断开电机 PD 供电或关闭 Anker 输出。

## 网络与服务

- Jetson 局域网地址：`192.168.1.164`
- Jetson Tailscale 地址：`100.75.199.31`
- Quest 页面：`https://192.168.1.164:8443`
- WebSocket：`wss://192.168.1.164:8442`
- 容器侧只读/控制 relay：TCP `8844`
- 日志：`/home/jetsonl7/robot-data/logs/xlevr-relay-20260906.log`

自签名证书已重新生成，包含局域网 IP，期限至 2036 年。Quest Browser 仍可能在服务
重启后拒绝 TLS；需要退出沉浸模式，在 8443 页面重新选择高级/继续访问后再进入 VR。

## 今日实现

### 新增文件

- `tools/vr_quest_relay.py`
  - 在 Jetson 主机运行 XLeVR HTTPS/WSS 服务。
  - 将左右手柄的最新完整样本通过 TCP 8844 转发给机器人容器。
  - relay 不接收电机命令。
- `tools/vr_dual_arm_control.py`
  - 左手柄控制黑臂，右手柄控制白臂。
  - 每侧握持键作为独立离合器。
  - 以握持瞬间的手柄与机械臂姿态为相对原点。
  - 启用扭矩前用实时反馈初始化目标。
  - 包含动作范围、速度、跟踪误差和 0.35 秒网络陈旧保护。
  - 支持 `--dry-run`，只显示 TRACK/LOST、握持状态、位姿和按钮，不连接电机。
- `scripts/jetson_vr_dual_arm.sh`
  - 使用 USB 序列号解析黑、白控制板。
  - 使用项目任务锁和标准机器人容器启动控制器。

### 修改 XLeVR

- `external/XLeRobot/XLeVR/web-ui/vr_app.js`
  - WebXR 会话由 `immersive-ar` 改为 `immersive-vr`。
  - 左右手显示增加 `LEFT` / `RIGHT`。
  - 增加 Gamepad 按钮和握持状态发送。
  - 增加 WebSocket 自动重连。
  - 使用 `XRFrame.getPose()` 直接读取 `gripSpace`，缺失时回退到
    `targetRaySpace`。
  - 增加输入源评分和诊断信息，当前仍需完善多模态输入源选择。
- `external/XLeRobot/XLeVR/xlevr/inputs/vr_ws_server.py`
  - 向 relay 元数据加入握持、按钮、跟踪状态和输入源诊断。
  - 去掉每帧头显日志，避免 Jetson 日志阻塞 WebSocket 心跳。
- `external/XLeRobot/XLeVR/vr_monitor.py`
  - 静态文件增加禁止缓存处理。
  - HTTPS 改为多线程服务器，并限制连接超时，修复 Quest 遗留 TLS 连接占满
    backlog 后页面无法打开的问题。
- `external/XLeRobot/XLeVR/web-ui/index.html`
  - 为脚本 URL 增加版本参数，确保 Quest 刷新后加载新代码。

## 已完成的实机验证

1. 左手柄控制黑臂 `shoulder_pan`：达到约 `-3.0° / +2.8°`，现场确认方向正确。
2. 右手柄控制白臂 `shoulder_pan`：达到约 `±3°`，现场确认方向正确。
3. 双手同时控制两臂 `shoulder_pan`：两臂均达到约 `±3°`，无控制错误。
4. 白臂 `shoulder_lift`：第一次因手柄竖直移动较小只达到约 `-0.7°`；第二次在
   `2°` 跟踪误差限制下达到约 `-3° / +3°`，现场确认上下幅度正常。
5. 双臂 `elbow_flex`：未通过。手柄前后移动时目标保持 0；只读诊断发现输入源选择
   不稳定，因此没有继续扩大实机测试范围。

## 当前未解决问题

Quest Browser 支持手柄和手部追踪的多模态输入。当前会话会出现同一 `handedness` 的
多个 `XRInputSource`：部分样本只在 Gamepad 7–9 号按钮上变化，实体 Touch 手柄正常
握持则应使用标准 `buttons[1]`。最近一次只读验证中，左侧只在末尾短暂出现
`TRACK/GRIP buttons=1:1.00`，右侧仍主要读取到另一输入源。

下一次应先完成输入源诊断，不启用机械臂：

1. 启动 relay 并重新接受 Quest 的 8443 自签名证书。
2. 读取 `profiles`、`gamepad.mapping`、`hand`、`gripSpace`、`targetRayMode` 和按钮数量。
3. 明确优先选择实体 Touch 控制器，排除 `generic-hand`/手部追踪源。
4. 连续 8 秒确认左右均为 `TRACK/GRIP`、位置持续变化且握持键为 `buttons[1]`。
5. 通过后再测试 `elbow_flex`，随后依次测试 `wrist_flex`、组合四关节、夹爪和
   回绕安全的 `wrist_roll`。

## vr-teleop-kit 调研

审查了 `Dream-Machines-Robotics/vr-teleop-kit` 的提交
`8d37f3d6bd44c8ce646f7bc110ac98e802e0ab57`。它采用 Apache-2.0，提供原生 WebXR、
同端口 FastAPI relay、握持离合、手腕支点校准、陈旧数据保护、IK 限位触觉反馈、
摄像头 WebRTC 和 LeRobot Teleoperator 接口。

可以复用其 WebXR 页面、relay、相对位姿映射和安全设计，但不能直接使用其 DK1 IK：

- 原版面向 TRLC-DK1，每臂是 6 个姿态关节加独立夹爪。
- XLeRobot/SO100 每臂是 5 个姿态关节加夹爪，不能完整跟踪任意 6D 末端位姿。
- 原版输出弧度制 `left/right_joint_1..6.pos` 和独立夹爪；当前项目使用 SO100 关节名、
  角度制，并对 `wrist_roll` 使用速度动作。
- 原版 IK 把 1–3 关节用于位置、4–6 关节用于三轴腕部姿态，其球形腕部假设不适用于
  SO100。

建议后续采用混合方案：以 vr-teleop-kit 的 WebXR/relay/core 为基础，新增
`XLeRobotQuestTeleoperator` 和 5DoF IK/动作适配层，保留当前串口锁、目标初始化、
速度限制、扭矩清理和腕部回绕保护。

## 与当前 ACT 的关系

当前 ACT checkpoint 是单白臂固定抓放任务：

- 输入：白臂六个关节状态、Gemini RGB、白腕 RGB。
- 输出：五个位置目标加 `wrist_roll.vel_deg_s`。

VR/URDF IK 位于示范采集或人工接管层，不替代 ACT 网络。可行路线：

1. 单臂增量数据：右 Quest 手柄控制白臂，并继续写入现有 ACT schema。
2. ACT 推理人工接管：增加仲裁层，握持键按下时采用 VR 动作，松开并重新对齐后交还
   ACT；上游仓库提供状态钩子，但没有包含完整的 DAgger/接管编排器。
3. 双臂 ACT：建立新的双臂状态、动作和摄像头 schema，重新采集、质检并训练；现有
   单白臂 checkpoint 不能直接扩展为双臂。

## 下次工作起点

1. 保持 12 V 电机电源关闭或准备好立即切断。
2. 启动 relay，先只做 Quest 输入源诊断。
3. 修复并稳定左右实体 Touch 控制器选择。
4. 完成余下逐轴和组合小范围测试。
5. 在继续扩展 XLeVR 与迁移 vr-teleop-kit 之间做最终实现选择；推荐后者的前端/relay
   加本项目的 SO100 安全控制适配。
6. 全部控制轴验证后，再设计双臂 LeRobotDataset schema 和三集 pilot episode。

## 收尾状态

- VR relay：已停止。
- VR 双臂控制进程：未运行。
- ACT rollout：未运行。
- 舵机扫描/主从臂进程：未运行。
- 最后一次实机控制结束时：控制器 `finally` 清理已执行，双臂扭矩已松开。
- 项目中原有 SLAM、导航和 ACT 未提交改动均保留，未覆盖或重置。
