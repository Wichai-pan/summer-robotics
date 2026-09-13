# TeleGrip IK A/B harness（2026-09-09）

## 版本定义

- **A — `A_original_dls`**：TeleGrip 原版 PyBullet DLS `calculateInverseKinematics`。关闭旧 `reference_poses.json`；RobotInterface 在求解前后保留黑臂 motor↔URDF 转换。A 不使用新增的 ±5° IK/会话边界、命令速度限幅、反馈相对目标限幅或三轴同比例限幅。J4 `wrist_flex` 与 J5 `wrist_roll` 恢复 VR 直接控制，J6 gripper 仍锁定。
- **B — `B_bounded_least_squares`**：2026-09-08 加入的 SciPy bounded least-squares，只优化 J1–J3、固定实时 J4/J5，并可使用会话边界、命令速度限幅、反馈相对目标限幅及三轴同比例限幅。

当前 `external/telegrip/config.yaml` 选择 A。右臂仍为 `calibrated:false`，活动控制臂仍只有黑臂；显式 Engage、双臂在线检查、VR 断流断扭矩和跟踪误差急停继续保留。VR 比例 `0.1` 与现场 mount yaw 配置也未擅自改变。

## 离线含义

这里的离线是指在 Jetson 本机 Docker 镜像内使用 PyBullet `DIRECT`。启动脚本没有 `--black`、`--white` 或 `--ports-readonly` 参数，因此容器看不到机械臂串口。Python harness 不导入 LeRobot 或 RobotInterface，不枚举 `/dev`，只读取 URDF 和 JSON。

## 用户自行运行

本轮 Codex 未执行以下命令。需要比较时由用户运行：

```bash
cd /home/jetsonl7/summer-robotics-deploy
bash scripts/jetson_telegrip_ik_ab.sh \
  --output artifacts/telegrip-ik-ab-report-20260909.json
```

默认输入为 `artifacts/telegrip-ik-ab-cases-20260909.json`，包含昨天黑臂记录姿态下的上、前、左三个 10 mm 目标。报告分别给出 A/B 的关节解、执行前三轴并保留记录腕姿后的末端误差，以及 A 的完整原始 DLS 六轴结果，用于判断 DLS 是否暗中使用了腕部自由度。

## 真机提示

A 已按要求关闭新增运动限幅并开放 J4/J5，因此不能沿用昨天“最大 ±5°、1°/s”的运动预期。运行离线 harness 不会连接真机；启动 TeleGrip 真机服务则是另一项操作，仍须先只读复核串口与扭矩、清空活动范围并显式倒计时。
