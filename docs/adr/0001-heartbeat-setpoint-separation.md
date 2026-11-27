# ADR-0001：心跳（OffboardControlMode）与设定值（TrajectorySetpoint）分离

- **状态**：已采纳（实现于 `gateway/src/gateway_cmd_whitelist.cpp:499-515`）

## 背景
PX4 Offboard 控制要求上位机以 ≥2 Hz（工程常用 20 Hz）持续发送 `OffboardControlMode` 声明控制维度，同时按需发送 `TrajectorySetpoint` 给出期望位姿。若把心跳发送直接耦合在上游任务节点 `/gateway/cmd` 的回调里，上游一卡顿或崩溃就会同时断掉心跳，直接把问题放大成飞控级失联保护，而不是可控的悬停降级。

## 方案
在网关内部以独立 `20 Hz (50 ms)` 定时器统一调度 `TickOutput{publish_heartbeat, publish_setpoint}`：
- `publish_heartbeat` 与 `publish_setpoint` 作为独立布尔开关分别控制；
- 在 `PRESTREAM / WAIT_ARM / TAKEOFF / HOLD / MISSION` 期间由网关稳定输出 20 Hz 心跳与经过状态机仲裁的设定值；
- 上游 `/gateway/cmd` 仅更新 `MISSION` 态的目标缓存，绝不直接驱动 `/fmu/in/*` 发布频率；
- 一旦进入 `RELEASED`、`FAULT(STOP_OUTPUT / DEFER_TO_PX4_FAILSAFE)` 或确认 `AUTO_LAND` 后的 `LANDING` 监管期，两者同时立即停发。

## 取舍
- **优点**：上游任务节点崩溃、视野遮挡或延迟抖动时，网关可在保持 Offboard 心跳的前提下平稳切回 `HOLD` 悬停（R5），避免突兀失联；同时在 `preview/shadow` 模式下能精确控制零设定值输出。
- **代价**：引入了网关单点定时器的维护责任，需要配合 R6 反馈活性检查防止网关在飞控失联后空发。

## 后果
1. SITL 与真实 6C-SIH 实测证实，上游断流或遮挡时载具在 `~1004–1028 ms` 内平滑退回 `HOLD` 而未触发失联坠落（`results/stage3_hil/stage3_6c_hil_summary.json`）。
2. 在 6C 460800 串口上，网关持续 20 Hz 下行还意外绕开了 PX4 v1.15.4 `uxrce_dds_client.cpp:609-621` 的空闲 1 s 阻塞 ping，使实机 `local_position` 最大帧间隔从 `1005.04 ms` 降至 `28.00 ms`（`results/stage3_hil/hil_real_6c_flight_trace.csv`）。
