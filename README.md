# robot-control-safety-gateway

面向机器人控制系统的安全网关与故障验证平台（ROS 2 + PX4-SIH）。

> **仓库状态说明**：本仓库为阶段性工程归档（非最终版）。所有数值均严格来源于 `results/` 原始日志与 CSV；样本量不足 `N < 10` 或尚缺 `rosbag2` 的图表均已跳过并在下文诚实标为「待做」，不做估算与合成。

---

## 架构图

```mermaid
flowchart LR
    CAM["GF100 相机 / 离线视频"] --> PERC["perception_node (C++17)<br/>grab() 立即打戳 + ArUco solvePnP"]
    PERC -->|"/perception/marker"| MF["mission_follow_node (C++17)<br/>坐标变换 + 原样透传时间戳<br/>(0 个 /fmu/in/* 发布者)"]
    OPS["上游业务服务<br/>takeoff / mission / land / reset"] --> GW
    MF -->|"/gateway/cmd"| GW["gateway_cmd_whitelist (冻结 v1.0)<br/>preview/shadow/Live · 9态FSM · R1-R8 · 命令白名单"]
    GW -->|"/fmu/in/offboard_control_mode (20Hz)<br/>/fmu/in/trajectory_setpoint<br/>/fmu/vehicle_command (仅176/400/21)"| AGENT["MicroXRCEAgent<br/>UDP:8888 (SITL) / UART 460800 (6C-SIH)"]
    AGENT <-->|"uXRCE-DDS (HDLC+CRC16)"| PX4["PX4 v1.15.4<br/>SITL 或 真实 Pixhawk 6C (STM32H7 SIH)"]
    PX4 -->|"/fmu/out/* (local_pos, status, failsafe, timesync)"| AGENT
    AGENT --> GW
    AGENT --> MF
    PX4 -.->|"USB-C MAVLink (仅观察)"| QGC["QGroundControl"]
```

---

## 演示视频

- **状态**：待录制（见 [`videos/README.md`](videos/README.md) 占位说明，计划在树莓派 4B 上车后录制 60~90 秒桌面一镜到底视频）。

---

## 快速复现

### 环境版本（本机实测核对）
- OS：`Ubuntu 22.04.5 LTS`（Linux `6.8.0-149-generic`）
- 编译器 / Python：`g++ 11.4.0`、`Python 3.10.12`（依赖 `matplotlib`、`numpy`）
- 中间件与飞控：`ROS 2 Humble`、`PX4-Autopilot v1.15.4`、`px4_msgs 2.0.1`、`Micro-XRCE-DDS-Agent`、`OpenCV 4.5.4`、`GoogleTest`

### 本机实跑验证命令
```bash
# 1. 从 results/ 原始数据重新生成 summary.csv、图表（docs/figures/）与汇总表（docs/tables/）
make report

# 2. 运行仓库完整性、数据源追溯、边界隔离与禁用词检查
make check

# 3. 离线编译冻结网关并运行 9 项 GoogleTest 单元测试（不依赖 PX4 / Gazebo / 硬件）
make test
```

*(需要与 `px4_msgs` 一同编译完整 ROS 2 节点时，将 `gateway/`、`perception/`、`mission_follow/` 放入含 `px4_msgs` 的 ROS 2 工作空间执行 `colcon build --packages-select gateway perception mission_follow`。)*

---

## 设计要点

- **心跳与设定值分离**（[`ADR-0001`](docs/adr/0001-heartbeat-setpoint-separation.md)）：网关以独立 20 Hz 定时器分离管理 `OffboardControlMode` 心跳与 `TrajectorySetpoint` 设定值。上游停发时保持心跳并平稳退回 `HOLD`；让权或确认降落后两者同步立即停发。
- **三层运行门控**（[`ADR-0002`](docs/adr/0002-three-tier-modes.md)）：`preview`（默认，仅校验不输出）、`shadow`（影子审计，零控制输出）与 `Live`（正式执行）相互隔离。参数回调硬禁止在空中直接切离 `Live`，须先降落。
- **规则 R1–R8 与集中式命令白名单**（[`docs/rules.md`](docs/rules.md)、[`ADR-0005`](docs/adr/0005-default-deny-command-whitelist.md)）：源码实际实现 `R1`（NaN/Inf）、`R2`（3D 围栏）、`R3`（速度/跳变）、`R4`（时间戳新鲜与单调）、`R5`（上游超时）、`R6`（飞控反馈超时）、`R7`（飞控保护/低电）与 `R8`（人工接管），无虚构 R9。所有下游命令经 `authorize_px4_command()` 默认拒绝，第一版仅放行 `176 / 400 / 21` 三条内部操作。
- **统一 9 态状态机**（[`docs/state_machine.md`](docs/state_machine.md)）：`IDLE → PRESTREAM → WAIT_ARM → TAKEOFF → HOLD ↔ MISSION → LANDING → IDLE` 并配合 `RELEASED` 与 `FAULT(FaultType, FaultAction)` 收口异常路径。任何命令回执 `ACCEPTED` 不替代 `VehicleStatus` 真实状态确认。
- **人工接管锁存与故障不自动复飞**（[`ADR-0003`](docs/adr/0003-manual-takeover-latch.md)、[`ADR-0004`](docs/adr/0004-no-auto-resume-after-recovery.md)）：退出 Offboard 立刻进入 `RELEASED` 锁存停发，启动时若已解锁亦拒绝抢权。无论 R5 退回 `HOLD` 还是 R6/R7 进 `FAULT`，链路恢复后均不自动恢复任务，必须显式重新使能或落地复位。

---

## 验证结果

> 离线单元测试：`make test` 运行 9/9 GoogleTest 用例全部通过（覆盖生命周期、防抢权、非法输入不刷计时、命令白名单、过期应答、空中禁切模式、起飞超时移交降落与无 `VehicleLandDetected` 兼容）。

### 1. 真实 Pixhawk 6C-SIH 典型运行状态与高度时间线（`F2_timeline.png`）
![F2 时间线](docs/figures/F2_timeline.png)
- **样本量与环境**：`n = 5,856` 遥测帧，真实 `Pixhawk 6C (PX4 v1.15.4 SIH)` + `CH340 @ 460800 bps`
- **生成命令**：`make report`（`python3 tools/analyze.py`）
- **数据文件**：`results/stage3_hil/hil_real_6c_flight_trace.csv`、`results/stage3_hil/hil_gateway.log`

### 2. 故障检测时间分布（`F3_detect.png`，仅含 `N ≥ 10` 项）
![F3 检测时间](docs/figures/F3_detect.png)
- **样本量与环境**：SITL 与 6C-SIH 的 `R1–R4` 各 `N = 10`；SITL `F1/R5` 逐点 `N = 10`（其余 `N < 10` 项已按规则输出警告并跳过）
- **生成命令**：`make report`
- **数据文件**：`results/stage3_hil/stage3_sitl_faults_summary.json`、`results/stage3_hil/stage3_6c_hil_summary.json`、`results/stage3_hil/sitl_n10_gateway.log`

### 3. 校验拒绝统计（`F5_reject.png`）
![F5 拒绝统计](docs/figures/F5_reject.png)
- **样本量与环境**：SITL 40 条 + 6C-SIH 81 条非法输入（全部 100% 拒绝）
- **生成命令**：`make report`
- **数据文件**：`results/stage3_hil/sitl_n10_gateway.log`、`results/stage3_hil/hil_gateway.log`、`results/stage3_hil/hil_r1r2_gateway.log`

### 4. 上游指令停发前后位置与目标曲线（`F7_hold.png`）
![F7 停发退回 HOLD](docs/figures/F7_hold.png)
- **样本量与环境**：`n = 1,286` 遥测帧，真实 `Pixhawk 6C-SIH`（`T1_HIL` 跟随 `0.449 m` + `T2_HIL` 遮挡触发 R5 `1014.5 ms`）
- **生成命令**：`make report`
- **数据文件**：`results/stage3_hil/hil_real_6c_flight_trace.csv`、`results/stage3_hil/hil_mission_follow.log`、`results/stage3_hil/hil_gateway.log`

### 5. SITL vs 6C-SIH 中位检测时间对比（`F8_sitl_vs_sih.png`，仅双侧 `N ≥ 10`）
![F8 SITL vs 6C-SIH](docs/figures/F8_sitl_vs_sih.png)
- **样本量与环境**：`R1–R4` 双侧均 `N = 10`（SITL UDP vs 6C-SIH 460800 串口）；`F1/R5`（6C-SIH `N=5`）等不足 `N=10` 项已跳过
- **生成命令**：`make report`
- **数据文件**：`results/stage3_hil/stage3_sitl_faults_summary.json`、`results/stage3_hil/stage3_6c_hil_summary.json`

### 6. Linux ↔ 飞控 uXRCE-DDS 通信链路对比（`F9_uart_comms.png`）
![F9 通信链路对比](docs/figures/F9_uart_comms.png)
- **样本量与环境**：60 s 连续实测——SITL UDP (`N = 5,726` 帧 / `N = 283` timesync)、6C 空闲态 (`N = 2,716` 帧 / `N = 97` timesync，RTT P50 `32.28 ms`、14 次 `~1005 ms` 阻塞)、6C 飞行态 20 Hz 下行 (`N = 4,973` 帧，0 卡顿，Max `28.00 ms`)
- **生成命令**：`make report`
- **数据文件**：`results/stage3_hil/sitl_udp_8888_lpos_dt.csv`、`results/stage3_hil/6c_ch340_460800_lpos_dt.csv`、`results/stage3_hil/6c_ch340_460800_timesync.csv`、`results/stage3_hil/hil_real_6c_flight_trace.csv`

### 7. 历史阶段实测图归档（真机 6C 首次起降闭环 & SITL ULog 轨迹精度）
![真机 6C H3 自主起降闭环曲线](docs/figures/legacy/h3_real_6c_flight_plot.png)
- **样本量与环境**：`n = 1,868` 遥测帧，真实 `Pixhawk 6C-SIH`（`IDLE → PRESTREAM → WAIT_ARM → TAKEOFF 2.52m → HOLD → LANDING → IDLE`，0 故障）
- **数据文件**：`results/h3_6c_sih_live/gateway_h3_visual_demo.log`、`results/h3_6c_sih_live/recorder.log`

![SITL ULog 飞行轨迹分析](docs/figures/legacy/flight_trajectory_analysis.png)
![SITL ULog 水平跟踪误差](docs/figures/legacy/flight_tracking_error_xy.png)
- **样本量与环境**：SITL `gz_x500` 单次 43.4 s Offboard 轨迹分析（稳态高度 RMSE `0.082 m`、水平 XY RMSE `0.065 m`，人工接管 40 ms 切 `AUTO_LAND`；另附交互式离线系统架构图 [`docs/full_system_vision_hil_architecture.html`](docs/full_system_vision_hil_architecture.html)）
- **生成工具与数据源**：`tools/analyze_flight.py` 解析 PX4 ULog（原 `.ulg` 较大未入库，归档图保留在 `docs/figures/legacy/`）

### 缺数据或 `N < 10` 的图表（诚实标「待做」）
- `docs/figures/F4_recover.png`：**待做**（当前恢复时间样本量 `N = 1~2 < 10`，脚本自动跳过）。
- `docs/figures/F6_heartbeat.png`：**待做**（缺少 `/fmu/in/offboard_control_mode` 的 `rosbag2` 实录，脚本自动跳过）。
- `docs/tables/shadow_isolation.md`：**待做**（缺少 Shadow 窗口 `rosbag2` 消息计数，详见 [`docs/tables/shadow_isolation.md`](docs/tables/shadow_isolation.md)）。

---

## 故障表摘要

完整逐项表见 [`docs/fault_table.md`](docs/fault_table.md) 与自动汇总表 [`docs/tables/summary.md`](docs/tables/summary.md)（以下数字均取自对应原始文件）：

| 故障 / 规则 | 环境 | N | 检测中位数 / P95 (ms) | 结果与诚实备注 | 来源文件 |
| :--- | :---: | :---: | :---: | :--- | :--- |
| `F3 / R1 (NaN)` | SITL / 6C-SIH | 10 / 10 | `0.39/0.54` vs `0.47/0.86` | 100% 同步拦截 | `results/stage3_hil/stage3_*_summary.json` |
| `F3 / R2 (围栏)` | SITL / 6C-SIH | 10 / 10 | `0.46/0.64` vs `0.43/0.53` | 100% 同步拦截 | `results/stage3_hil/stage3_*_summary.json` |
| `F3 / R3 (跳变)` | SITL / 6C-SIH | 10 / 10 | `0.37/0.45` vs `0.42/0.47` | 100% 同步拦截 | `results/stage3_hil/stage3_*_summary.json` |
| `F2 / R4 (过期)` | SITL / 6C-SIH | 10 / 10 | `0.42/0.88` vs `0.40/0.58` | 100% 同步拦截 | `results/stage3_hil/stage3_*_summary.json` |
| `F1 / R5 (停发)` | SITL / 6C-SIH | 10 / **5** | `1027.5/1030.8` vs `1003.7/1003.8` | 退回 `HOLD`；6C 侧待补至 N≥10 | `results/stage3_hil/stage3_*_summary.json` |
| `F4 / F6 / F7 / F8` | SITL | **3 / 3 / 3 / 3** | `599.6` / `599.1` / `16.6` / `4394.5` | 全部触发对应保护；均待补至 N≥10 | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| `F9 (串口断链)` | 6C-SIH | **1** | `2698.5` (`timeout=3000ms`) | 网关进 `FAULT`，6C 独立落地 `0.05m` 上锁，`8.01s` 重连；待补至 N≥10 | `results/stage3_hil/stage3_6c_hil_summary.json` |
| `F9 物理拔线 / F10 断电` | 6C-SIH | **1 / 1** | `NA` / `2405.0` | F9 触发 R7 让权并自主落地；F10 恢复计时遇脚本 Bug 标 `ok=false` 待重测 | `results/stage3_hil/manual_f9_f10_*` |

---

## 限制与未做

- **硬件归属说明**：本实验所用 Pixhawk 6C 飞控与配套板卡为借用实验设备，未做永久性固件或参数改动。
- **SITL 与 6C-SIH 差异**：SITL 运行在本机 UDP 回环，无真实串口物理层带宽瓶颈与冷启动耗时；6C-SIH 虽然运行在真实 STM32H7 硬件与真实 UART 链路上，但动力学与传感器仍来自 PX4 内部 SIH 模型且缺少真实电池报文（通过非侵入式脚本模拟）。
- **没有带桨飞行**：全部测试均在桌面无桨仿真或硬件在环条件下完成，不涉及带桨升空与户外抗风验证。
- **MAVLink 仅用于观察**：USB-C MAVLink 接口仅用于 QGroundControl 地面站遥测观察，控制闭环完全通过独立 TELEM2 串口的 uXRCE-DDS 完成。
- **当前未做项清单**：
  1. **待做**：树莓派 4B（`Ubuntu Server 22.04.5`）原生 PL011 硬件串口 `@ 921600 bps` 上车部署与延迟/时钟残差 Before→After 实测；
  2. **待做**：补齐 `F4 / F6 / F7 / F8 / F9 / F10` 及 6C-SIH `F1/R5` 至 `N ≥ 10`，生成 `F4_recover.png`；
  3. **待做**：录制 `rosbag2` 补齐 `F6_heartbeat.png`（`/fmu/in/offboard_control_mode` 间隔直方图）与 `docs/tables/shadow_isolation.md`；
  4. **待做**：DDS QoS 拥塞对照实验、Linux `SCHED_FIFO` + 绑核实时调度压测、30 分钟边缘烤机与 `01–08` 中文运维脚本 / `systemd` 自启；
  5. **待做**：录制 60~90 秒桌面一镜到底演示视频。

---

## 参考与致谢

- **状态机思路参考**：借鉴了 [ZJU-FAST-Lab/Fast-Drone-250](https://github.com/ZJU-FAST-Lab/Fast-Drone-250) 中 `px4ctrl` 的外部控制分段状态机与人工接管思想，**未复制其任何源代码**。
- **核心开源项目与许可证**（均以实际核对的 `LICENSE` 文件为准，详见 [`THIRD_PARTY.md`](THIRD_PARTY.md)）：
  - [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot)（`v1.15.4`，**BSD-3-Clause**）
  - [px4_msgs](https://github.com/PX4/px4_msgs)（`2.0.1`，**BSD-3-Clause**）
  - [px4_ros_com](https://github.com/PX4/px4_ros_com)（`0.1.0`，**BSD-3-Clause**）
  - [Micro-XRCE-DDS-Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent)（**Apache-2.0**）
  - OpenCV 4（**Apache-2.0 AND BSD-3-Clause**）、GoogleTest（**BSD-3-Clause**）
