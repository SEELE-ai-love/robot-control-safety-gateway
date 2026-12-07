# robot-control-safety-gateway

面向机器人控制系统的安全网关与嵌入式上位机通信验证平台（ROS 2 + Raspberry Pi 4B ARM64 + PX4-SIH）。

> **仓库状态说明**：本仓库为阶段性工程归档（非最终版）。所有数值均严格来源于 `results/` 原始日志与 CSV；样本量不足 `N < 10` 的图表（如 `F4_recover.png`）均按规则跳过并在下文诚实标为「待做」，不做估算与合成。

---

## 架构图

```mermaid
flowchart LR
    CAM["GF100 相机 (/dev/camera_gf100)"] --> PERC["perception_node (C++17 ARM64)"]
    PERC -->|"/perception/marker"| MF["mission_follow_node (C++17)"]
    OPS["上游业务服务 Trigger"] --> GW
    MF -->|"/gateway/cmd"| GW["gateway_cmd_whitelist (冻结 v1.0, Core 3 SCHED_FIFO)"]
    GW -->|"20Hz 心跳 + 设定值 + 白名单指令(176/400/21)"| AGENT["MicroXRCEAgent (UDP / PL011 921600)"]
    AGENT <-->|"uXRCE-DDS (HDLC + CRC16)"| PX4["PX4 v1.15.4 (SITL / Pixhawk 6C-SIH)"]
    PX4 -->|"local_pos / status / failsafe / timesync"| AGENT
    AGENT --> GW
    AGENT --> MF
    PX4 -.->|"USB-C MAVLink (仅观察)"| QGC["QGroundControl"]
```

---

## 演示视频

- **状态**：待录制（见 [`videos/README.md`](videos/README.md) 占位说明，计划录制树莓派 4B + Pixhawk 6C + GF100 桌面一镜到底演示视频）。

---

## 快速复现

### 环境版本（双平台实测核对）
- **x86_64 开发与 SITL/CH340 基准平台**：`Ubuntu 22.04.5 LTS`（Linux `6.8.0-149-generic`）、`g++ 11.4.0`、`Python 3.10.12`、`ROS 2 Humble`、`PX4-Autopilot v1.15.4`、`px4_msgs 2.0.1`、`OpenCV 4.5.4`、`GoogleTest`
- **ARM64 机载上位机平台（Raspberry Pi 4B 4GB）**：`Ubuntu 22.04.5 LTS aarch64`（Linux `5.15.0-1061-raspi SMP PREEMPT`）、原生 PL011 硬件串口 `/dev/ttyAMA0 @ 921600 bps`（已通过 `dtoverlay=disable-bt` 禁用蓝牙并释放串口控制台）、GF100 摄像头 udev 固定节点 `/dev/camera_gf100`、实时调度权限 `/etc/security/limits.d/99-realtime-uav.conf`、`Micro-XRCE-DDS-Agent v2.4.2`（离线链接系统 Fast-DDS）

### 本机实跑验证命令
```bash
# 1. 从 results/ 原始数据重新生成 summary.csv、图表（docs/figures/）与汇总表（docs/tables/）
make report

# 2. 运行仓库完整性、数据源追溯、边界隔离与禁用词检查
make check

# 3. 离线编译冻结网关并运行 9 项 GoogleTest 单元测试（x86_64 与 ARM64 均 9/9 PASS）
make test
```

### 树莓派 4B 机载中文运维脚本与 `systemd` 服务链
见 [`scripts/ops/`](scripts/ops/)（`01_check_serial.sh` ~ `08_setup_systemd.sh`）：
- `01_check_serial.sh`：PL011 硬件串口、HDLC `0x7E` 帧头探测、`/dev/camera_gf100` 与 `vcgencmd` 供电/温控自检
- `02_install_agent.sh` / `03_start_agent.sh` / `04_check_topics.sh`：Agent 离线编译、921600 串口桥接与 `/fmu/out/*` 频率/RTT 诊断
- `05_start_gateway.sh` / `06_start_vision.sh` / `07_monitor.sh`：默认安全 `shadow` 网关（支持 `RT_PIN=1` 绑核 + `SCHED_FIFO`）、GF100 视觉跟随链路与终端监控看板
- `08_setup_systemd.sh`：注册并通过 `systemd-analyze verify` 校验的三级依赖服务链 `uav-agent.service` → `uav-gateway.service (CPUAffinity=3, SCHED_FIFO 80)` → `uav-vision.service (CPUAffinity=0 1)`

---

## 设计要点

- **心跳与设定值分离**（[`ADR-0001`](docs/adr/0001-heartbeat-setpoint-separation.md)）：网关以独立 20 Hz 定时器分离管理 `OffboardControlMode` 心跳与 `TrajectorySetpoint` 设定值。上游停发时保持心跳并平稳退回 `HOLD`；让权或确认降落后两者同步立即停发。
- **三层运行门控与 Shadow 零输出隔离**（[`ADR-0002`](docs/adr/0002-three-tier-modes.md)、[`docs/tables/shadow_isolation.md`](docs/tables/shadow_isolation.md)）：`preview`、`shadow`（已在树莓派 4B + 真机 6C 经 `rosbag2` 实证 `/gateway/cmd = 53` 条输入下 `/fmu/in/*` 严格为 `0 / 0 / 0`）与 `Live` 严格隔离，空中硬禁止切离 `Live`。
- **规则 R1–R8 与集中式命令白名单**（[`docs/rules.md`](docs/rules.md)、[`ADR-0005`](docs/adr/0005-default-deny-command-whitelist.md)）：源码实际实现 `R1`（NaN/Inf）、`R2`（3D 围栏）、`R3`（速度/跳变）、`R4`（时间戳新鲜与单调）、`R5`（上游超时）、`R6`（飞控反馈超时）、`R7`（飞控保护/低电）与 `R8`（人工接管），无虚构 R9。所有下游命令经 `authorize_px4_command()` 默认拒绝，第一版仅放行 `176 / 400 / 21` 三条内部操作。
- **统一 9 态状态机**（[`docs/state_machine.md`](docs/state_machine.md)）：`IDLE → PRESTREAM → WAIT_ARM → TAKEOFF → HOLD ↔ MISSION → LANDING → IDLE` 并配合 `RELEASED` 与 `FAULT(FaultType, FaultAction)` 收口异常路径。任何命令回执 `ACCEPTED` 不替代 `VehicleStatus` 真实状态确认。
- **人工接管锁存与故障不自动复飞**（[`ADR-0003`](docs/adr/0003-manual-takeover-latch.md)、[`ADR-0004`](docs/adr/0004-no-auto-resume-after-recovery.md)）：退出 Offboard 立刻进入 `RELEASED` 锁存停发；无论 R5 退回 `HOLD` 还是 R6/R7 进 `FAULT`，链路恢复后均不自动恢复任务，必须显式重新使能或落地复位。

---

## 验证结果

> 离线单元测试：`make test` 在 **x86_64** 与 **Raspberry Pi 4B ARM64** 上均运行 9/9 GoogleTest 全部通过（`gateway/` 全程冻结未修改）。

### 1. Linux ↔ 飞控 uXRCE-DDS 通信链路优化（`F9_uart_comms.png`，Before → After 实测）
![F9 通信链路对比](docs/figures/F9_uart_comms.png)
- **Before（VMware + CH340 USB-TTL `@ 460800 bps`）**：60 s 实测 `vehicle_local_position` 空闲态降至 `45.28 Hz`、出现 `14` 次 `~1005 ms` 阻塞、`timesync` RTT P50 = `32.28 ms` / Max = `59.66 ms`、时钟偏移残差 P50 = `11.87 ms`（`results/stage3_hil/6c_ch340_460800_summary.json`）。
- **After（树莓派 4B 原生 PL011 `/dev/ttyAMA0 @ 921600 bps`）**：60 s 实测 `vehicle_local_position` 恢复满频 **`97.57 Hz`**（飞行态 **`100.0 Hz`**）、**`0` 次 `>200 ms` 卡顿**（空闲 Max `15.40 ms`）、`timesync` RTT 降至 **P50 = `5.58 ms` / Max = `8.67 ms`（降幅 5.8× / 6.9×）**、时钟偏移残差降至 **P50 = `3.52 ms` / Max = `4.49 ms`（降幅 3.4× / 6.0×）**（`results/stage4_pi4b/pi4b_pl011_921600_summary.json`）。
- **生成命令**：`make report`（`python3 tools/analyze.py`）

### 2. 树莓派 4B 嵌入式实时性与边缘稳定性（`F10_pi4b_qos_rt_soak.png`）
![F10 树莓派4B QoS与实时调度及烤机](docs/figures/F10_pi4b_qos_rt_soak.png)
- **Fast-DDS QoS 对照**（`results/stage4_pi4b/qos_experiment_summary.json`）：
  - Q1 真机 6C 订阅兼容：`RELIABLE` 接收 **`0` 条**（触发 Fast-DDS `RELIABILITY` 不兼容告警）vs `BEST_EFFORT` 接收 **`501` 条（`100.04 Hz`）**；
  - Q2 拥塞积压（50 Hz 发 / 35 ms 慢消费）：`RELIABLE + KEEP_LAST(50)` 端到端年龄累积至 **P50 = `988.16 ms` / Max = `1220.68 ms`**（`200/229` 条超 500 ms R4 TTL），而 `BEST_EFFORT + KEEP_LAST(1)` 稳定在 **P50 = `10.78 ms` / Max = `20.82 ms`**（`0` 次超限，**中位年龄降低 91.7×**）。
- **Linux 20 Hz 实时调度压测**（`results/stage4_pi4b/rt_sched_summary.json`，C POSIX `clock_nanosleep(TIMER_ABSTIME)`，每组 `N = 600` 拍，施加 `stress-ng --cpu 4 --cpu-load 95 --vm 1 --vm-bytes 128M`）：
  - 默认 `CFS (SCHED_OTHER)` 满载唤醒抖动 `P99 = 341.81 µs`、**`Max = 59.95 ms`（超过 50 ms 控制周期导致丢拍，5 次 >1 ms）**；
  - 调优 **`SCHED_FIFO(80) + taskset -c 3 + mlockall`** 满载唤醒抖动 **`P50 = 41.90 µs` / `P99 = 130.57 µs` / `Max = 148.52 µs (0.149 ms)`**，**`0` 次 >1 ms（最坏抖动降低 403.6×）**。
- **树莓派 4B 全栈连续烤机（`300 s`，`150` 采样点）**（`results/stage4_pi4b/pi4b_soak_summary.json`）：同时运行 `MicroXRCEAgent @ 921600` + 冻结网关 + GF100 `perception_node` + `mission_follow_node`，温度稳定在 **`56.4~59.9°C`**、`throttled = 0x0`（零欠压零降频）、总 CPU 均值 **`42.2%`**、内存仅波动 `+4.1 MB`、6C 遥测 **`99.28 Hz`**、GF100 相机 **`30.00 fps`（处理均值 `7.26 ms`，累计 `0` 丢帧）**。

### 3. Offboard 20 Hz 心跳间隔实录（`F6_heartbeat.png`，`rosbag2` 实测）
![F6 心跳间隔分布](docs/figures/F6_heartbeat.png)
- **样本量与环境**：树莓派 4B + 真机 Pixhawk 6C（`PL011 @ 921600`）完整 `TAKEOFF → HOLD → MISSION` 飞行段 `rosbag2` 实录，共 `765` 条 `/fmu/in/offboard_control_mode`（`N = 764` 个连续间隔）。
- **核心指标**：平均频率 **`20.00 Hz`**，`min = 48.60 ms`、`P50 = 50.01 ms`、`P95 = 50.44 ms`、`P99 = 50.69 ms`、`max = 51.55 ms`，**`0` 次 `>100 ms`**（最大偏差仅 `1.55 ms`）。
- **数据文件**：`results/stage4_pi4b/f6_offboard_heartbeat_dt.csv`、`results/stage4_pi4b/f6_bag_info.txt`、`results/stage4_pi4b/stage4_pi4b_6c_summary.json`

### 4. Shadow 模式输出隔离统计（[`docs/tables/shadow_isolation.md`](docs/tables/shadow_isolation.md)，`rosbag2` 实测通过）
- 在 `mode=shadow` 下向 `/gateway/cmd` 发送 `50` 条合法目标 + `3` 条非法目标并尝试调用 `/gateway/request_takeoff`：`rosbag2` 实录 `/gateway/cmd = 53` 条（日志 `shadow = 50` 条、`reject = {R1:1, R2:1, R4:1}`、起飞服务被拒），而 `/fmu/in/trajectory_setpoint = 0`、`/fmu/in/offboard_control_mode = 0`、`/fmu/in/vehicle_command = 0`（`results/stage4_pi4b/shadow_isolation_summary.json`、`shadow_bag_info.txt`）。

### 5. 故障检测时间分布、校验拒绝与多平台对比（`F3_detect.png`、`F5_reject.png`、`F8_sitl_vs_sih.png`）
![F3 检测时间](docs/figures/F3_detect.png)
![F5 拒绝统计](docs/figures/F5_reject.png)
![F8 SITL vs 6C-SIH](docs/figures/F8_sitl_vs_sih.png)
- **样本量与环境**：SITL x86、6C-CH340 x86 与 树莓派 4B 6C-PL011 的 `R1–R4` 均达 `N = 10`（全部 100% 同步拦截，`< 1.3 ms`）；`F1/R5` 在 SITL 与 **树莓派 4B 真机 6C-PL011** 上均达 `N = 10`（`P50 = 1027.5 ms` vs **`1035.8 ms`**，`Max = 1045.3 ms`）；`F4/F6/F7/F8/F9` 因 `N < 10` 按规则跳过。
- **数据文件**：`results/stage3_hil/stage3_*_summary.json`、`results/stage3_hil/sitl_n10_gateway.log`、`results/stage4_pi4b/stage4_pi4b_6c_summary.json`、`results/stage4_pi4b/pi4b_live_gateway.log`

### 6. 典型运行时间线与 R5 上游停发退回 HOLD（`F2_timeline.png`、`F7_hold.png`）
![F2 时间线](docs/figures/F2_timeline.png)
![F7 停发退回 HOLD](docs/figures/F7_hold.png)
- **样本量与环境**：真实 `Pixhawk 6C-SIH` 全流程 `n = 5,856` 遥测帧（`T1_HIL` 跟随 `0.449 m` + `T2_HIL` 遮挡触发 R5 `1014.5 ms` + `F9` 断链双层保护）。
- **数据文件**：`results/stage3_hil/hil_real_6c_flight_trace.csv`、`results/stage3_hil/hil_mission_follow.log`、`results/stage3_hil/hil_gateway.log`

### 7. 历史阶段实测图归档（真机 6C 首次起降闭环 & SITL ULog 轨迹精度）
![真机 6C H3 自主起降闭环曲线](docs/figures/legacy/h3_real_6c_flight_plot.png)
![SITL ULog 飞行轨迹分析](docs/figures/legacy/flight_trajectory_analysis.png)
![SITL ULog 水平跟踪误差](docs/figures/legacy/flight_tracking_error_xy.png)
- 另附交互式离线系统架构图 [`docs/full_system_vision_hil_architecture.html`](docs/full_system_vision_hil_architecture.html)。

### 仍缺足够样本量的图表（诚实标「待做」）
- `docs/figures/F4_recover.png`：**待做**（恢复时间样本量当前仅 `N = 1~2 < 10`，脚本自动输出警告并跳过）。

---

## 故障表摘要

完整逐项表见 [`docs/fault_table.md`](docs/fault_table.md) 与自动汇总表 [`docs/tables/summary.md`](docs/tables/summary.md)：

| 故障 / 规则 | 环境 | N | 检测中位数 / P95 (ms) | 结果与诚实备注 | 来源文件 |
| :--- | :---: | :---: | :---: | :--- | :--- |
| `F3 / R1 (NaN)` | SITL / 6C-x86 / **6C-Pi4B** | 10 / 10 / **10** | `0.39/0.54` / `0.47/0.86` / **`0.81/0.97`** | 100% 同步拦截 | `results/stage3_hil/*`, `results/stage4_pi4b/stage4_pi4b_6c_summary.json` |
| `F3 / R2 (围栏)` | SITL / 6C-x86 / **6C-Pi4B** | 10 / 10 / **10** | `0.46/0.64` / `0.43/0.53` / **`0.84/1.05`** | 100% 同步拦截 | `results/stage3_hil/*`, `results/stage4_pi4b/stage4_pi4b_6c_summary.json` |
| `F3 / R3 (跳变)` | SITL / 6C-x86 / **6C-Pi4B** | 10 / 10 / **10** | `0.37/0.45` / `0.42/0.47` / **`0.84/1.10`** | 100% 同步拦截 | `results/stage3_hil/*`, `results/stage4_pi4b/stage4_pi4b_6c_summary.json` |
| `F2 / R4 (过期)` | SITL / 6C-x86 / **6C-Pi4B** | 10 / 10 / **10** | `0.42/0.88` / `0.40/0.58` / **`0.84/1.08`** | 100% 同步拦截 | `results/stage3_hil/*`, `results/stage4_pi4b/stage4_pi4b_6c_summary.json` |
| `F1 / R5 (停发)` | SITL / **6C-Pi4B** | 10 / **10** | `1027.5/1030.8` vs **`1035.8/1045.2`** | 双侧均达 `N=10`，100% 退回 `HOLD` | `results/stage3_hil/sitl_n10_gateway.log`, `results/stage4_pi4b/pi4b_live_gateway.log` |
| `F4 / F6 / F7 / F8` | SITL | **3 / 3 / 3 / 3** | `599.6` / `599.1` / `16.6` / `4394.5` | 全部触发对应保护；均待补至 N≥10 | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| `F9 (串口断链)` | 6C-CH340 | **1** | `2698.5` (`timeout=3000ms`) | 网关进 `FAULT`，6C 独立落地 `0.05m` 上锁，`8.01s` 重连；待补至 N≥10 | `results/stage3_hil/stage3_6c_hil_summary.json` |
| `F9 物理拔线 / F10 断电` | 6C-CH340 | **1 / 1** | `NA` / `2405.0` | F9 触发 R7 让权并自主落地；F10 恢复计时遇脚本 Bug 标 `ok=false` 待重测 | `results/stage3_hil/manual_f9_f10_*` |

---

## 限制与未做

- **硬件归属说明**：本实验所用 Pixhawk 6C 飞控与配套板卡为借用实验设备，未做永久性固件改动。
- **SITL 与 6C-SIH 差异**：SITL 运行在本机 UDP 回环；6C-SIH 运行在真实 STM32H7 硬件与真实 PL011/UART 物理链路上，但动力学与传感器来自 PX4 内部 SIH 模型且电池报文通过非侵入式 `sih_battery_shim.py` 模拟。
- **没有带桨飞行**：全部测试均在桌面无桨仿真或硬件在环条件下完成，不涉及带桨升空与户外抗风验证。
- **MAVLink 仅用于观察**：USB-C MAVLink 接口仅用于 QGroundControl 地面站遥测观察，控制闭环完全通过独立 TELEM2 串口的 uXRCE-DDS 完成。
- **当前仍未做项清单**：
  1. **待做**：补齐 `F4 / F6 / F7 / F8 / F9 / F10` 恢复样本至 `N ≥ 10`，生成 `F4_recover.png`；
  2. **待做**：将树莓派 4B 全栈烤机时长由当前 5 分钟（`300 s`）扩展至 30 分钟长时烤机（`scripts/run_pi4b_soak.py --duration-s 1800`）；
  3. **待做**：录制 60~90 秒桌面一镜到底演示视频。

---

## 参考与致谢

- **状态机思路参考**：借鉴了 [ZJU-FAST-Lab/Fast-Drone-250](https://github.com/ZJU-FAST-Lab/Fast-Drone-250) 中 `px4ctrl` 的外部控制分段状态机与人工接管思想，**未复制其任何源代码**。
- **核心开源项目与许可证**（均以实际核对的 `LICENSE` 文件为准，详见 [`THIRD_PARTY.md`](THIRD_PARTY.md)）：
  - [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot)（`v1.15.4`，**BSD-3-Clause**）
  - [px4_msgs](https://github.com/PX4/px4_msgs)（`2.0.1`，**BSD-3-Clause**）
  - [px4_ros_com](https://github.com/PX4/px4_ros_com)（`0.1.0`，**BSD-3-Clause**）
  - [Micro-XRCE-DDS-Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent)（**Apache-2.0**）
  - OpenCV 4（**Apache-2.0 AND BSD-3-Clause**）、GoogleTest（**BSD-3-Clause**）
