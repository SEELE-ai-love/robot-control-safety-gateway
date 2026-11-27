# 测试与故障验证报告

> 本报告全部数据由 `python3 tools/analyze.py` 从 `results/` 原始日志与 CSV 统计产出；每个数字后均以括号注明原始文件路径，未达 `N ≥ 10` 或缺 `rosbag2` 的图表均如实跳过并标为「待做」。

## 1. 测试方法与时钟定义

### 1.1 检测时间与恢复时间定义
- **检测时间（`detect_ms`）** = 第一条对应故障响应日志的时间戳 − 注入动作执行前一刻时间戳 `t_inject_epoch`。
  - 对于自动注入脚本中的 `R1–R4`、`F4/F6/F7/F8/F9`：`t_inject` 与日志收集线程读取到对应日志行的时刻均取自**同一台 Ubuntu 机器的 `time.monotonic()` 系统时钟**，消除了跨机时钟偏差；
  - 对于 `results/stage3_hil/sitl_n10_gateway.log` 中逐点提取的 `F1/R5`：`detect_ms = (t_ros(state MISSION -> HOLD: R5) - t_ros(last accept)) × 1000`，两个时间戳均取自同一网关节点的 ROS 2 系统时钟。
- **恢复时间（`recover_ms`）** = 回到指定目标状态（如 `IDLE` 或重连恢复遥测）的日志时间戳 − 注入/插回时间戳（同一台机器系统时钟）。

### 1.2 实验环境
- **上位机操作系统**：`Ubuntu 22.04.5 LTS`（Linux `6.8.0-149-generic`，VMware 虚拟机），`g++ 11.4.0`，`Python 3.10.12`，`ROS 2 Humble`。
- **SITL 环境**：本机 `Gazebo (gz_x500)` + `PX4-Autopilot v1.15.4` + `MicroXRCEAgent udp4 -p 8888`。
- **硬件在环环境（6C-SIH）**：真实 `Pixhawk 6C`（STM32H7，自编译 `PX4 v1.15.4`，`SYS_HITL=2` SIH 内部动力学）通过 `CH340 USB-TTL`（3 线无 5V）接 TELEM2 `/dev/ttyUSB0 @ 460800 bps`；因 PX4 v1.15.4 `rcS` 在 `SYS_HITL>0` 时跳过 `battery_status`，使用非侵入式 `scripts/sih_battery_shim.py` 注入 2 Hz 模拟电池报文，未改动任何飞控参数与 `gateway/` 源码。
- **传感器输入**：真实 `GF100` USB 相机（`0bda:1376`，已标定 `RMS = 0.6625 px`，见 `perception/config/gf100_intrinsics.yaml`）用于实拍帧率与测距验证；闭环 T1–T4 重复性测试使用离线合成 ArUco MJPG 视频流输入 `perception_node`。

---

## 2. 样本量与生成图表总览

完整数据表见自动生成的 [`docs/tables/summary.md`](tables/summary.md) 与 [`results/summary.csv`](../results/summary.csv)。

| 图表 / 表格 | 当前状态 | 样本量与环境 | 数据源 |
| :--- | :---: | :--- | :--- |
| `docs/figures/F2_timeline.png` | **已生成** | 6C-SIH 单次全流程 `5,856` 遥测帧 | `results/stage3_hil/hil_real_6c_flight_trace.csv` + `hil_gateway.log` |
| `docs/figures/F3_detect.png` | **已生成（仅 N≥10 项）** | SITL & 6C-SIH `R1–R4` 各 `N=10`；SITL `F1/R5` `N=10`；其余 `N<10` 已跳过 | `results/stage3_hil/stage3_*_summary.json` + `sitl_n10_gateway.log` |
| `docs/figures/F4_recover.png` | **待做（已跳过）** | 仅 `results/sitl_f1_f8_2rounds/` 含 `N=1~2 < 10` | `results/sitl_f1_f8_2rounds/results_remaining.json` |
| `docs/figures/F5_reject.png` | **已生成** | SITL `40` 条 + 6C-SIH `81` 条非法输入（100% 拒绝） | `sitl_n10_gateway.log`、`hil_gateway.log`、`hil_r1r2_gateway.log` |
| `docs/figures/F6_heartbeat.png` | **待做（已跳过）** | 缺少 `/fmu/in/offboard_control_mode` 的 `rosbag2` 实录 | 待补录 rosbag2 |
| `docs/figures/F7_hold.png` | **已生成** | 6C-SIH `T1+T2` 窗口 `1,286` 遥测帧 | `hil_real_6c_flight_trace.csv` + `hil_mission_follow.log` + `hil_gateway.log` |
| `docs/figures/F8_sitl_vs_sih.png` | **已生成（仅双侧 N≥10）** | `R1–R4` 双侧均 `N=10`；`F1/R5`（6C-SIH `N=5`）等已按规则跳过 | `stage3_sitl_faults_summary.json` + `stage3_6c_hil_summary.json` |
| `docs/figures/F9_uart_comms.png` | **已生成** | 60 s 连续采样：SITL `N=5,726` / 6C 空闲 `N=2,716` / 6C 飞行 `N=4,973` | `sitl_udp_8888_*.csv` + `6c_ch340_460800_*.csv` + `hil_real_6c_flight_trace.csv` |
| `docs/tables/shadow_isolation.md` | **待做（已标注）** | 缺少 Shadow 模式 `rosbag2` 实录 | 仅源码与单元测试确认 |

---

## 3. 核心实测结果

### 3.1 状态时间线与 R5 上游停发保护
![F2 时间线](figures/F2_timeline.png)
![F7 停发进 HOLD](figures/F7_hold.png)

### 3.2 故障检测时间与校验拒绝统计（仅 N≥10 项）
![F3 检测时间](figures/F3_detect.png)
![F5 拒绝统计](figures/F5_reject.png)
![F8 SITL vs 6C-SIH](figures/F8_sitl_vs_sih.png)

### 3.3 Linux ↔ 飞控 uXRCE-DDS 通信链路实测（SITL UDP vs 6C CH340 460800）
![F9 通信链路对比](figures/F9_uart_comms.png)

- **时钟同步 RTT**（`results/stage3_hil/6c_ch340_460800_summary.json`）：CH340 `460800` 下 `N=97` 采样实测 RTT P50 = **`32.281 ms`**、P95 = **`56.693 ms`**、Max = **`59.660 ms`**，时钟偏移残差 `|observed - estimated|` P50 = **`11.868 ms`**；SITL UDP (`N=283`) 回环 RTT 为 `0.000 ms`（`results/stage3_hil/sitl_udp_8888_summary.json`）。
- **串口拥塞与频率折半**：仅 5 个核心 `/fmu/out/*` 话题在 SITL UDP 下估算载荷即达 **`38.77 KB/s`**（`95.44 Hz`，`sitl_udp_8888_summary.json`），逼近 UART 8N1 `@ 460800 bps` 理论上限（`46.08 KB/s`，含 HDLC 帧头与 CRC-16 开销后有效载荷更低），导致真机 6C 空闲态 `vehicle_local_position` 降至 **`45.28 Hz`**（`6c_ch340_460800_summary.json`）。
- **源码级发现 1（空闲 1 s 周期阻塞）**：空闲无 `/fmu/in/*` 下行时，60 s 内出现 **`14` 次 `~1005 ms`** 同步阻塞（`6c_ch340_460800_summary.json`），对应 PX4 v1.15.4 `uxrce_dds_client.cpp:609-621` 的同步 `uxr_ping_agent_session(1000ms)`；激活网关 20 Hz Offboard 下行后，连续 **`4,973` 帧 `>200 ms` 卡顿归零**，最大间隔降至 **`28.00 ms`**（`hil_real_6c_flight_trace.csv`）。
- **源码级发现 2（初始同步死锁）**：若 Agent 在初始 `while (_synchronize_timestamps)`（`uxrce_dds_client.cpp:495`）收敛前退出，6C 会卡死在 1 Hz 发送 `0x0E TIMESTAMP` HDLC 帧；`scripts/unstick_6c_sync.py` 经 CRC-16/IBM 组装 `0x0F TIMESTAMP_REPLY` 回包可在 `3.08–4.74 s` 内无重启恢复重连。

---

## 4. 失败、异常与不完美运行如实记录
1. **物理 F9 首次运行失败（起飞超时）**：因 QGC 虚拟摇杆同时连接且飞控残留于 `Offboard` 态，导致 `TAKEOFF -> FAULT (TAKEOFF_TIMEOUT)`（由网关安全移交 `HANDOFF_LAND` 着陆上锁，后经关闭 QGC 与 6C 重启解决）。
2. **物理 F9 第二次单线拔除（`results/stage3_hil/manual_f9_f10_gateway.log`）**：拔除 Linux→6C TX 单线后，6C 约 `0.5 s` 触发 `PX4_FAILSAFE` 并通过仍连通的 RX 线报回网关进入 `FAULT(R7)`，6C 自主着陆至 `z=-0.043 m` 并上锁，插回 `2.03 s` 重连；因人为先拔线后按回车，计时脚本错过起始行记为 `NA`。
3. **物理 F10 断电重启（`results/stage3_hil/manual_f9_f10_summary.txt`）**：断电检出 `2405 ms` 有效，但原脚本用 `tail -n 2` 误匹配断电前旧行导致恢复时间打印 `2.41 s` 失真，已在 `results/summary.csv` 中显式标记 `ok=false` 剔除，并已修复脚本待复测。
4. **VMware USB 热拔出崩溃**：直接热拔出高速通信中的 CH340 USB 接头曾引发 Windows VMware `vmx Exception 0xc0000005` 闪退，印证虚拟机 USB 串口直通不适合作为生产级热插拔载体。

---

## 5. 局限与未做项
1. **SITL 在本机运行**：无真实串口物理层带宽限制、无 USB-UART 轮询抖动，也无真实 MCU 冷启动耗时开销。
2. **6C-SIH 只有内部仿真动力学与位置状态**：不具备真实电机/螺旋桨空气动力学与真实电池放电曲线（`battery_status` 由外部脚本注入模拟），也**没有带桨飞行**验证。
3. **阈值为经验值**：`R2–R7` 的多数默认阈值（如 `fence_xy=10 m`、`max_speed=2 m/s`、`ttl_ms=500 ms`、`cmd_timeout_ms=1000 ms`）为当前经验值，尚未在实机动力响应下做系统标定。
4. **样本量有限与缺失项**：仅 `R1–R4`（双侧）与 SITL `F1/R5` 达到 `N=10`；`F4/F6/F7/F8/F9/F10` 均不足 `N=10`，且缺少 `F4_recover.png`、`F6_heartbeat.png` 与 `shadow_isolation.md` 所需的 `rosbag2` 实录。
5. **机载边缘优化未完成**：树莓派 4B `Ubuntu Server 22.04.5` 原生 PL011 `@ 921600 bps` 降延迟对比、DDS QoS 拥塞对照实验、`SCHED_FIFO`/绑核实时调度压测与 30 分钟烤机均列为下一阶段待做项。
