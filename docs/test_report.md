# 测试与故障验证报告

> 本报告全部数据由 `python3 tools/analyze.py` 从 `results/` 原始日志与 CSV 统计产出；每个数字后均以括号注明原始文件路径，未达 `N ≥ 10` 的图表（`F4_recover.png`）如实跳过并标为「待做」。

## 1. 测试方法与时钟定义

### 1.1 检测时间与恢复时间定义
- **检测时间（`detect_ms`）** = 第一条对应故障响应日志的时间戳 − 注入动作执行前一刻时间戳 `t_inject`。
  - 对于自动注入脚本中的 `R1–R4`、`F4/F6/F7/F8/F9`：`t_inject` 与日志收集线程读取到对应日志行的时刻均取自**同一台 Linux 主机的 `time.monotonic()` 系统时钟**，消除了跨机时钟偏差；
  - 对于 `F1/R5` 逐点提取（`sitl_n10_gateway.log` 与 `pi4b_live_gateway.log`）：`detect_ms = (t_ros(state MISSION -> HOLD: R5) - t_ros(last accept)) × 1000`，两个时间戳均取自同一网关节点的 ROS 2 系统时钟。
- **恢复时间（`recover_ms`）** = 回到目标状态或重连恢复遥测的日志时间戳 − 注入/插回时间戳（同一台主机系统时钟）。
- **Linux 实时唤醒抖动（`wakeup_jitter_us`）** = `(clock_gettime(CLOCK_MONOTONIC) - target_abstime) / 1000`，基于 `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` 50 ms (20 Hz) 绝对定时周期实测。

### 1.2 双平台实验环境
- **x86_64 开发与 SITL/CH340 基准平台**：`Ubuntu 22.04.5 LTS`（Linux `6.8.0-149-generic`，VMware），`g++ 11.4.0`、`Python 3.10.12`、`ROS 2 Humble`、`PX4-Autopilot v1.15.4`、`CH340 USB-TTL @ 460800 bps`。
- **ARM64 机载上位机平台（Stage 4）**：`Raspberry Pi 4B 4GB`、`Ubuntu 22.04.5 LTS aarch64`（Linux `5.15.0-1061-raspi SMP PREEMPT`），经 `dtoverlay=disable-bt` 释放原生 PL011 硬件串口 `/dev/ttyAMA0 @ 921600 bps` 直连 `Pixhawk 6C TELEM2`（3 线无 +5V），搭配真实 `GF100` USB 相机（`/dev/camera_gf100`，`RMS = 0.6625 px`）与 `/etc/security/limits.d/99-realtime-uav.conf`（`rtprio 90`, `memlock unlimited`）。
- **非侵入约束**：所有阶段均运行完全冻结的 `gateway/` v1.0 源码（x86_64 与 ARM64 均 9/9 GoogleTest PASS），SIH 电池报文由外部 `scripts/sih_battery_shim.py` 注入，未修改任何飞控固件或 `gateway/` 源码。

---

## 2. 样本量与生成图表总览

完整数据表见自动生成的 [`docs/tables/summary.md`](tables/summary.md)、[`docs/tables/shadow_isolation.md`](tables/shadow_isolation.md) 与 [`results/summary.csv`](../results/summary.csv)。

| 图表 / 表格 | 当前状态 | 样本量与环境 | 数据源 |
| :--- | :---: | :--- | :--- |
| `docs/figures/F2_timeline.png` | **已生成** | 6C-SIH 单次全流程 `5,856` 遥测帧 | `results/stage3_hil/hil_real_6c_flight_trace.csv` + `hil_gateway.log` |
| `docs/figures/F3_detect.png` | **已生成（仅 N≥10 项）** | 三平台 `R1–R4` 各 `N=10`；SITL 与 **6C-Pi4B** `F1/R5` 各 `N=10` | `results/stage3_hil/*` + `results/stage4_pi4b/stage4_pi4b_6c_summary.json` |
| `docs/figures/F4_recover.png` | **待做（已跳过）** | 仅 `results/sitl_f1_f8_2rounds/` 含 `N=1~2 < 10` | `results/sitl_f1_f8_2rounds/results_remaining.json` |
| `docs/figures/F5_reject.png` | **已生成** | SITL `40` + 6C-x86 `81` + **6C-Pi4B `40`**（全部 100% 拒绝） | `sitl_n10_gateway.log`、`hil_*.log`、`pi4b_live_gateway.log` |
| `docs/figures/F6_heartbeat.png` | **已生成（Stage 4 补齐）** | 树莓派 4B + 真机 6C `rosbag2` 实录 `N = 764` 个 20 Hz 间隔 | `results/stage4_pi4b/f6_offboard_heartbeat_dt.csv` + `f6_bag_info.txt` |
| `docs/figures/F7_hold.png` | **已生成** | 6C-SIH `T1+T2` 窗口 `1,286` 遥测帧 | `hil_real_6c_flight_trace.csv` + `hil_mission_follow.log` + `hil_gateway.log` |
| `docs/figures/F8_sitl_vs_sih.png` | **已生成（全部 N=10）** | `R1–R4` 三平台 `N=10` + `F1/R5` 双侧 `N=10` (SITL vs 6C-Pi4B) | `stage3_*_summary.json` + `stage4_pi4b_6c_summary.json` |
| `docs/figures/F9_uart_comms.png` | **已生成（3 路对比）** | SITL UDP vs CH340 `@ 460800` vs **Pi 4B PL011 `@ 921600`** | `stage3_hil/*_lpos_dt.csv` + `stage4_pi4b/pi4b_pl011_921600_*.csv` |
| `docs/figures/F10_pi4b_qos_rt_soak.png` | **已生成（Stage 4 新增）** | Pi 4B Fast-DDS QoS + C POSIX 20 Hz 实时调度 (`N=600`/组) + 5 分钟全栈烤机 (`150` 采样) | `results/stage4_pi4b/qos_*.csv`、`rt_*.csv`、`pi4b_soak.csv` |
| `docs/tables/shadow_isolation.md` | **已通过（Stage 4 补齐）** | 树莓派 4B + 真机 6C `rosbag2` 实录：`/gateway/cmd=53`，`/fmu/in/* = 0/0/0` | `results/stage4_pi4b/shadow_isolation_summary.json` + `shadow_bag_info.txt` |

---

## 3. 核心实测结果

### 3.1 Linux ↔ 飞控 uXRCE-DDS 通信链路 Before → After 实测（`F9_uart_comms.png`）
![F9 通信链路对比](figures/F9_uart_comms.png)

- **Before（VMware + CH340 `@ 460800`）**：`5` 个核心 `/fmu/out/*` 话题满速载荷 `38.77 KB/s`（`sitl_udp_8888_summary.json`）逼近 `460800 bps` 8N1 物理上限（`46.08 KB/s`），导致空闲态 `vehicle_local_position` 掉至 **`45.28 Hz`**、出现 **`14` 次 `~1005 ms`** 同步阻塞（对应 PX4 v1.15.4 `uxrce_dds_client.cpp:609-621` 的 `uxr_ping_agent_session(1000ms)`），`timesync` RTT 为 **P50 `32.28 ms` / P95 `56.69 ms` / Max `59.66 ms`**，时钟残差 **P50 `11.87 ms`**（`results/stage3_hil/6c_ch340_460800_summary.json`）。
- **After（树莓派 4B 原生 PL011 `/dev/ttyAMA0 @ 921600`）**：消除 USB-TTL 与虚拟机直通层并将带宽翻倍至 `92.16 KB/s` 后，60 s 实测 `vehicle_local_position` 恢复满频 **`97.57 Hz`**（飞行态 **`100.0 Hz`**）、**`0` 次 `>200 ms` 卡顿**（空闲 Max `15.40 ms`），`timesync` RTT 降至 **P50 `5.58 ms` / P95 `8.63 ms` / Max `8.67 ms`（↓5.8× / ↓6.9×）**，时钟偏移残差降至 **P50 `3.52 ms` / Max `4.49 ms`（↓3.4× / ↓6.0×）**（`results/stage4_pi4b/pi4b_pl011_921600_summary.json`）。
- **初始同步死锁与无重启恢复**：针对 PX4 v1.15.4 `uxrce_dds_client.cpp:495` 初始 `while (_synchronize_timestamps)` 缺少断链退出机制导致的 `0x0E TIMESTAMP` 死锁，`scripts/unstick_6c_sync.py` 经 HDLC + CRC-16/IBM 应答 `0x0F TIMESTAMP_REPLY` 可在 `3.08–4.74 s` 内无重启恢复重连。

### 3.2 树莓派 4B Fast-DDS QoS、Linux 实时调度与边缘烤机（`F10_pi4b_qos_rt_soak.png`）
![F10 树莓派4B 嵌入式工程实测](figures/F10_pi4b_qos_rt_soak.png)

- **Fast-DDS QoS 实验（`results/stage4_pi4b/qos_experiment_summary.json`）**：
  - Q1 真机兼容：`RELIABLE` 订阅 `/fmu/out/vehicle_local_position` 收到 **`0` 条**（Fast-DDS 报错 `Last incompatible policy: RELIABILITY`），`BEST_EFFORT` 5 s 收到 **`501` 条（`100.04 Hz`）**。
  - Q2 慢消费积压（50 Hz 发布 / 35 ms 消费耗时）：`RELIABLE + KEEP_LAST(50)` 产生队列积压，消息年龄 **P50 = `988.16 ms` / Max = `1220.68 ms`**，其中 **`200/229` 条**超过网关 `500 ms` R4 TTL；而 `BEST_EFFORT + KEEP_LAST(1)` 始终覆盖保留最新帧，消息年龄 **P50 = `10.78 ms` / Max = `20.82 ms`**，**`0` 次超限**（中位年龄降低 **91.7×**）。
- **Linux 20 Hz 实时调度压测（`results/stage4_pi4b/rt_sched_summary.json`）**：在 `stress-ng --cpu 4 --cpu-load 95 --vm 1 --vm-bytes 128M` 满载下，默认 `CFS (SCHED_OTHER)` 最坏唤醒抖动飙升至 **`59.95 ms`**（已超过 50 ms 控制周期造成整拍丢失，`5` 次 `>1 ms`）；而配置 `/etc/security/limits.d/99-realtime-uav.conf` 后启用 **`taskset -c 3 chrt -f 80` + `mlockall`**，唤醒抖动稳定在 **`P50 = 41.90 µs` / `P99 = 130.57 µs` / `Max = 148.52 µs (0.149 ms)`**，**`0` 次 `>1 ms`**（最坏抖动降低 **403.6×**，压测后温度 `67.6°C`，`throttled=0x0`）。
- **树莓派 4B 全栈连续烤机（`results/stage4_pi4b/pi4b_soak_summary.json`）**：300 s 内 `MicroXRCEAgent @ 921600` + 冻结网关（`shadow`）+ GF100 `perception_node` + `mission_follow_node` 全部稳定存活，SoC 温度 **`56.4~59.9°C`**、`throttled = 0x0`、CPU 均值 **`42.2%`**、内存 `483.4 → 487.5 MB`（`+4.1 MB` 平稳收敛）、6C 遥测均值 **`99.28 Hz`**（RTT 均值 `7.16 ms`）、GF100 相机均值 **`30.00 fps`**（ArUco 处理均值 `7.26 ms`，**`0` 丢帧**）。

### 3.3 Offboard 20 Hz 心跳、Shadow 隔离与多平台故障检测（`F6`、`F3`、`F5`、`F8`、`F2`、`F7`）
![F6 心跳间隔分布](figures/F6_heartbeat.png)
![F3 检测时间](figures/F3_detect.png)
![F5 拒绝统计](figures/F5_reject.png)
![F8 SITL vs 6C-SIH](figures/F8_sitl_vs_sih.png)
![F2 时间线](figures/F2_timeline.png)
![F7 停发进 HOLD](figures/F7_hold.png)

---

## 4. 失败、异常与不完美运行如实记录
1. **物理 F9 首次运行失败（起飞超时）**：因 QGC 虚拟摇杆同时连接且飞控残留于 `Offboard` 态，导致 `TAKEOFF -> FAULT (TAKEOFF_TIMEOUT)`（由网关安全移交 `HANDOFF_LAND` 着陆上锁，关闭 QGC 并重启 6C 后解决）。
2. **物理 F9 第二次单线拔除（`results/stage3_hil/manual_f9_f10_gateway.log`）**：拔除 TX 单线后 6C 约 `0.5 s` 触发 `PX4_FAILSAFE` 并报回网关进入 `FAULT(R7)`，6C 自主着陆至 `z=-0.043 m` 上锁，插回 `2.03 s` 重连；因先拔线后按回车，计时脚本漏记起始行记为 `NA`。
3. **物理 F10 断电重启（`results/stage3_hil/manual_f9_f10_summary.txt`）**：断电检出 `2405 ms` 有效，但原脚本 `tail -n 2` 误匹配断电前旧行导致恢复计时 `2.41 s` 失真，已在 `results/summary.csv` 标记 `ok=false` 剔除并修复脚本。
4. **VMware USB 热拔出崩溃**：直接热拔出高速通信中的 CH340 USB 接头引发 Windows VMware `vmx Exception 0xc0000005` 闪退，这也是 Stage 4 切换至树莓派 4B 原生 PL011 硬件串口的直接工程动因。
5. **Stage 4 自动脚本降落匹配正则小瑕疵（`stage4_pi4b_6c_summary.json`）**：自动测试脚本误写正则 `state LAND -> IDLE` 而非实际状态名 `state LANDING -> IDLE`，导致 JSON 中 `land_ok` 记为 `false`；而原始日志 `results/stage4_pi4b/pi4b_live_gateway.log` 末尾已完整记录 `[5771.552824] state LANDING -> IDLE: touchdown and disarm confirmed; returned to IDLE`（13.0 s 内平稳降落上锁）。

---

## 5. 局限与未做项
1. **6C-SIH 无真实空气动力学与电池放电曲线**：虽运行在真实 STM32H7 硬件与真实 PL011 串口链路上，但动力学来自 PX4 内部 SIH 模型，`battery_status` 由非侵入脚本注入，**没有带桨飞行**验证。
2. **部分故障仍未达 `N ≥ 10`**：`F4/F6/F7/F8`（`N=3`）与 `F9/F10`（`N=1`）仍不足 `N=10`，因此 `F4_recover.png` 按规则保持「待做」。
3. **长时烤机与演示视频**：当前已完成 5 分钟（`300 s`）全栈烤机，30 分钟长时烤机与 60~90 秒桌面一镜到底演示视频列为后续待补项。
