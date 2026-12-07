# 自动生成的实验汇总表

> 本文件由 `python3 tools/analyze.py` 自动从 `results/` 原始数据生成，所有数字均可追溯至对应原始文件。

## 1. 故障检测与验证汇总（来自 `results/summary.csv`）

| 故障 / 规则 | 环境 | 样本量 N | 通过/总计 | 检测时间 P50 / P95 / Max (ms) | 状态标注 | 原始数据源 |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| F3-R1 非法 NaN | SITL (x86) | 10 | 10/10 | 0.39 / 0.54 / 0.58 | 达标 (N≥10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F3-R1 非法 NaN | 6C-CH340 (x86) | 10 | 10/10 | 0.47 / 0.86 / 1.02 | 达标 (N≥10) | `results/stage3_hil/stage3_6c_hil_summary.json` |
| F3-R2 超出围栏 | SITL (x86) | 10 | 10/10 | 0.46 / 0.64 / 0.72 | 达标 (N≥10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F3-R2 超出围栏 | 6C-CH340 (x86) | 10 | 10/10 | 0.43 / 0.53 / 0.56 | 达标 (N≥10) | `results/stage3_hil/stage3_6c_hil_summary.json` |
| F3-R3 步进跳变 | SITL (x86) | 10 | 10/10 | 0.37 / 0.45 / 0.47 | 达标 (N≥10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F3-R3 步进跳变 | 6C-CH340 (x86) | 10 | 10/10 | 0.42 / 0.47 / 0.50 | 达标 (N≥10) | `results/stage3_hil/stage3_6c_hil_summary.json` |
| F2-R4 过期时间戳 | SITL (x86) | 10 | 10/10 | 0.42 / 0.88 / 1.08 | 达标 (N≥10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F2-R4 过期时间戳 | 6C-CH340 (x86) | 10 | 10/10 | 0.40 / 0.58 / 0.68 | 达标 (N≥10) | `results/stage3_hil/stage3_6c_hil_summary.json` |
| F1-R5 上游失联→HOLD | SITL (x86) | 10 | 10/10 | 1027.46 / 1030.76 / 1031.05 | 达标 (N≥10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F1-R5 上游失联→HOLD | 6C-CH340 (x86) | 5 | 5/5 | 1003.66 / 1003.75 / 1003.75 | 待补样本 (N=5<10) | `results/stage3_hil/stage3_6c_hil_summary.json` |
| F3-R1 非法 NaN | 6C-Pi4B (ARM64 PL011) | 10 | 10/10 | 0.81 / 0.97 / 1.07 | 达标 (N≥10) | `results/stage4_pi4b/stage4_pi4b_6c_summary.json` |
| F3-R2 超出围栏 | 6C-Pi4B (ARM64 PL011) | 10 | 10/10 | 0.84 / 1.05 / 1.20 | 达标 (N≥10) | `results/stage4_pi4b/stage4_pi4b_6c_summary.json` |
| F3-R3 步进跳变 | 6C-Pi4B (ARM64 PL011) | 10 | 10/10 | 0.84 / 1.09 / 1.26 | 达标 (N≥10) | `results/stage4_pi4b/stage4_pi4b_6c_summary.json` |
| F2-R4 过期时间戳 | 6C-Pi4B (ARM64 PL011) | 10 | 10/10 | 0.84 / 1.08 / 1.21 | 达标 (N≥10) | `results/stage4_pi4b/stage4_pi4b_6c_summary.json` |
| F1-R5 上游失联→HOLD | 6C-Pi4B (ARM64 PL011) | 10 | 10/10 | 1035.76 / 1045.24 / 1045.26 | 达标 (N≥10) | `results/stage4_pi4b/stage4_pi4b_6c_summary.json` |
| F4-R6 Agent 崩溃 | SITL (x86) | 3 | 3/3 | 599.55 / 776.85 / 796.55 | 待补样本 (N=3<10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F6-R6 通信黑障 | SITL (x86) | 3 | 3/3 | 599.10 / 644.16 / 649.17 | 待补样本 (N=3<10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F7-R8 人工接管 | SITL (x86) | 3 | 3/3 | 16.62 / 22.74 / 23.42 | 待补样本 (N=3<10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F8-R7 低电保护 | SITL (x86) | 3 | 3/3 | 4394.54 / 4621.02 / 4646.19 | 待补样本 (N=3<10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F9-R6 串口断链 (杀 Agent) | 6C-CH340 (x86) | 1 | 1/1 | 2698.5 / — / — | 待补样本 (N=1<10) | `results/stage3_hil/stage3_6c_hil_summary.json` |
| F9 物理拔 TX 杜邦线 | 6C-CH340 (x86) | 1 | 1/1 (保护触发) | NA (先拔后按回车漏计时) | 待补标准化复测 | `results/stage3_hil/manual_f9_f10_gateway.log` |
| F10 物理拔 6C 供电 | 6C-CH340 (x86) | 1 | 检出正常 / 恢复计时失效 | 2405.0 / — / — | 恢复计时脚本 Bug (`ok=false`) | `results/stage3_hil/manual_f9_f10_summary.txt` |

## 2. 通信链路优化对比（Before CH340 460800 → After 树莓派 4B PL011 921600）

| 指标 (60 s 连续采样) | SITL UDP (基准) | Before: CH340 @ 460800 (VMware) | After: Pi 4B PL011 @ 921600 (ARM64) | 改善幅度 |
| :--- | :---: | :---: | :---: | :---: |
| `vehicle_local_position` 频率 | 95.44 Hz | 45.28 Hz | **97.57 Hz** | **2.15× (满频无瓶颈)** |
| 空闲态 `>200 ms` 卡顿次数 | 0 | 14 (~1005 ms) | **0** (max 15.4 ms) | **阻塞归零** |
| `timesync` RTT P50 / P95 / Max | 0.00 / 0.00 / 0.00 ms | 32.28 / 56.69 / 59.66 ms | **5.58 / 8.63 / 8.67 ms** | **↓5.8× (P50) / ↓6.9× (Max)** |
| 时钟偏移残差 P50 / Max | 0.00 / 0.00 ms | 11.87 / 24.72 ms | **3.52 / 4.49 ms** | **↓3.4× (P50) / ↓6.0× (Max)** |
| 5 话题估算带宽 | 38.77 KB/s | 18.20 KB/s | **39.46 KB/s** | 对齐 SITL 满速率 |

## 3. 树莓派 4B (ARM64 Linux) 嵌入式实时性与边缘稳定性实测

| 实验项目 | 对照组 / 配置 | 实测关键指标 | 结论与原始数据源 |
| :--- | :--- | :--- | :--- |
| DDS QoS 兼容性 (Q1) | `RELIABLE` vs `BEST_EFFORT` 订阅真机 6C | `0` 条 vs **`501` 条 (100.04 Hz)** | 验证 Fast-DDS RxO 严格匹配 (`results/stage4_pi4b/qos_experiment_summary.json`) |
| DDS QoS 拥塞积压 (Q2) | `RELIABLE+KEEP_LAST(50)` vs `BEST_EFFORT+KEEP_LAST(1)` | 年龄 P50 `988.2` ms (Max `1221` ms, `200` 次超 R4 TTL) vs **`10.8` ms (Max `20.8` ms, 0 次超限)** | 中位年龄降低 **91.7×** (`results/stage4_pi4b/qos_*.csv`) |
| Linux 20 Hz 实时调度 | `CFS 空载` / `CFS+压测` / `SCHED_FIFO(80)+绑核3+mlockall+压测` | 唤醒最坏抖动 `154.8 µs` / **`59.95 ms` (超 50 ms 丢拍)** / **`148.5 µs` (P50 `41.9 µs`, 0 次 >1 ms)** | 满载最坏抖动降低 **403.6×** (`results/stage4_pi4b/rt_sched_summary.json`) |
| 全栈连续烤机 | Agent(921600) + 网关(shadow) + GF100 视觉 + 跟随 (`300s`) | 温度 `56.4~59.9°C`、`throttled=0x0`、CPU 均值 `42.2%`、内存变化 `+4.1 MB`、相机 `30.0 fps` (丢帧 `0`)、6C `99.3 Hz` | 零降频、零丢帧、零内存泄漏 (`results/stage4_pi4b/pi4b_soak.csv`) |
