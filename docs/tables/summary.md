# 自动生成的实验汇总表

> 本文件由 `python3 tools/analyze.py` 自动从 `results/` 原始数据生成，所有数字均可追溯至对应原始文件。

## 1. 故障检测与验证汇总（来自 `results/summary.csv`）

| 故障 / 规则 | 环境 | 样本量 N | 通过/总计 | 检测时间 P50 / P95 / Max (ms) | 状态标注 | 原始数据源 |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| F3-R1 非法 NaN | SITL | 10 | 10/10 | 0.39 / 0.54 / 0.58 | 达标 (N≥10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F3-R1 非法 NaN | 6C-SIH | 10 | 10/10 | 0.47 / 0.86 / 1.02 | 达标 (N≥10) | `results/stage3_hil/stage3_6c_hil_summary.json` |
| F3-R2 超出围栏 | SITL | 10 | 10/10 | 0.46 / 0.64 / 0.72 | 达标 (N≥10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F3-R2 超出围栏 | 6C-SIH | 10 | 10/10 | 0.43 / 0.53 / 0.56 | 达标 (N≥10) | `results/stage3_hil/stage3_6c_hil_summary.json` |
| F3-R3 步进跳变 | SITL | 10 | 10/10 | 0.37 / 0.45 / 0.47 | 达标 (N≥10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F3-R3 步进跳变 | 6C-SIH | 10 | 10/10 | 0.42 / 0.47 / 0.50 | 达标 (N≥10) | `results/stage3_hil/stage3_6c_hil_summary.json` |
| F2-R4 过期时间戳 | SITL | 10 | 10/10 | 0.42 / 0.88 / 1.08 | 达标 (N≥10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F2-R4 过期时间戳 | 6C-SIH | 10 | 10/10 | 0.40 / 0.58 / 0.68 | 达标 (N≥10) | `results/stage3_hil/stage3_6c_hil_summary.json` |
| F1-R5 上游失联→HOLD | SITL | 10 | 10/10 | 1027.46 / 1030.76 / 1031.05 | 达标 (N≥10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F1-R5 上游失联→HOLD | 6C-SIH | 5 | 5/5 | 1003.66 / 1003.75 / 1003.75 | 待补样本 (N=5<10) | `results/stage3_hil/stage3_6c_hil_summary.json` |
| F4-R6 Agent 崩溃 | SITL | 3 | 3/3 | 599.55 / 776.85 / 796.55 | 待补样本 (N=3<10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F6-R6 通信黑障 | SITL | 3 | 3/3 | 599.10 / 644.16 / 649.17 | 待补样本 (N=3<10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F7-R8 人工接管 | SITL | 3 | 3/3 | 16.62 / 22.74 / 23.42 | 待补样本 (N=3<10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F8-R7 低电保护 | SITL | 3 | 3/3 | 4394.54 / 4621.02 / 4646.19 | 待补样本 (N=3<10) | `results/stage3_hil/stage3_sitl_faults_summary.json` |
| F9-R6 串口断链 (杀 Agent) | 6C-SIH | 1 | 1/1 | 2698.5 / — / — | 待补样本 (N=1<10) | `results/stage3_hil/stage3_6c_hil_summary.json` |
| F9 物理拔 TX 杜邦线 | 6C-SIH | 1 | 1/1 (保护触发) | NA (先拔后按回车漏计时) | 待补标准化复测 | `results/stage3_hil/manual_f9_f10_gateway.log` |
| F10 物理拔 6C 供电 | 6C-SIH | 1 | 检出正常 / 恢复计时失效 | 2405.0 / — / — | 恢复计时脚本 Bug (`ok=false`) | `results/stage3_hil/manual_f9_f10_summary.txt` |
