# ADR-0003：人工接管锁存不自动恢复（RELEASED 态）

- **状态**：已采纳（实现于 `gateway/include/gateway/gateway_fsm_core.hpp:363-372, 407-416, 1248-1262`）

## 背景
在有安全员或地面站介入的场景下，操作员随时可能把飞控从 Offboard 切走（如切到 Loiter/Manual/Stabilized）。如果上位机网关在发现退出 Offboard 后尝试“自动重新切回 Offboard”，就会与安全员争抢控制权，属于高危设计缺陷。

## 方案
定义规则 **R8** 与专用锁存态 **`RELEASED`**：
- 活跃控制期间（`WAIT_ARM / TAKEOFF / HOLD / MISSION`）一旦观测到 `nav_state != 14` 且非 `px4_failsafe_`，立即切入 `RELEASED`，停发一切 `/fmu/in/*` 输出与命令，清零 `takeoff_authorized_` 与 `mission_enabled_`；
- 网关启动首次读取状态若发现载具已经处于解锁或 Offboard 态，同样直接进入 `RELEASED` 拒绝自动接管；
- `RELEASED` 为硬锁存态，**绝不自动恢复**，仅在载具确认落地、上锁、全部健康项恢复后，由外部显式调用 `/gateway/reset` 才能回到 `IDLE`。

## 取舍
- **优点**：控制权边界清晰，安全员拥有绝对最高优先级；避免程序崩溃重启后在空中错误重接。
- **代价**：接管后必须完成着陆上锁并手动复位，无法在空中一键无感续飞（对第一版安全边界而言这是刻意保留的保守约束）。

## 后果
1. SITL 故障注入 `F7`（`N=3`）实测：飞控切走 Offboard 后网关中位数 **`16.62 ms`**（最大 `23.42 ms`）内切入 `RELEASED` 停发输出（`results/stage3_hil/stage3_sitl_faults_summary.json`）。
2. 启动防抢权逻辑已由离线单元测试 `StartupAlreadyArmedRefusesTakeover` 覆盖。
