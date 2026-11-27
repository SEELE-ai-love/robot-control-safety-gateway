# 状态机设计（`GatewayFsmCore` 统一 9 态 FSM）

> 代码位置：`gateway/include/gateway/gateway_fsm_core.hpp`（冻结只读 `v1.0`），封装节点 `gateway/src/gateway_cmd_whitelist.cpp`。

## 状态集合
`IDLE`、`PRESTREAM`、`WAIT_ARM`、`TAKEOFF`、`HOLD`、`MISSION`、`LANDING`、`RELEASED`、`FAULT`（共 9 态；`FAULT` 附带 `FaultType` 与 `FaultAction` 二元组）。

## 状态转移表（与源码一一对应）

| 来源状态 | 触发条件 | 执行动作 | 目标状态 | 对应日志关键字 |
| :--- | :--- | :--- | :--- | :--- |
| `IDLE`（启动首次收到状态） | `armed_ \|\| in_offboard_`（启动时载具已解锁或已在外部控制） | 拒绝自动接管，锁存停止输出 | `RELEASED` | `state IDLE -> RELEASED: startup observed armed or Offboard vehicle; refusing automatic takeover` |
| `IDLE` | `/gateway/request_takeoff` 且 `mode=Live`、确认地面上锁、健康检查全过 | 消费一次性起飞授权，锁存当前点，进入预推流 | `PRESTREAM` | `state IDLE -> PRESTREAM: one-shot takeoff authorization accepted; starting prestream` |
| `PRESTREAM` | 持续预推流 ≥ `prestream_duration_ms (1200ms)` 后发白名单 `176 (ENTER_OFFBOARD)`，且 `VehicleStatus` 确认 `nav_state==14` | 清空挂起指令 | `WAIT_ARM` | `state PRESTREAM -> WAIT_ARM: Offboard confirmed` |
| `PRESTREAM` | `DO_SET_MODE` 被拒或等待超时 (`1200+5000ms`) | 停止输出等待复位 (`STOP_OUTPUT_WAIT_RESET`) | `FAULT` | `state PRESTREAM -> FAULT: DO_SET_MODE Offboard rejected by PX4` / `Offboard entry timeout` |
| `WAIT_ARM` | 发白名单 `400 (ARM_NORMAL)`，且 `VehicleStatus` 确认 `arming_state==2` | 消费起飞授权，初始化斜坡起飞基准 `takeoff_start_` | `TAKEOFF` | `state WAIT_ARM -> TAKEOFF: Arming confirmed; starting rate-limited takeoff` |
| `WAIT_ARM` | `ARM` 被拒或等待超时 (`5000ms`) | 停止输出等待复位 | `FAULT` | `state WAIT_ARM -> FAULT: ARM command rejected by PX4` / `Arming confirmation timeout` |
| `WAIT_ARM` / `TAKEOFF` / `HOLD` / `MISSION` | `VehicleStatus` 退出 Offboard (`nav_state!=14`) 且非 `px4_failsafe_` | 清空一切任务与授权，**锁存让权**（不自动恢复） | `RELEASED` | `state <SRC> -> RELEASED: R8 unexpected loss of control (exited Offboard)` |
| `TAKEOFF` | 高度误差 ≤ `0.20m`、水平误差 ≤ `0.35m`、速度 ≤ `0.20m/s` 且稳定 ≥ `600ms` | 锁定目标悬停点 `hold_` | `HOLD` | `state TAKEOFF -> HOLD: takeoff altitude stabilized; entered airborne HOLD` |
| `TAKEOFF` | 起飞耗时 ≥ `takeoff_timeout_ms (20000ms)` | 进入故障并发白名单 `21 (HANDOFF_LAND)` 移交降落 | `FAULT` | `state TAKEOFF -> FAULT: takeoff timeout; handing off to PX4 Land` |
| `HOLD` | 已调用 `/gateway/enable_mission` 且收到通过 R1–R4 的新鲜 `/gateway/cmd` | 更新 `target_` 与 `cmd_rx_ms_` | `MISSION` | `state HOLD -> MISSION: fresh valid target accepted under mission enable` |
| `MISSION` | 距上次合法 `/gateway/cmd` 超过 `cmd_timeout_ms (1000ms)`（R5）或调用 `/gateway/disable_mission` | 锁存当前位置为 `hold_`，**清零 `mission_enabled_`**（需重新使能） | `HOLD` | `state MISSION -> HOLD: R5 upstream command timeout; mission disabled until re-enabled` |
| `HOLD` / `MISSION` | `/gateway/request_land` | 若在 `MISSION` 先退 `HOLD` 取消任务，再发白名单 `21 (HANDOFF_LAND)`；确认 `nav_state==18` 后立刻停发 Offboard 输出 | `LANDING` | `state HOLD -> LANDING: explicit land request approved; handing off to PX4 Land` |
| `LANDING` | `AUTO_LAND` 确认后检测到触地上锁 (`disarmed && !armed`) | 清空全部标志位返回待机 | `IDLE` | `state LANDING -> IDLE: touchdown and disarm confirmed; returned to IDLE` |
| `LANDING` | `NAV_LAND` 被拒或切换超时 (`5000ms`) 且 Offboard 仍健康 | 锁存 `land_failed_latched_`，退回悬停保持控制 | `HOLD` | `state LANDING -> HOLD: NAV_LAND rejected while Offboard healthy` |
| 任一活跃态（确认降落监管除外） | 触发 R6（反馈/定位超时）或 R7（`px4_failsafe_` / 关键 flags / 低电） | 停止输出，移交飞控保护 (`DEFER_TO_PX4_FAILSAFE`) | `FAULT` | `state <SRC> -> FAULT: R6 ...` / `R7 ...` |
| `RELEASED` / `FAULT` | `/gateway/reset` 且确认地面上锁 + 全部健康检查通过 | 清除故障与锁存标志 | `IDLE` | `state <SRC> -> IDLE: explicit reset verified; returned to IDLE standby` |

## 统一日志解析格式
- ROS 2 日志头：`[INFO|WARN] [<epoch_sec.nanosec>] [gateway]: <正文>`（自动化脚本落盘日志可能带有 `[<monotonic_s>]` 前缀）。
- 4 类结构化 JSON 行：`event="snapshot"`（1 Hz）、`event="accept"|"reject"|"shadow"|"preview"`、`event="vehicle_command_send"`、`event="vehicle_command_reply"`。
- 注意：`R1 (NaN/Inf)` 拒绝日志由 C++ `snprintf("%.2f")` 输出非标准字面量 `-nan`/`nan`，离线解析器必须先做字面量清洗再调用 JSON 解析。
