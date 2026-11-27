# 安全校验规则与命令白名单（R1–R8 + WHITELIST）

> 源码核对：`gateway/include/gateway/gateway_fsm_core.hpp`（第 112–155、581–785、1086–1119 行）。
> **说明**：冻结代码实际实现了 **R1–R8 八类规则 + 集中式命令白名单（`WHITELIST`）**，不存在虚构的 R9。

## 1. 上游位置指令与系统健康规则（R1–R8）

| 规则编号 | 检查对象 | 检查内容 | 默认阈值（源码参数） | 阈值依据 | 触发后果 |
| :---: | :--- | :--- | :--- | :--- | :--- |
| **R1** | `/gateway/cmd` | `x, y, z` 是否全部有限（拒绝 `NaN` / `Inf`） | 数值有限性 | 数学安全刚性要求（避免向下游传入 `NaN` 设定值） | 同步拒绝，不刷新 `cmd_rx_ms_`、不覆盖 `target_` |
| **R2** | `/gateway/cmd` | 3D 地理围栏：`|x|,|y| ≤ fence_xy`，`z_min ≤ z ≤ z_max`（NED 向下为正） | `fence_xy=10.0 m`，`z_min=-10.0 m`，`z_max=0.0 m` | **经验值，待实测**（适配仿真/室内围栏边界） | 同步拒绝，不刷新计时 |
| **R3** | `/gateway/cmd` | 连续两帧速度限制 `dist/dt ≤ max_speed`；首帧距当前位置跳变 `dist ≤ max_jump` | `max_speed=2.0 m/s`，`max_jump=5.0 m` | **经验值，待实测**（抑制上游误检或阶跃突变） | 同步拒绝，不刷新计时 |
| **R4** | `/gateway/cmd` | 时间戳非零、非未来时间、龄期 `now - stamp ≤ ttl_ms`、且严格单调递增 | `ttl_ms=500 ms` | **经验值，待实测**（要求上游原样透传采集时间戳，拦截过期指令） | 同步拒绝，不刷新计时 |
| **R5** | 上游活性 | `MISSION` 态下距上次合法 `/gateway/cmd` 超时 | `cmd_timeout_ms=1000 ms` | **经验值，待实测**（兼顾上游 10–30 Hz 偶发抖动与失联响应） | `MISSION -> HOLD`，锁存当前点并**清零 `mission_enabled_`** |
| **R6** | 飞控反馈活性 | `vehicle_local_position`、`vehicle_status`、`failsafe_flags`、`battery_status` 新鲜度与有效性 | `feedback_timeout_ms=1000 ms`（SITL 默认）/ `3000 ms`（460800 串口运行参数）；`battery_timeout_ms=3000 ms` | SITL 默认为经验值；460800 串口下调至 `3000 ms` 依据 `results/stage3_hil/6c_ch340_460800_summary.json` 实测空闲态 1005 ms 同步 ping 阻塞与 `vehicle_status` 最大间隔 2529 ms | 活跃态进 `FAULT (DEFER_TO_PX4_FAILSAFE)`；待机态禁止起飞/复位 |
| **R7** | 飞控保护与电量 | `px4_failsafe` 置位、`failsafe_flags` 关键故障位、电池读数有效且 `remaining > battery_min` | `battery_min=0.20`（20%） | **经验值，待实测**（常见锂电保守安全余量；注：6C-SIH 无真实电池话题，由非侵入式 `sih_battery_shim.py` 注入） | 活跃态进 `FAULT (PX4_FAILSAFE / BATTERY_FAULT)` |
| **R8** | 控制权完整性 | `WAIT_ARM / TAKEOFF / HOLD / MISSION` 下 `VehicleStatus` 退出 Offboard (`nav_state!=14`) 且非 `px4_failsafe` | `nav_state == 14` | PX4 v1.15 `NAVIGATION_STATE_OFFBOARD=14` 定义 | 立刻进 **`RELEASED` 锁存态**，停发一切输出，人工显式 `/gateway/reset` 前绝不自动抢回控制权 |

## 2. 集中式 PX4 命令白名单（`authorize_px4_command()`）
- **默认拒绝**：禁止上游直接发布 `/fmu/in/vehicle_command`；所有下发与有限重试（`cmd_max_retries=3`，`cmd_retry_interval_ms=800 ms`，经验值）必须经单一函数 `authorize_px4_command()` 鉴权。
- **第一版仅放行 3 条内部操作**：
  1. `ENTER_OFFBOARD`（`cmd=176`，固定参数 `(1, 6, 0)`，仅允许在 `PRESTREAM` 且预推流 ≥ `1200 ms`、地面上锁、健康全过时下发）；
  2. `ARM_NORMAL`（`cmd=400`，固定参数 `param1=1, param2=0` 禁止强行解锁，仅允许在 `WAIT_ARM` 且 Offboard 已确认时下发）；
  3. `HANDOFF_LAND`（`cmd=21`，强制 `param5/6/7=NaN` 当前点降落，仅允许在 `LANDING` 或 `FAULT(HANDOFF_PX4_LAND)` 时下发）。
- **明确封禁**：`DISARM`、`RETURN_TO_LAUNCH`、`RAW_TAKEOFF`、广播 `target_system=0` 以及任何非本系统 ID 指令均硬拒绝（已由 `test_gateway_fsm.cpp` 单元测试覆盖）。
