# ADR-0005：默认拒绝策略与集中式命令白名单

- **状态**：已采纳（实现于 `gateway/include/gateway/gateway_fsm_core.hpp:685-784`）

## 背景
PX4 `VehicleCommand` 接口包含数百条指令（如强行空中上锁 `DISARM`、参数修改、重启、任意经纬度降落、RTL 等）。若把 `/fmu/in/vehicle_command` 直接暴露给上游节点，或把鉴权分散在多处业务回调里，任何上游 Bug 或新增节点都可能绕过安全边界发送高危命令。

## 方案
采用**业务意图隔离 + 单一出口默认拒绝白名单**：
1. 上游只能调用 5 个高层语义 `std_srvs/Trigger` 服务（`request_takeoff`、`enable_mission`、`disable_mission`、`request_land`、`reset`）和发布位置目标 `/gateway/cmd`，不允许透传任意 `VehicleCommand`；
2. 所有向下游 PX4 发送及重试的命令必须经过唯一鉴权函数 `authorize_px4_command()`，执行**默认拒绝**（`default: return {false, "WHITELIST", ...}`）；
3. 第一版仅在严格匹配的 `(state, mode, command_id, params, target_system, health)` 条件下放行 3 条命令：`176 (ENTER_OFFBOARD)`、`400 (ARM_NORMAL, param2=0 禁强解锁)`、`21 (HANDOFF_LAND, param5/6/7=NaN 当前点降落)`；
4. 每条下发命令分配单调 `seq_id`，异步应答回调若 `seq_id` 不匹配则判定为过期应答丢弃，且 `ACCEPTED` 仅代表收到回执，状态转移必须以 `VehicleStatus` 实际状态为准。

## 取舍
- **优点**：最小权限面，单点可审计、可离线单元测试；上游视觉/任务节点即使被替换也无法越权碰飞控（阶段 2 `mission_follow_node` 经 `ros2 node info` 实测确认 0 个 `/fmu/in/*` 发布者）。
- **代价**：未来新增飞控动作（如 RTL、航向偏航控制）需显式扩展状态机与白名单规则并通过单元测试，不能“临时直发”。

## 后果
1. 离线单元测试 `WhitelistBlocksForbiddenOpsAndBadParams` 与 `StaleReplyIgnoredAndLandRejectionFallsBackToHold` 覆盖了所有禁用命令与参数篡改场景（9/9 PASS）。
2. `tools/check_repo.py` 将“上游节点禁止发布 `/fmu/in/*`”固化为自动化静态检查项。
