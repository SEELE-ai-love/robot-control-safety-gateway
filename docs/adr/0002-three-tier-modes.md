# ADR-0002：三层运行门控模式（preview / shadow / Live）

- **状态**：已采纳（实现于 `gateway/include/gateway/gateway_fsm_core.hpp:308-332, 634-638, 833-835`）

## 背景
新接入的上游算法或传感器节点（如 `perception + mission_follow`）在联调初期可能输出跳变、过期时间戳或坐标系符号错误。若网关只有“开/关”两种模式，联调阶段很难在不驱动执行器的情况下完整验证规则拦截与指令行为。

## 方案
网关将自身运行门控与飞控飞行模式解耦，设立三层运行模式参数 `mode`：
1. `preview`（默认安全态）：对 `/gateway/cmd` 完整执行 R1–R4 校验并记录 `preview/reject` 日志，**不向 PX4 发送任何心跳、设定值或命令**；
2. `shadow`（影子观察态）：保持与实际运行相同的校验逻辑并输出 `shadow ("would send")` 审计日志，仍严格禁止向 `/fmu/in/*` 输出控制量；
3. `Live`：正式开放状态机驱动与白名单命令出口；同时在参数回调中硬禁止“空中阶段（`TAKEOFF/HOLD/MISSION/LANDING`）直接把 `mode` 切离 `Live`”，必须先降落。

## 取舍
- **优点**：上线新上游节点时可按 `preview -> shadow -> Live` 灰度放量，降低误动作风险；空中禁切模式避免手误切回 `preview` 导致空中突然断流。
- **代价**：需要在单元测试与运行期都维护动态参数拦截逻辑，并确保 `shadow` 模式绝对零侧漏。

## 后果
1. 默认启动即处于 `preview`，避免程序误启动就自动解锁起飞。
2. 空中禁切 `Live` 已通过离线单元测试 `AirborneModeExitBlockedAndTakeoffTimeoutHandsOffLand` 验证；`shadow` 模式下的 `rosbag2` 零消息计数实录列为下一阶段待补项（见 `docs/tables/shadow_isolation.md`）。
