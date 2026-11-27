# Shadow 模式输出隔离统计

> 状态：**待做（缺少 rosbag2 实录证据）**

- **目标验证项**：在 `mode=shadow` 窗口内持续向 `/gateway/cmd` 发送合法目标，通过 `rosbag2` 统计 `/fmu/in/trajectory_setpoint` 与 `/fmu/in/offboard_control_mode` 的实发消息数（预期均为 `0`）。
- **当前状态**：尚未录制 `rosbag2` 实测统计；仅在纯 C++ 离线单元测试与静态源码 (`gateway/include/gateway/gateway_fsm_core.hpp:833-835`) 中确认 `!is_live_mode(cfg_.mode)` 时 `tick()` 直接返回默认空 `TickOutput{publish_heartbeat=false, publish_setpoint=false}`。
- **不合成数据**：待后续录制 `results/shadow_isolation/<run_id>/bag/` 后再由 `tools/analyze.py` 自动填入实际消息计数。
