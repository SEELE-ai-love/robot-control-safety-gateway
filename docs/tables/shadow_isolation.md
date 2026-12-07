# Shadow 模式输出隔离统计

> 状态：**已通过（树莓派 4B ARM64 + 真机 Pixhawk 6C `rosbag2` 实录验证）**

## 1. `rosbag2` 实测消息计数

| 话题 / 校验项 | `rosbag2` 实测计数 / 结果 | 预期值 | 结论 |
| :--- | :---: | :---: | :---: |
| `/gateway/cmd`（上游发送：50 条合法 + 3 条非法） | **`53`** | `53` | PASS |
| 网关日志 `event=shadow`（合法指令仅审计不转发） | **`50`** | `50` | PASS |
| 网关日志 `event=reject`（规则引擎正常拦截） | **`{'R1': 1, 'R2': 1, 'R4': 1}`** | `R1:1, R2:1, R4:1` | PASS |
| `/gateway/request_takeoff` 服务调用 | **`success=False`** (`REQ_TAKEOFF: gateway mode must be Live`) | 拒绝授权 | PASS |
| `/fmu/in/trajectory_setpoint` | **`0`** | **`0`** | **PASS（严格零输出）** |
| `/fmu/in/offboard_control_mode` | **`0`** | **`0`** | **PASS（严格零输出）** |
| `/fmu/in/vehicle_command` | **`0`** | **`0`** | **PASS（严格零输出）** |

- **运行环境**：`Raspberry Pi 4B ARM64 + Pixhawk 6C (PL011 @ 921600)`
- **原始证据文件**：`results/stage4_pi4b/shadow_isolation_summary.json`、`results/stage4_pi4b/shadow_bag_info.txt`、`results/stage4_pi4b/shadow_gateway.log`

## 2. `ros2 bag info` 原始输出节录

```text
Files:             bag_shadow_isolation_0.db3
Bag size:          34.0 KiB
Storage id:        sqlite3
Duration:          5.785881454s
Start:             Dec  7 2026 22:58:21.416949377 (1796655501.416949377)
End:               Dec  7 2026 22:58:27.202830831 (1796655507.202830831)
Messages:          53
Topic information: Topic: /fmu/in/offboard_control_mode | Type: px4_msgs/msg/OffboardControlMode | Count: 0 | Serialization Format: cdr
                   Topic: /fmu/in/trajectory_setpoint | Type: px4_msgs/msg/TrajectorySetpoint | Count: 0 | Serialization Format: cdr
                   Topic: /gateway/cmd | Type: geometry_msgs/msg/PoseStamped | Count: 53 | Serialization Format: cdr
```
