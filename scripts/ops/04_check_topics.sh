#!/usr/bin/env bash
# ==============================================================================
# 04_check_topics.sh —— 验证 Pixhawk 6C /fmu/out/* 话题连通性、频率与对时 RTT
# 用法: bash 04_check_topics.sh [采样秒数, 默认 5]
# ==============================================================================
set -euo pipefail

SAMPLE_SEC="${1:-5}"
WS_DIR="${WS_DIR:-$HOME/ws_pi}"

set +u
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
set -u

echo "================================================================"
echo " [04] 检查 Pixhawk 6C ROS 2 话题列表与实时链路质量 (${SAMPLE_SEC}s)"
echo "================================================================"

FMU_TOPICS=$(ros2 topic list | grep "^/fmu/out/" || true)
if [[ -z "$FMU_TOPICS" ]]; then
  echo "[FAIL] 未发现任何 /fmu/out/* 话题！"
  echo "       排查建议: 1) 检查 03_start_agent.sh 是否运行  2) 如 6C 处于对时死锁，运行 scripts/unstick_6c_sync.py"
  exit 1
fi

COUNT=$(echo "$FMU_TOPICS" | wc -l)
echo "[OK] 检测到 ${COUNT} 个 /fmu/out/* 飞控话题:"
echo "$FMU_TOPICS" | sed 's/^/  - /'

echo ""
echo "[INFO] 正在使用 BEST_EFFORT QoS 采样 ${SAMPLE_SEC}s 位置频率、对时 RTT 与飞控状态..."
python3 - "$SAMPLE_SEC" <<'PY'
import sys, time, statistics, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus, TimesyncStatus

dur = float(sys.argv[1])
rclpy.init()
node = Node("ops_topic_checker")
qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)

lp_ts = []
rtts = []
vs_last = [None]
lp_last = [None]

def on_lp(m):
    lp_ts.append(time.monotonic())
    lp_last[0] = m

def on_ts(m):
    rtts.append(float(m.round_trip_time) / 1000.0)

def on_vs(m):
    vs_last[0] = m

node.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", on_lp, qos)
node.create_subscription(TimesyncStatus, "/fmu/out/timesync_status", on_ts, qos)
node.create_subscription(VehicleStatus, "/fmu/out/vehicle_status", on_vs, qos)

t0 = time.monotonic()
while time.monotonic() - t0 < dur:
    rclpy.spin_once(node, timeout_sec=0.05)

if len(lp_ts) >= 2:
    dts = [(lp_ts[i] - lp_ts[i - 1]) * 1000.0 for i in range(1, len(lp_ts))]
    hz = len(lp_ts) / (lp_ts[-1] - lp_ts[0])
    print(f"  [OK] vehicle_local_position: {hz:.2f} Hz | dt 中位={statistics.median(dts):.2f}ms, 最大={max(dts):.2f}ms | 帧数={len(lp_ts)}")
else:
    print("  [FAIL] 未收到 vehicle_local_position")

if rtts:
    print(f"  [OK] timesync_status RTT:    中位={statistics.median(rtts):.2f}ms, 最大={max(rtts):.2f}ms (样本={len(rtts)})")
else:
    print("  [WARN] 采样窗口内未收到 timesync_status")

if vs_last[0] is not None:
    v = vs_last[0]
    arm_str = "ARMED(已解锁)" if v.arming_state == 2 else "DISARMED(已上锁)"
    print(f"  [OK] vehicle_status:         {arm_str} | nav_state={v.nav_state} | preflight={v.pre_flight_checks_pass} | failsafe={v.failsafe}")
if lp_last[0] is not None:
    p = lp_last[0]
    print(f"  [OK] 当前局部位置 (NED):     x={p.x:.3f}m, y={p.y:.3f}m, z={p.z:.3f}m (xy_valid={p.xy_valid}, z_valid={p.z_valid})")

node.destroy_node()
rclpy.shutdown()
PY
echo "[DONE] 04 话题检查完成。下一步可运行: MODE=shadow bash 05_start_gateway.sh"
