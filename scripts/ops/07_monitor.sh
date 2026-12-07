#!/usr/bin/env bash
# ==============================================================================
# 07_monitor.sh —— 树莓派 4B 机载实时监控看板 (温度/降频/CPU/内存 + 6C 链路状态)
# 用法: bash 07_monitor.sh [刷新间隔秒, 默认 1]
# ==============================================================================
set -euo pipefail

INTERVAL="${1:-1}"
WS_DIR="${WS_DIR:-$HOME/ws_pi}"

set +u
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
set -u

echo "================================================================"
echo " [07] 树莓派 4B + Pixhawk 6C 综合运行监控 (按 Ctrl+C 退出)"
echo "================================================================"

python3 - "$INTERVAL" <<'PY'
import json, re, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus, TimesyncStatus

interval = float(sys.argv[1])
rclpy.init()
node = Node("ops_live_monitor")
qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)

state = {"lp_cnt": 0, "lp": None, "vs": None, "rtt_ms": None, "cam": {}}

def on_lp(m):
    state["lp_cnt"] += 1
    state["lp"] = m
def on_vs(m):
    state["vs"] = m
def on_ts(m):
    state["rtt_ms"] = m.round_trip_time / 1000.0
def on_cam(m):
    try:
        state["cam"] = json.loads(m.data)
    except Exception:
        pass

node.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", on_lp, qos)
node.create_subscription(VehicleStatus, "/fmu/out/vehicle_status", on_vs, qos)
node.create_subscription(TimesyncStatus, "/fmu/out/timesync_status", on_ts, qos)
node.create_subscription(String, "/perception/stats", on_cam, 10)

def sys_info():
    temp = "N/A"
    throt = "N/A"
    try:
        temp = subprocess.check_output(["vcgencmd", "measure_temp"], text=True, timeout=1).strip()
        throt = subprocess.check_output(["vcgencmd", "get_throttled"], text=True, timeout=1).strip()
    except Exception:
        pass
    mem = {}
    with open("/proc/meminfo") as f:
        for line in f:
            k, v = line.split(":", 1)
            mem[k.strip()] = int(v.strip().split()[0])
    used_mb = (mem["MemTotal"] - mem.get("MemAvailable", mem["MemFree"])) / 1024.0
    return temp, throt, used_mb

t_prev = time.monotonic()
try:
    while True:
        rclpy.spin_once(node, timeout_sec=0.05)
        now = time.monotonic()
        if now - t_prev >= interval:
            dt = now - t_prev
            hz = state["lp_cnt"] / dt
            state["lp_cnt"] = 0
            t_prev = now
            temp, throt, mem_mb = sys_info()
            lp = state["lp"]
            vs = state["vs"]
            cam = state["cam"]
            pos_s = f"({lp.x:+.2f},{lp.y:+.2f},{lp.z:+.2f})" if lp else "(无数据)"
            arm_s = ("ARMED" if vs.arming_state == 2 else "DISARMED") + f"/nav={vs.nav_state}" if vs else "离线"
            rtt_s = f"{state['rtt_ms']:.2f}ms" if state["rtt_ms"] is not None else "N/A"
            cam_s = f"{cam.get('fps',0):.1f}fps/{cam.get('proc_ms',0):.1f}ms" if cam else "未运行"
            print(f"[{time.strftime('%H:%M:%S')}] Pi4B {temp} {throt} Mem={mem_mb:.0f}MB | "
                  f"6C {arm_s} {hz:5.1f}Hz RTT={rtt_s} pos={pos_s} | Cam={cam_s}", flush=True)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
