#!/usr/bin/env bash
# Stage 4 Test 3 Runner: DDS QoS Contrast + Linux Real-Time Scheduling Benchmark (Pi 4B ARM64)
set -euo pipefail

OUT_DIR="/home/xy-shiqi/ws_pi/results/stage4_pi4b"
mkdir -p "$OUT_DIR"

echo "=== [1/2] Running ROS 2 Fast-DDS QoS Benchmark ==="
set +u
source /opt/ros/humble/setup.bash
source /home/xy-shiqi/ws_pi/install/setup.bash
set -u
python3 /home/xy-shiqi/ws_pi/scripts/bench_qos_pi4b.py

echo ""
echo "=== [2/2] Compiling & Running C POSIX 20Hz RT Scheduling Jitter Benchmark ==="
gcc -O2 -Wall /home/xy-shiqi/ws_pi/scripts/bench_rt_sched_pi4b.c -o /tmp/bench_rt_sched_pi4b -lm -lrt

TICKS="${RT_TICKS:-600}"  # 600 ticks @ 20Hz = 30.0s per case

echo "--- Case 1: CFS (SCHED_OTHER) Idle Baseline ($TICKS ticks @ 20Hz) ---"
JSON_IDLE=$(/tmp/bench_rt_sched_pi4b "$OUT_DIR/rt_cfs_idle.csv" "$TICKS" 0)
echo "  $JSON_IDLE"

echo "--- Starting stress-ng (--cpu 4 --cpu-load 95 --vm 1 --vm-bytes 128M) ---"
stress-ng --cpu 4 --cpu-load 95 --vm 1 --vm-bytes 128M --timeout 90s >/dev/null 2>&1 &
STRESS_PID=$!
trap 'kill "$STRESS_PID" 2>/dev/null || true' EXIT
sleep 2

echo "--- Case 2: Default CFS (SCHED_OTHER) Under 4-Core 95% Load ($TICKS ticks @ 20Hz) ---"
JSON_CFS=$(/tmp/bench_rt_sched_pi4b "$OUT_DIR/rt_cfs_stress.csv" "$TICKS" 0)
echo "  $JSON_CFS"

echo "--- Case 3: Tuned SCHED_FIFO(80) + Core-3 Pinning + mlockall Under Load ($TICKS ticks @ 20Hz) ---"
JSON_FIFO=$(taskset -c 3 chrt -f 80 /tmp/bench_rt_sched_pi4b "$OUT_DIR/rt_fifo_pin_stress.csv" "$TICKS" 1)
echo "  $JSON_FIFO"

kill "$STRESS_PID" 2>/dev/null || true
wait "$STRESS_PID" 2>/dev/null || true

TEMP_NOW=$(vcgencmd measure_temp 2>/dev/null || echo "N/A")
THROT_NOW=$(vcgencmd get_throttled 2>/dev/null || echo "N/A")

python3 - <<PY
import json
out = {
    "platform": "Raspberry Pi 4B ARM64 (Ubuntu 22.04.5, kernel 5.15.0-1061-raspi SMP PREEMPT)",
    "loop_hz": 20.0,
    "period_ms": 50.0,
    "stress_cmd": "stress-ng --cpu 4 --cpu-load 95 --vm 1 --vm-bytes 128M",
    "post_temp": "$TEMP_NOW",
    "post_throttled": "$THROT_NOW",
    "cases": {
        "cfs_idle": json.loads('''$JSON_IDLE'''),
        "cfs_stress": json.loads('''$JSON_CFS'''),
        "fifo_pin_stress": json.loads('''$JSON_FIFO'''),
    },
}
with open("$OUT_DIR/rt_sched_summary.json", "w", encoding="utf-8") as f:
    json.dump(out, f, indent=2)
print("=== RT SCHED SUMMARY WRITTEN ===")
print(json.dumps(out, indent=2))
PY
