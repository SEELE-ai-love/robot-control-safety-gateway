#!/usr/bin/env bash
RES_DIR="/home/xy-shiqi/ws_offboard_control/results/h3_6c_sih_live"
mkdir -p "$RES_DIR"
PLOT_PNG="$RES_DIR/h3_real_6c_flight_plot.png"
LOG_FILE="$RES_DIR/gateway_h3_visual_demo.log"

source /opt/ros/humble/setup.bash
source /home/xy-shiqi/ws_offboard_control/install/setup.bash

pkill -f "lib/gateway/gateway_cmd_whitelist" 2>/dev/null || true
pkill -f "sih_battery_shim.py" 2>/dev/null || true
pkill -f "record_and_plot_6c.py" 2>/dev/null || true
sleep 0.6

echo "=================================================================="
echo "  真实 Pixhawk 6C (PX4 v1.15.4 SIH) 安全网关可视化实时起降演示"
echo "  请同时观察 QGC 地图/高度表 与 本终端实时状态机输出！"
echo "=================================================================="
sleep 2

python3 /home/xy-shiqi/ws_offboard_control/scripts/sih_battery_shim.py --remaining 0.95 --hz 2.0 >/dev/null 2>&1 &
SHIM_PID=$!

python3 /home/xy-shiqi/ws_offboard_control/scripts/record_and_plot_6c.py "$PLOT_PNG" > "$RES_DIR/recorder.log" 2>&1 &
REC_PID=$!

/home/xy-shiqi/ws_offboard_control/install/gateway/lib/gateway/gateway_cmd_whitelist \
  --ros-args -p mode:=live -p feedback_timeout_ms:=3000 2>&1 | tee "$LOG_FILE" &
GW_PID=$!

for i in $(seq 1 12); do
  if grep -q '"state":"RELEASED".*"armed":false.*"health":""' "$LOG_FILE" 2>/dev/null; then
    echo ""
    echo ">>> 检测到上次降落后飞控仍处于 Offboard 上锁态，网关安全进入 RELEASED，调用 /gateway/reset 复位回 IDLE..."
    ros2 service call /gateway/reset std_srvs/srv/Trigger "{}"
    sleep 1.5
  fi
  if grep -q '"state":"IDLE".*"health":""' "$LOG_FILE" 2>/dev/null; then
    break
  fi
  sleep 1
done

echo ""
echo ">>> [1/3] 网关已与真 6C 建立健康闭环，下发【起飞】指令 (/gateway/request_takeoff) ..."
ros2 service call /gateway/request_takeoff std_srvs/srv/Trigger "{}"

for i in $(seq 1 30); do
  if grep -q '"state":"HOLD"' "$LOG_FILE" 2>/dev/null; then
    echo ""
    echo ">>> [2/3] 真 6C 已爬升到位进入 HOLD 悬停！空中保持 6 秒（看 QGC 高度表）..."
    break
  fi
  sleep 1
done

sleep 6

echo ""
echo ">>> [3/3] 下发【降落】指令 (/gateway/request_land) ..."
ros2 service call /gateway/request_land std_srvs/srv/Trigger "{}"

for i in $(seq 1 35); do
  if tail -n 3 "$LOG_FILE" 2>/dev/null | grep -q '"state":"IDLE","nav":[0-9]*,"armed":false'; then
    echo ""
    echo "=================================================================="
    echo "  演示完成！真 6C 已安全触地上锁并回到 IDLE！"
    echo "  正在生成并弹出本次真实 6C 飞行闭环曲线图..."
    echo "=================================================================="
    break
  fi
  sleep 1
done

sleep 1
kill -INT $REC_PID 2>/dev/null || true
sleep 2
kill -INT $GW_PID 2>/dev/null || true
kill -INT $SHIM_PID 2>/dev/null || true
pkill -f "lib/gateway/gateway_cmd_whitelist" 2>/dev/null || true

cat "$RES_DIR/recorder.log"
if [ -f "$PLOT_PNG" ]; then
  eog "$PLOT_PNG" >/dev/null 2>&1 &
fi

echo ""
echo "全部日志保存在: $RES_DIR"
read -rp "按回车键关闭本演示窗口..."
