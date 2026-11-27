#!/usr/bin/env bash
set -euo pipefail

WS="/home/xy-shiqi/ws_offboard_control"
RES_DIR="$WS/results/stage3_hil"
mkdir -p "$RES_DIR"
GW_LOG="$RES_DIR/manual_f9_f10_gateway.log"
REPORT="$RES_DIR/manual_f9_f10_summary.txt"

set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
set -u

cleanup() {
  echo ""
  echo ">>> 正在清理后台进程..."
  kill "${GW_PID:-}" 2>/dev/null || true
  kill "${SHIM_PID:-}" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "=================================================================="
echo "  现场 10 分钟实操：物理拔串口线 (真 F9) + 飞控断电重启 (真 F10)"
echo "=================================================================="

# 1. 确认终端 1 的 MicroXRCEAgent 已经连上 6C
echo "[检查] 确认终端 1 的 MicroXRCEAgent 已收到 /fmu/out/vehicle_local_position ..."
if ! ros2 topic list 2>/dev/null | grep -q "/fmu/out/vehicle_local_position"; then
  echo "[提示] 还没检测到 /fmu/out/vehicle_local_position！"
  echo "       请先在【终端 1】运行："
  echo "       ~/.local/bin/MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 460800 -v 4"
  echo "       等终端 1 刷出 create_publisher / datawriter 后（约 5~8 秒），再重新运行本脚本。"
  exit 1
fi
echo "[OK] 串口握手已完成，6C 遥测在线！"

# 2. 启动 SIH 电池补丁 + 冻结安全网关 v1.0
pkill -9 -f "[g]ateway_cmd_whitelist" 2>/dev/null || true
pkill -9 -f "[s]ih_battery_shim" 2>/dev/null || true
sleep 0.4

python3 "$WS/scripts/sih_battery_shim.py" --remaining 0.95 --hz 2.0 >/dev/null 2>&1 &
SHIM_PID=$!

"$WS/install/gateway/lib/gateway/gateway_cmd_whitelist" \
  --ros-args -p mode:=live -p feedback_timeout_ms:=3000 > "$GW_LOG" 2>&1 &
GW_PID=$!

echo "[启动] 等待冻结安全网关 v1.0 进入健康 IDLE ..."
for i in $(seq 1 20); do
  if grep -q '"state":"RELEASED".*"armed":false.*"health":""' "$GW_LOG" 2>/dev/null || \
     grep -q '"state":"FAULT".*"armed":false.*"health":""' "$GW_LOG" 2>/dev/null; then
    ros2 service call /gateway/reset std_srvs/srv/Trigger "{}" >/dev/null 2>&1 || true
    sleep 1
  fi
  if tail -n 5 "$GW_LOG" 2>/dev/null | grep -q '"state":"IDLE".*"health":""'; then
    break
  fi
  sleep 0.8
done

echo "[OK] 网关已进入健康 IDLE（实时日志保存于 $GW_LOG）。"
echo ""
read -rp ">>> [步骤 1] 按回车让真实 Pixhawk 6C 起飞到 2.5m 悬停 (HOLD)..."
ros2 service call /gateway/request_takeoff std_srvs/srv/Trigger "{}"

echo "等待真机 6C 爬升稳定进入 HOLD ..."
REACHED_HOLD=0
for i in $(seq 1 35); do
  if grep -q "state TAKEOFF -> HOLD" "$GW_LOG" 2>/dev/null; then
    REACHED_HOLD=1
    echo ">>> [已悬停] 真实 6C 已进入空中 HOLD！(当前高度约 2.5m)"
    break
  fi
  if grep -q "state TAKEOFF -> FAULT" "$GW_LOG" 2>/dev/null; then
    echo "[注意] 起飞超时进入了 FAULT（通常是 QGC 虚拟摇杆干扰或上次残留在 Offboard 态）。"
    echo "       请关闭 QGC 并给 6C 重新插拔一次 Type-C 供电后重跑本脚本！"
    exit 1
  fi
  sleep 0.8
done
if [[ "$REACHED_HOLD" -ne 1 ]]; then
  echo "[注意] 未在 28s 内进入 HOLD，请检查日志: $GW_LOG"
  exit 1
fi

# =================== 物理 F9：真拔串口杜邦线 ===================
echo ""
echo "=================================================================="
echo "  [实验 F9：亲手物理拔串口线]"
echo "  请准备拔掉 CH340 模块上 TX 或 RX 任意一根【杜邦线】"
echo "  (注意：CH340 的 USB 头保留插在电脑上，只拔杜邦线，模拟机载串口断线)"
echo "=================================================================="
read -rp ">>> 拔掉杜邦线的同时按一下回车（开始精确计时）..."
T_F9_PULL=$(date +%s%3N)
START_LINE=$(wc -l < "$GW_LOG")

echo "正在盯紧网关状态机（预期 ~2.5~3.0s 内报 R6 进 FAULT）..."
F9_LINE=""
for i in $(seq 1 100); do
  F9_LINE=$(tail -n +"$((START_LINE + 1))" "$GW_LOG" | grep -m1 "state HOLD -> FAULT" || true)
  if [[ -n "$F9_LINE" ]]; then
    T_F9_DET=$(date +%s%3N)
    F9_MS=$((T_F9_DET - T_F9_PULL))
    echo ""
    echo ">>> [F9 检出成功!] 物理拔线后耗时: ${F9_MS} ms"
    echo "    网关原日志: $F9_LINE"
    break
  fi
  sleep 0.1
done

echo ""
echo "保持断线约 5 秒，让 Pixhawk 6C 内部的 STM32H7 独立执行 COM_OF_LOSS_T 自动着陆保护..."
sleep 5
echo ""
read -rp ">>> 现在把刚才拔掉的【杜邦线插回原位】，然后按回车（同时盯紧终端 1 看重新握手！）..."
T_F9_PLUG=$(date +%s%3N)

echo "等待 6C 自动完成重连握手（通常 5~15 秒，看终端 1 会重新刷出 create_client -> create_publisher）..."
RECON_OK=0
for i in $(seq 1 35); do
  if tail -n 3 "$GW_LOG" 2>/dev/null | grep -q '"health":""'; then
    T_F9_REC=$(date +%s%3N)
    F9_REC_S=$(awk "BEGIN {printf \"%.2f\", ($T_F9_REC - $T_F9_PLUG)/1000.0}")
    RECON_OK=1
    echo ">>> [F9 物理插回重连成功!] 插回后耗时: ${F9_REC_S} s"
    break
  fi
  sleep 0.5
done

echo "--- 查看断链期间 6C 自身是否已自主降落并上锁 ---"
timeout 4s ros2 topic echo --once /fmu/out/vehicle_local_position | grep -E "^(x|y|z):" || true
timeout 4s ros2 topic echo --once /fmu/out/vehicle_status | grep -E "nav_state:|arming_state:|failsafe:" || true

ros2 service call /gateway/reset std_srvs/srv/Trigger "{}" >/dev/null 2>&1 || true
sleep 1

# =================== 物理 F10：6C 断电重启 ===================
echo ""
echo "=================================================================="
echo "  [实验 F10：亲手给 Pixhawk 6C 断电重启]"
echo "  请直接拔掉 Pixhawk 6C 的 Type-C 供电线，等 2 秒后再插回！"
echo "  (同时盯紧终端 1，听见 6C 启动音后看它瞬间自动重新握手)"
echo "=================================================================="
read -rp ">>> 拔掉 6C Type-C 线时按回车开始记录..."
T_F10_OFF=$(date +%s%3N)
L_F10=$(wc -l < "$GW_LOG")

echo "1) 等待网关检测到飞控断电 (R6 health 异常)..."
for i in $(seq 1 80); do
  if tail -n +"$((L_F10 + 1))" "$GW_LOG" | grep -q '"health":"R6'; then
    T_F10_DET=$(date +%s%3N)
    F10_DET_MS=$((T_F10_DET - T_F10_OFF))
    echo ">>> [F10 断电检出!] 耗时: ${F10_DET_MS} ms"
    break
  fi
  sleep 0.1
done

echo "2) 请插回 6C 的 Type-C 线（如尚未插回），等待飞控启动并自动恢复健康闭环（最多等 45 秒）..."
L_F10_AFTER_DET=$(wc -l < "$GW_LOG")
for i in $(seq 1 90); do
  if tail -n +"$((L_F10_AFTER_DET + 1))" "$GW_LOG" 2>/dev/null | tail -n 1 | grep -q '"health":""'; then
    T_F10_UP=$(date +%s%3N)
    F10_UP_S=$(awk "BEGIN {printf \"%.2f\", ($T_F10_UP - $T_F10_OFF)/1000.0}")
    echo ">>> [F10 飞控重启恢复成功!] 从断电到重新恢复健康闭环总耗时: ${F10_UP_S} s"
    break
  fi
  sleep 0.5
done

ros2 service call /gateway/reset std_srvs/srv/Trigger "{}" >/dev/null 2>&1 || true

cat <<EOF > "$REPORT"
Manual Physical F9/F10 Lab Summary ($(date -Iseconds))
F9_physical_unplug_detect_ms=${F9_MS:-NA}
F9_physical_replug_recover_s=${F9_REC_S:-NA}
F9_transition_line=${F9_LINE:-NA}
F10_power_cycle_detect_ms=${F10_DET_MS:-NA}
F10_power_cycle_full_recover_s=${F10_UP_S:-NA}
EOF

echo ""
echo "=================================================================="
echo "  全部实操完成！本次亲手实测记录已保存至："
echo "  $REPORT"
echo "=================================================================="
cat "$REPORT"
