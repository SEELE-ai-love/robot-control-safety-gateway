#!/usr/bin/env bash
# ==============================================================================
# 03_start_agent.sh —— 启动 Micro-XRCE-DDS-Agent 串口桥接 (PL011 @ 921600)
# 用法:
#   bash 03_start_agent.sh                  # 默认 /dev/ttyAMA0 @ 921600
#   RT_PRIO=70 bash 03_start_agent.sh       # 开启 SCHED_FIFO 实时优先级
# ==============================================================================
set -euo pipefail

UART_DEV="${1:-${UART_DEV:-/dev/ttyAMA0}}"
UART_BAUD="${2:-${UART_BAUD:-921600}}"
RT_PRIO="${RT_PRIO:-0}"
AGENT_BIN="${AGENT_BIN:-$HOME/.local/bin/MicroXRCEAgent}"
[[ -x "$AGENT_BIN" ]] || AGENT_BIN="$(command -v MicroXRCEAgent)"
LOG_DIR="${LOG_DIR:-$HOME/ws_pi/results/ops_logs}"
mkdir -p "$LOG_DIR"

if [[ ! -e "$UART_DEV" ]]; then
  echo "[FAIL] 串口设备不存在: $UART_DEV (请先运行 01_check_serial.sh 排查)"
  exit 1
fi

if pgrep -f "MicroXRCEAgent.*${UART_DEV}" >/dev/null 2>&1; then
  echo "[WARN] 检测到已有 MicroXRCEAgent 正在占用 ${UART_DEV}:"
  pgrep -af "MicroXRCEAgent.*${UART_DEV}"
  echo "       如需重启，请先手动停止旧进程 (注意避免在初始化对时 3~5 秒内强杀)。"
  exit 1
fi

set +u
source /opt/ros/humble/setup.bash
set -u

LOG_FILE="$LOG_DIR/agent_$(date +%Y%m%d_%H%M%S).log"
echo "================================================================"
echo " [03] 启动 MicroXRCEAgent: ${UART_DEV} @ ${UART_BAUD} bps"
echo "      日志文件: ${LOG_FILE}"
echo "================================================================"

if [[ "$RT_PRIO" -gt 0 ]]; then
  echo "[INFO] 启用 SCHED_FIFO 优先级 ${RT_PRIO}"
  exec chrt -f "$RT_PRIO" "$AGENT_BIN" serial --dev "$UART_DEV" -b "$UART_BAUD" 2>&1 | tee "$LOG_FILE"
else
  exec "$AGENT_BIN" serial --dev "$UART_DEV" -b "$UART_BAUD" 2>&1 | tee "$LOG_FILE"
fi
