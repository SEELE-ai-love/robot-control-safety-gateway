#!/usr/bin/env bash
# ==============================================================================
# 05_start_gateway.sh —— 启动冻结版安全网关 (默认安全 shadow 模式，可选实时核绑定)
# 用法:
#   bash 05_start_gateway.sh                  # 默认 mode=shadow (只审计不发控，绝对安全)
#   MODE=live bash 05_start_gateway.sh        # 开启实控模式 (需显式调用 takeoff 服务)
#   MODE=live RT_PIN=1 bash 05_start_gateway.sh  # 绑定 CPU 核心 3 + SCHED_FIFO 优先级 80
# ==============================================================================
set -euo pipefail

WS_DIR="${WS_DIR:-$HOME/ws_pi}"
MODE="${MODE:-shadow}"
FEEDBACK_TIMEOUT_MS="${FEEDBACK_TIMEOUT_MS:-1500}"
CMD_TIMEOUT_MS="${CMD_TIMEOUT_MS:-1000}"
RT_PIN="${RT_PIN:-0}"
RT_CORE="${RT_CORE:-3}"
RT_PRIO="${RT_PRIO:-80}"
LOG_DIR="${LOG_DIR:-$WS_DIR/results/ops_logs}"
mkdir -p "$LOG_DIR"

set +u
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
set -u

LOG_FILE="$LOG_DIR/gateway_${MODE}_$(date +%Y%m%d_%H%M%S).log"
echo "================================================================"
echo " [05] 启动冻结版安全网关 gateway_cmd_whitelist"
echo "      模式: MODE=${MODE} (shadow=只校验不发控 | live=允许显式授权起飞)"
echo "      超时: feedback_timeout_ms=${FEEDBACK_TIMEOUT_MS}, cmd_timeout_ms=${CMD_TIMEOUT_MS}"
echo "      日志: ${LOG_FILE}"
echo "================================================================"

CMD=(ros2 run gateway gateway_cmd_whitelist --ros-args
  -p "mode:=${MODE}"
  -p "feedback_timeout_ms:=${FEEDBACK_TIMEOUT_MS}"
  -p "cmd_timeout_ms:=${CMD_TIMEOUT_MS}")

if [[ "$RT_PIN" == "1" ]]; then
  echo "[INFO] 启用 Linux 实时调度: taskset -c ${RT_CORE} chrt -f ${RT_PRIO}"
  exec taskset -c "$RT_CORE" chrt -f "$RT_PRIO" "${CMD[@]}" 2>&1 | tee "$LOG_FILE"
else
  exec "${CMD[@]}" 2>&1 | tee "$LOG_FILE"
fi
