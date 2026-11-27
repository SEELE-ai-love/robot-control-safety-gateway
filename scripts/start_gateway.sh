#!/usr/bin/env bash
set -euo pipefail

WS_DIR="${WS_DIR:-$HOME/ws_offboard_control}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

usage() {
  cat <<EOF
用法:
  $0 sitl                         # 一键启动 4 分屏 tmux SITL 仿真演示
  $0 hardware [串口] [波特率]      # 树莓派+Pixhawk 6C 串口联调 (默认 /dev/ttyUSB0 921600)
  $0 test                         # 仅运行离线编译与 9 项 GoogleTest 单元测试
  $0 stop                         # 关闭 tmux 演示会话
EOF
}

case "${1:-}" in
  sitl)
    exec bash "$SCRIPT_DIR/demo_tmux.sh"
    ;;
  hardware)
    DEV="${2:-/dev/ttyUSB0}"
    BAUD="${3:-921600}"
    if [[ ! -e "$DEV" ]]; then
      echo "Error: 串口设备 $DEV 不存在，请检查 USB-TTL 接线或 udev 规则。"
      exit 1
    fi
    LOG_DIR="$WS_DIR/log/runs/hw_$(date +%Y%m%d_%H%M%S)"
    mkdir -p "$LOG_DIR"
    AGENT_BIN="$HOME/.local/bin/MicroXRCEAgent"
    [[ -x "$AGENT_BIN" ]] || AGENT_BIN="$(command -v MicroXRCEAgent)"

    echo "启动硬件模式: $DEV @ $BAUD | 日志: $LOG_DIR"
    "$AGENT_BIN" serial --dev "$DEV" -b "$BAUD" >"$LOG_DIR/agent.log" 2>&1 &
    AGENT_PID=$!
    trap 'kill "$AGENT_PID" 2>/dev/null || true' EXIT INT TERM
    sleep 1

    set +u
    source /opt/ros/humble/setup.bash
    source "$WS_DIR/install/setup.bash"
    set -u
    ros2 run gateway gateway_cmd_whitelist 2>&1 | tee "$LOG_DIR/gateway.log"
    ;;
  test)
    set +u
    source /opt/ros/humble/setup.bash
    source "$WS_DIR/install/setup.bash"
    set -u
    cd "$WS_DIR"
    colcon build --packages-select gateway
    ./build/gateway/test_gateway_fsm
    ;;
  stop)
    tmux kill-session -t px4_gateway 2>/dev/null || echo "No active px4_gateway session."
    ;;
  *)
    usage
    exit 1
    ;;
esac
