#!/usr/bin/env bash
set -euo pipefail

SESSION="px4_gateway"
WS_DIR="${WS_DIR:-$HOME/ws_offboard_control}"
LOG_DIR="$WS_DIR/log/runs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"

if ! command -v tmux >/dev/null 2>&1; then
  echo "Error: tmux not installed. Run: sudo apt install -y tmux"
  exit 1
fi

if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "Session '$SESSION' already running. Attaching..."
  exec tmux attach -t "$SESSION"
fi

ROS_SETUP="source /opt/ros/humble/setup.bash && source $WS_DIR/install/setup.bash"
AGENT_BIN="$HOME/.local/bin/MicroXRCEAgent"
if [[ ! -x "$AGENT_BIN" ]]; then
  AGENT_BIN="$(command -v MicroXRCEAgent || echo MicroXRCEAgent)"
fi

# Create 2x2 grid:
# +-----------------+-----------------+
# | 0: PX4 SITL     | 1: XRCE Agent   |
# +-----------------+-----------------+
# | 2: Gateway Node | 3: Control Menu |
# +-----------------+-----------------+
tmux new-session -d -s "$SESSION" -n demo
tmux set-option -t "$SESSION" mouse on
tmux set-option -t "$SESSION" pane-border-status top

tmux split-window -h -t "$SESSION:demo.0"
tmux split-window -v -t "$SESSION:demo.0"
tmux split-window -v -t "$SESSION:demo.1"
tmux select-layout -t "$SESSION:demo" tiled

tmux select-pane -t "$SESSION:demo.0" -T "1. PX4 SITL + Gazebo"
tmux select-pane -t "$SESSION:demo.1" -T "2. MicroXRCEAgent (UDP 8888)"
tmux select-pane -t "$SESSION:demo.2" -T "3. Gateway (9-State FSM + Whitelist)"
tmux select-pane -t "$SESSION:demo.3" -T "4. Control & Demo Panel"

tmux send-keys -t "$SESSION:demo.0" "cd $WS_DIR && ./start_sitl.sh" C-m
tmux send-keys -t "$SESSION:demo.1" "$AGENT_BIN udp4 -p 8888 2>&1 | tee $LOG_DIR/agent.log" C-m
tmux send-keys -t "$SESSION:demo.2" "$ROS_SETUP && ros2 run gateway gateway_cmd_whitelist 2>&1 | tee $LOG_DIR/gateway.log" C-m

MENU_CMD="$ROS_SETUP && clear && cat <<'MENU'
========================================================
  PX4 Offboard Safety Gateway - 一键演示控制面板
  日志目录: $LOG_DIR
========================================================
[1] 切入 Live 模式:
    ros2 param set /gateway mode Live

[2] 一次性起飞授权 (IDLE->PRESTREAM->WAIT_ARM->TAKEOFF->HOLD):
    ros2 service call /gateway/request_takeoff std_srvs/srv/Trigger \"{}\"

[3] 使能任务 + 启动上游位置流 (HOLD->MISSION):
    ros2 service call /gateway/enable_mission std_srvs/srv/Trigger \"{}\"
    python3 $WS_DIR/scripts/mission_pub.py normal

[4] 故障注入 (R4旧时间戳 / R1 NaN / R2越界 / R3跳变):
    python3 $WS_DIR/scripts/mission_pub.py stale
    python3 $WS_DIR/scripts/mission_pub.py nan

[5] 请求降落 (LANDING -> 自动上锁回 IDLE):
    ros2 service call /gateway/request_land std_srvs/srv/Trigger \"{}\"

[6] 故障/让权后显式复位 (仅限在地未解锁):
    ros2 service call /gateway/reset std_srvs/srv/Trigger \"{}\"

退出整个演示: tmux kill-session -t $SESSION
========================================================
MENU"

tmux send-keys -t "$SESSION:demo.3" "$MENU_CMD" C-m
tmux select-pane -t "$SESSION:demo.3"

exec tmux attach -t "$SESSION"
