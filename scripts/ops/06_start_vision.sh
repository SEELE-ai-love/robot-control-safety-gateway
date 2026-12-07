#!/usr/bin/env bash
# ==============================================================================
# 06_start_vision.sh —— 启动 GF100 ArUco 视觉感知节点 + 跟随任务节点
# 说明: 视觉链路严格遵守职责隔离，只发布 /gateway/cmd，不直接发布任何 /fmu/in/* 话题。
# 用法: bash 06_start_vision.sh
# ==============================================================================
set -euo pipefail

WS_DIR="${WS_DIR:-$HOME/ws_pi}"
CAM_DEV="${CAM_DEV:-/dev/camera_gf100}"
CALIB_FILE="${CALIB_FILE:-$WS_DIR/src/perception/config/gf100_intrinsics.yaml}"
LOG_DIR="${LOG_DIR:-$WS_DIR/results/ops_logs}"
mkdir -p "$LOG_DIR"

if [[ ! -e "$CAM_DEV" ]]; then
  echo "[FAIL] 找不到摄像头设备 $CAM_DEV，请检查 USB 连接或 udev 规则。"
  exit 1
fi

set +u
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
set -u

echo "================================================================"
echo " [06] 启动视觉感知 (perception_node) + 跟踪控制 (mission_follow_node)"
echo "      摄像头: ${CAM_DEV} (640x480 MJPG, exposure_dynamic_framerate=0)"
echo "      内参表: ${CALIB_FILE}"
echo "================================================================"

v4l2-ctl -d "$CAM_DEV" --set-ctrl=exposure_dynamic_framerate=0 2>/dev/null || true

TS="$(date +%Y%m%d_%H%M%S)"
ros2 run perception perception_node --ros-args \
  -p "camera_device:=${CAM_DEV}" \
  -p width:=640 -p height:=480 -p fps:=60 -p fourcc:=MJPG \
  -p "calibration_file:=${CALIB_FILE}" \
  >"$LOG_DIR/perception_${TS}.log" 2>&1 &
PERC_PID=$!

trap 'echo "[INFO] 正在停止视觉节点..."; kill "$PERC_PID" 2>/dev/null || true' EXIT INT TERM
sleep 1.5
echo "[OK] perception_node 已在后台运行 (PID=${PERC_PID})，启动 mission_follow_node..."
ros2 run mission_follow mission_follow_node 2>&1 | tee "$LOG_DIR/mission_follow_${TS}.log"
