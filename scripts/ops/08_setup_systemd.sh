#!/usr/bin/env bash
# ==============================================================================
# 08_setup_systemd.sh —— 注册树莓派 4B 机载 systemd 服务链 (Agent -> Gateway -> Vision)
# 架构:
#   1) uav-agent.service   : MicroXRCEAgent (/dev/ttyAMA0 @ 921600, Restart=on-failure)
#   2) uav-gateway.service : 冻结版安全网关 (After=uav-agent, CPUAffinity=3, SCHED_FIFO 80, 默认 mode=shadow)
#   3) uav-vision.service  : GF100 ArUco 视觉感知节点 (After=uav-gateway, CPUAffinity=0 1 2)
#
# 用法:
#   sudo bash 08_setup_systemd.sh install    # 仅写入单元并 daemon-reload (默认不强制开机自启，安全!)
#   sudo bash 08_setup_systemd.sh status     # 查看 3 个服务状态与配置校验
#   sudo bash 08_setup_systemd.sh enable     # 启用开机自启
#   sudo bash 08_setup_systemd.sh disable    # 关闭开机自启
#   sudo bash 08_setup_systemd.sh uninstall  # 停止并卸载服务文件
# ==============================================================================
set -euo pipefail

ACTION="${1:-status}"
RUN_USER="${RUN_USER:-xy-shiqi}"
USER_HOME="$(eval echo "~${RUN_USER}")"
WS_DIR="${WS_DIR:-${USER_HOME}/ws_pi}"
AGENT_BIN="${AGENT_BIN:-${USER_HOME}/.local/bin/MicroXRCEAgent}"
UART_DEV="${UART_DEV:-/dev/ttyAMA0}"
UART_BAUD="${UART_BAUD:-921600}"
GW_MODE="${GW_MODE:-shadow}"

install_units() {
  echo "[INFO] 正在写入 systemd 服务单元 (运行用户: ${RUN_USER}, 工作空间: ${WS_DIR})..."

  cat >/etc/systemd/system/uav-agent.service <<EOF
[Unit]
Description=Robot Control Safety Gateway - Micro-XRCE-DDS Agent (PL011 @ ${UART_BAUD})
After=network-online.target dev-ttyAMA0.device
Wants=network-online.target

[Service]
Type=simple
User=${RUN_USER}
Group=dialout
Environment=ROS_DOMAIN_ID=0
ExecStart=/bin/bash -lc 'source /opt/ros/humble/setup.bash && exec ${AGENT_BIN} serial --dev ${UART_DEV} -b ${UART_BAUD}'
Restart=on-failure
RestartSec=3
CPUAffinity=2
CPUSchedulingPolicy=fifo
CPUSchedulingPriority=70
LimitMEMLOCK=infinity

[Install]
WantedBy=multi-user.target
EOF

  cat >/etc/systemd/system/uav-gateway.service <<EOF
[Unit]
Description=Robot Control Safety Gateway - Frozen C++ FSM Safety Gateway (mode=${GW_MODE})
After=uav-agent.service
Requires=uav-agent.service

[Service]
Type=simple
User=${RUN_USER}
Group=dialout
Environment=ROS_DOMAIN_ID=0
ExecStartPre=/bin/sleep 3
ExecStart=/bin/bash -lc 'source /opt/ros/humble/setup.bash && source ${WS_DIR}/install/setup.bash && exec ros2 run gateway gateway_cmd_whitelist --ros-args -p mode:=${GW_MODE} -p feedback_timeout_ms:=1500 -p cmd_timeout_ms:=1000'
Restart=on-failure
RestartSec=2
CPUAffinity=3
CPUSchedulingPolicy=fifo
CPUSchedulingPriority=80
LimitMEMLOCK=infinity

[Install]
WantedBy=multi-user.target
EOF

  cat >/etc/systemd/system/uav-vision.service <<EOF
[Unit]
Description=Robot Control Safety Gateway - GF100 ArUco Perception Node
After=uav-gateway.service
Wants=uav-gateway.service

[Service]
Type=simple
User=${RUN_USER}
Group=video
Environment=ROS_DOMAIN_ID=0
ExecStartPre=-/usr/bin/v4l2-ctl -d /dev/camera_gf100 --set-ctrl=exposure_dynamic_framerate=0
ExecStart=/bin/bash -lc 'source /opt/ros/humble/setup.bash && source ${WS_DIR}/install/setup.bash && exec ros2 run perception perception_node --ros-args -p camera_device:=/dev/camera_gf100 -p width:=640 -p height:=480 -p fps:=60 -p fourcc:=MJPG -p calibration_file:=${WS_DIR}/src/perception/config/gf100_intrinsics.yaml'
Restart=on-failure
RestartSec=3
CPUAffinity=0 1

[Install]
WantedBy=multi-user.target
EOF

  systemctl daemon-reload
  echo "[OK] 3 个 systemd 服务已注册 (uav-agent / uav-gateway / uav-vision)，当前保持 disabled 以避免干扰手动实验。"
  echo "     使用 systemd-analyze verify 校验语法..."
  systemd-analyze verify /etc/systemd/system/uav-agent.service /etc/systemd/system/uav-gateway.service /etc/systemd/system/uav-vision.service 2>&1 || true
  echo "     如需开启开机自启: sudo bash $0 enable"
}

case "$ACTION" in
  install)
    install_units
    ;;
  status)
    systemctl status --no-pager uav-agent.service uav-gateway.service uav-vision.service || true
    ;;
  enable)
    systemctl enable uav-agent.service uav-gateway.service uav-vision.service
    echo "[OK] 已启用开机自启。"
    ;;
  disable)
    systemctl disable uav-vision.service uav-gateway.service uav-agent.service || true
    echo "[OK] 已取消开机自启。"
    ;;
  uninstall)
    systemctl stop uav-vision.service uav-gateway.service uav-agent.service 2>/dev/null || true
    systemctl disable uav-vision.service uav-gateway.service uav-agent.service 2>/dev/null || true
    rm -f /etc/systemd/system/uav-agent.service /etc/systemd/system/uav-gateway.service /etc/systemd/system/uav-vision.service
    systemctl daemon-reload
    echo "[OK] 已卸载 3 个 systemd 服务。"
    ;;
  *)
    echo "用法: sudo bash $0 {install|status|enable|disable|uninstall}"
    exit 1
    ;;
esac
