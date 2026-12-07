#!/usr/bin/env bash
# ==============================================================================
# 02_install_agent.sh —— 检查并安装 Micro-XRCE-DDS-Agent (ARM64 适配)
# 说明: 优先检测已安装的 ~/.local/bin/MicroXRCEAgent；若未安装，给出离线/系统
#       Fast-DDS 链接编译方式（避免树莓派直连 GitHub superbuild 超时）。
# ==============================================================================
set -euo pipefail

AGENT_BIN="${AGENT_BIN:-$HOME/.local/bin/MicroXRCEAgent}"
SRC_DIR="${SRC_DIR:-$HOME/src/Micro-XRCE-DDS-Agent}"

echo "================================================================"
echo " [02] Micro-XRCE-DDS-Agent 检查与安装向导"
echo "================================================================"

if [[ -x "$AGENT_BIN" ]]; then
  echo "[OK] 已检测到 MicroXRCEAgent: $AGENT_BIN"
  "$AGENT_BIN" --help 2>&1 | head -n 6 || true
  exit 0
fi

if command -v MicroXRCEAgent >/dev/null 2>&1; then
  echo "[OK] 系统 PATH 中已存在 MicroXRCEAgent: $(command -v MicroXRCEAgent)"
  exit 0
fi

echo "[INFO] 未检测到 MicroXRCEAgent，准备基于 ROS 2 Humble 系统 Fast-DDS/spdlog 源码编译..."
sudo apt-get update
sudo apt-get install -y git cmake build-essential libspdlog-dev

mkdir -p "$(dirname "$SRC_DIR")"
if [[ ! -d "$SRC_DIR" ]]; then
  git clone --depth 1 --branch v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$SRC_DIR"
fi

set +u
source /opt/ros/humble/setup.bash
set -u

BUILD_DIR="$SRC_DIR/build"
mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"
cmake .. \
  -DCMAKE_INSTALL_PREFIX="$HOME/.local" \
  -DUAGENT_USE_SYSTEM_FASTDDS=ON \
  -DUAGENT_USE_SYSTEM_FASTCDR=ON \
  -DUAGENT_USE_SYSTEM_LOGGER=ON \
  -DUAGENT_BUILD_TESTS=OFF
make -j"$(nproc)"
make install

echo "[OK] 安装完成: $AGENT_BIN"
echo "请确认 PATH 包含 \$HOME/.local/bin，下一步可运行: bash 03_start_agent.sh"
