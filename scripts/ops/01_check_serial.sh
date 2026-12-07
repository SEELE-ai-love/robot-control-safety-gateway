#!/usr/bin/env bash
# ==============================================================================
# 01_check_serial.sh —— 树莓派 4B 硬件串口 (PL011)、摄像头 udev 与供电健康自检
# 用法: bash 01_check_serial.sh [/dev/ttyAMA0] [921600]
# ==============================================================================
set -euo pipefail

UART_DEV="${1:-/dev/ttyAMA0}"
UART_BAUD="${2:-921600}"
CAM_DEV="${CAM_DEV:-/dev/camera_gf100}"

echo "================================================================"
echo " [01] 树莓派 4B 串口 / 摄像头 / 供电环境一键自检"
echo "================================================================"

echo "[1/5] 检查设备节点与符号链接:"
ls -l /dev/serial0 "$UART_DEV" 2>/dev/null || {
  echo "[FAIL] 未找到 $UART_DEV，请确认 /boot/firmware/config.txt 已启用 dtoverlay=disable-bt 并重启。"
  exit 1
}
if [[ -L /dev/serial0 ]]; then
  TARGET=$(readlink -f /dev/serial0)
  echo "  -> /dev/serial0 指向 $TARGET"
  if [[ "$TARGET" != "/dev/ttyAMA0" ]]; then
    echo "  [WARN] /dev/serial0 当前未指向 PL011 (/dev/ttyAMA0)，建议禁用蓝牙以避免 mini-UART 时钟漂移。"
  fi
fi

echo "[2/5] 检查当前用户串口组权限与串口控制台占用:"
if id -nG "$USER" | grep -qw dialout; then
  echo "  [OK] 用户 $USER 已加入 dialout 组"
else
  echo "  [WARN] 用户 $USER 不在 dialout 组，可执行: sudo usermod -aG dialout $USER"
fi
if grep -q "console=serial0\|console=ttyAMA0" /proc/cmdline; then
  echo "  [WARN] /proc/cmdline 仍包含串口控制台，请从 /boot/firmware/cmdline.txt 移除 console=serial0,115200"
else
  echo "  [OK] 内核 cmdline 未占用串口控制台"
fi

echo "[3/5] 探测 Pixhawk 6C TELEM2 原始串口帧 (${UART_DEV} @ ${UART_BAUD}):"
if fuser "$UART_DEV" >/dev/null 2>&1; then
  echo "  [INFO] $UART_DEV 已被进程占用 (如 MicroXRCEAgent 正在运行)，跳过裸读探测。"
else
  python3 - "$UART_DEV" "$UART_BAUD" <<'PY'
import sys, time, serial
dev, baud = sys.argv[1], int(sys.argv[2])
ser = serial.Serial(dev, baud, timeout=1.0)
time.sleep(0.2)
data = ser.read(64)
ser.close()
has_hdlc = (0x7E in data)
print(f"  收到字节数={len(data)} | 检测到 uXRCE HDLC 帧头(0x7E)={has_hdlc}")
if data:
    print(f"  前 24 字节十六进制: {data[:24].hex()}")
if not data:
    print("  [WARN] 未收到飞控数据，请检查: 1) TX/RX 交叉接线 (Pin8->RX, Pin10->TX, Pin6->GND)  2) 6C 参数 SER_TEL2_BAUD=921600")
PY
fi

echo "[4/5] 检查 GF100 USB 摄像头固定设备 (${CAM_DEV}):"
if [[ -e "$CAM_DEV" ]]; then
  ls -l "$CAM_DEV"
  echo "  [OK] GF100 摄像头在线 -> $(readlink -f "$CAM_DEV")"
else
  echo "  [WARN] 未检测到 $CAM_DEV，当前视频设备: $(ls /dev/video* 2>/dev/null || echo 无)"
fi

echo "[5/5] 检查树莓派供电欠压/温控降频标志 (vcgencmd):"
if command -v vcgencmd >/dev/null 2>&1; then
  echo "  温度: $(vcgencmd measure_temp)"
  THROT=$(vcgencmd get_throttled)
  echo "  状态: $THROT (0x0 表示供电与散热完全正常)"
else
  echo "  [INFO] 未安装 vcgencmd，读取 sysfs 温度: $(awk '{printf "%.1fC\n", $1/1000}' /sys/class/thermal/thermal_zone0/temp)"
fi
echo "[DONE] 01 自检完成。下一步可运行: bash 03_start_agent.sh"
