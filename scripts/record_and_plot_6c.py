#!/usr/bin/env python3
"""Record live Pixhawk 6C (SIH) ROS 2 telemetry during H3 flight and plot a Chinese verification PNG."""
import json
import os
import signal
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib import font_manager
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus, TrajectorySetpoint

NAV_NAMES = {4: "AUTO_LOITER", 14: "OFFBOARD", 18: "AUTO_LAND", 2: "POSCTL", 0: "MANUAL"}
NAV_COLORS = {4: "#f59e0b", 14: "#2563eb", 18: "#dc2626", 2: "#10b981"}


class TelemetryRecorder(Node):
    def __init__(self):
        super().__init__("h3_6c_telemetry_recorder")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.t0 = time.monotonic()
        self.lp = []   # (t, x, y, alt, vz)
        self.sp = []   # (t, x, y, alt)
        self.st = []   # (t, nav, arm)

        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self.cb_lp, qos)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status", self.cb_st, qos)
        self.create_subscription(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", self.cb_sp, 10)

    def cb_lp(self, m: VehicleLocalPosition):
        self.lp.append((time.monotonic() - self.t0, float(m.x), float(m.y), float(-m.z), float(-m.vz)))

    def cb_sp(self, m: TrajectorySetpoint):
        p = m.position
        self.sp.append((time.monotonic() - self.t0, float(p[0]), float(p[1]), float(-p[2])))

    def cb_st(self, m: VehicleStatus):
        self.st.append((time.monotonic() - self.t0, int(m.nav_state), int(m.arming_state)))


def setup_zh_font():
    for path in (
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
    ):
        if os.path.exists(path):
            font_manager.fontManager.addfont(path)
            bold = path.replace("Regular", "Bold")
            if bold != path and os.path.exists(bold):
                font_manager.fontManager.addfont(bold)
            zh = font_manager.FontProperties(fname=path).get_name()
            plt.rcParams.update({
                "font.family": "sans-serif",
                "font.sans-serif": [zh, "DejaVu Sans"],
                "mathtext.fontset": "dejavusans",
                "axes.unicode_minus": False,
                "figure.facecolor": "white",
                "axes.facecolor": "#fafafa",
                "axes.grid": True,
                "grid.color": "#e2e8f0",
                "grid.linestyle": "--",
            })
            return


def make_plot(lp, sp, st, out_png: Path):
    setup_zh_font()
    lp_a = np.array(lp, dtype=np.float64)
    st_a = np.array(st, dtype=np.float64) if st else np.zeros((0, 3))
    sp_a = np.array(sp, dtype=np.float64) if sp else np.zeros((0, 4))
    dur = float(lp_a[-1, 0])

    fig, axes = plt.subplots(3, 1, figsize=(12, 9.2), sharex=True,
                             gridspec_kw={"height_ratios": [2.2, 1.5, 1.3]})
    fig.suptitle("真实 Pixhawk 6C (PX4 v1.15.4 SIH) 物理 TELEM2 串口闭环飞行实测曲线",
                 fontsize=14, fontweight="bold", y=0.98)

    def shade(ax):
        if len(st_a) == 0:
            return
        seg_s = st_a[0, 0]
        cur = int(st_a[0, 1])
        for i in range(1, len(st_a)):
            if int(st_a[i, 1]) != cur:
                ax.axvspan(seg_s, st_a[i, 0], color=NAV_COLORS.get(cur, "#94a3b8"), alpha=0.10, lw=0)
                seg_s = st_a[i, 0]
                cur = int(st_a[i, 1])
        ax.axvspan(seg_s, dur, color=NAV_COLORS.get(cur, "#94a3b8"), alpha=0.10, lw=0)

    # Panel 1: Altitude
    ax = axes[0]
    shade(ax)
    ax.plot(lp_a[:, 0], lp_a[:, 3], color="#1d4ed8", lw=2.2, label="真 6C 实际高度 (-z)")
    if len(sp_a) > 0:
        fin = np.isfinite(sp_a[:, 3])
        ax.plot(sp_a[fin, 0], sp_a[fin, 3], color="#ef4444", ls="--", lw=1.7, label="网关下发期望高度 (-z_sp)")
    ax.set_ylabel("高度 (m)")
    ax.set_title("A. 真实 Pixhawk 6C 高度闭环跟踪（经 TELEM2 460800 bps 串口 uXRCE-DDS）")
    leg1 = ax.legend(loc="upper left")
    max_alt = float(np.max(lp_a[:, 3]))
    ax.text(0.985, 0.93,
            f"硬件平台: Pixhawk 6C (STM32H7)\n固件: PX4 v1.15.4 (SIH)\n串口: TELEM2 @ 460800 bps\n实测最高高度: {max_alt:.2f} m\n总采样点: {len(lp_a)} 帧",
            transform=ax.transAxes, ha="right", va="top", fontsize=9,
            bbox=dict(boxstyle="round,pad=0.45", facecolor="white", edgecolor="#94a3b8", alpha=0.94))
    if len(st_a) > 0:
        unavs = sorted(set(int(v) for v in st_a[:, 1]))
        patches = [mpatches.Patch(color=NAV_COLORS.get(n, "#94a3b8"), alpha=0.28,
                                  label=f"{NAV_NAMES.get(n, n)} ({n})") for n in unavs]
        leg2 = ax.legend(handles=patches, loc="lower right", title="飞行模式分区",
                         fontsize=8.5, title_fontsize=8.8, ncol=len(patches))
        ax.add_artist(leg1)
        ax.add_artist(leg2)

    # Panel 2: Climb rate & XY
    ax = axes[1]
    shade(ax)
    ax.plot(lp_a[:, 0], lp_a[:, 4], color="#ea580c", lw=1.8, label="爬升速率 (-Vz)")
    ax.plot(lp_a[:, 0], lp_a[:, 1], color="#0284c7", lw=1.5, label="水平 X (北向)")
    ax.plot(lp_a[:, 0], lp_a[:, 2], color="#059669", lw=1.5, label="水平 Y (东向)")
    ax.axhline(0.0, color="#94a3b8", lw=0.8)
    ax.set_ylabel("速度(m/s) / 位置(m)")
    ax.set_title("B. 爬升速率与水平位置曲线")
    ax.legend(loc="upper right", ncol=3, fontsize=9)

    # Panel 3: nav_state & arming_state
    ax = axes[2]
    shade(ax)
    if len(st_a) > 0:
        t_ext = np.append(st_a[:, 0], dur)
        nav_ext = np.append(st_a[:, 1], st_a[-1, 1])
        arm_ext = np.append(st_a[:, 2], st_a[-1, 2])
        ax.step(t_ext, nav_ext, where="post", color="#1e293b", lw=2.0, label="PX4 模式 (nav_state)")
        ax2 = ax.twinx()
        ax2.step(t_ext, arm_ext, where="post", color="#dc2626", ls="--", lw=1.8,
                 label="解锁状态 arming_state (1=上锁, 2=解锁)")
        ax2.set_ylim(0.5, 2.6)
        ax2.set_yticks([1, 2])
        ax2.set_yticklabels(["上锁 (1)", "解锁 (2)"], color="#b91c1c", fontsize=9)
        ax2.grid(False)
        yticks = sorted(set([int(v) for v in st_a[:, 1]] + [4, 14, 18]))
        ax.set_yticks(yticks)
        ax.set_yticklabels([f"{NAV_NAMES.get(y, y)} ({y})" for y in yticks], fontsize=8.5)
        l1, lb1 = ax.get_legend_handles_labels()
        l2, lb2 = ax2.get_legend_handles_labels()
        ax.legend(l1 + l2, lb1 + lb2, loc="upper left", fontsize=8.8)
    ax.set_ylabel("PX4 模式")
    ax.set_xlabel("飞行时间 (s)")
    ax.set_xlim(0, dur)
    ax.set_title("C. 真实 Pixhawk 6C 飞行模式 (nav_state) 与解锁状态 (arming_state) 切换时序")

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(out_png, dpi=200)
    plt.close(fig)


def main():
    out_png = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(
        "/home/xy-shiqi/ws_offboard_control/results/h3_6c_sih_live/h3_real_6c_flight_plot.png"
    )
    out_png.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = TelemetryRecorder()

    stop = [False]
    def on_sig(_s, _f):
        stop[0] = True
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    while rclpy.ok() and not stop[0]:
        rclpy.spin_once(node, timeout_sec=0.05)

    lp, sp, st = list(node.lp), list(node.sp), list(node.st)
    node.destroy_node()
    rclpy.shutdown()

    if len(lp) >= 5:
        make_plot(lp, sp, st, out_png)
        print(f"[PLOT_OK] {out_png} (lp={len(lp)}, sp={len(sp)}, st={len(st)})", flush=True)
    else:
        print(f"[PLOT_FAIL] insufficient telemetry samples (lp={len(lp)})", flush=True)


if __name__ == "__main__":
    main()
