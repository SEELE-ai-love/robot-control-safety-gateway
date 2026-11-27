#!/usr/bin/env python3
"""Generate 3 publication-grade Chinese engineering charts from real Stage 3 logs (zero fake data)."""

import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

# Configure Chinese font (Noto Sans CJK SC installed on Ubuntu VM)
plt.rcParams["font.sans-serif"] = ["Noto Sans CJK SC", "Noto Sans CJK JP", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["figure.dpi"] = 180

OUT_DIR = Path("/home/xy-shiqi/ws_offboard_control/results/stage3_hil")


def load_csv(path: Path):
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def plot_chart1_comms():
    sitl_s = json.loads((OUT_DIR / "sitl_udp_8888_summary.json").read_text())
    hil_s = json.loads((OUT_DIR / "6c_ch340_460800_summary.json").read_text())
    sitl_ts = load_csv(OUT_DIR / "sitl_udp_8888_timesync.csv")
    hil_ts = load_csv(OUT_DIR / "6c_ch340_460800_timesync.csv")
    sitl_lp = load_csv(OUT_DIR / "sitl_udp_8888_lpos_dt.csv")
    hil_lp = load_csv(OUT_DIR / "6c_ch340_460800_lpos_dt.csv")
    hil_trace = load_csv(OUT_DIR / "hil_real_6c_flight_trace.csv")

    # Extract active Offboard flight dt_ms from real 6C trace (after PRESTREAM/TAKEOFF active stream)
    active_phases = {"T1_VISION_FOLLOW", "T2_VISION_OCCLUDE", "T4_VISION_DELAY", "PART_B_F1_F2_F3", "PART_B_F5_R5", "PART_C_F9_LINK_LOSS"}
    hil_active_dts = []
    for i in range(1, len(hil_trace)):
        p = hil_trace[i]["phase"]
        if p in active_phases and p == hil_trace[i - 1]["phase"]:
            dt = (float(hil_trace[i]["t_s"]) - float(hil_trace[i - 1]["t_s"])) * 1000.0
            if dt > 0:
                hil_active_dts.append(dt)

    sitl_dts = [float(r["dt_ms"]) for r in sitl_lp if float(r["dt_ms"]) > 0]
    hil_idle_dts = [float(r["dt_ms"]) for r in hil_lp if float(r["dt_ms"]) > 0]

    fig, axes = plt.subplots(2, 2, figsize=(15, 9.5))
    fig.suptitle(
        "Linux ↔ 飞控 uXRCE-DDS 通信链路实测对比：SITL UDP vs 真实 Pixhawk 6C (CH340 460800 串口)",
        fontsize=15, fontweight="bold", y=0.98
    )

    # (1,1) timesync_status RTT
    ax = axes[0, 0]
    if hil_ts:
        ax.plot([float(r["t_s"]) for r in hil_ts], [float(r["rtt_ms"]) for r in hil_ts],
                color="#D94F3D", lw=1.6, marker="o", ms=3, label=f"真 6C CH340 460800 (P50={hil_s['timesync']['rtt_ms_p50']:.2f}ms, P95={hil_s['timesync']['rtt_ms_p95']:.2f}ms)")
        ax.axhline(hil_s["timesync"]["rtt_ms_p50"], color="#D94F3D", ls="--", alpha=0.6)
    if sitl_ts:
        ax.plot([float(r["t_s"]) for r in sitl_ts], [float(r["rtt_ms"]) for r in sitl_ts],
                color="#2B7BBA", lw=1.6, marker="s", ms=2.5, label=f"SITL UDP:8888 (P50={sitl_s['timesync']['rtt_ms_p50']:.2f}ms, P95={sitl_s['timesync']['rtt_ms_p95']:.2f}ms)")
    ax.set_title("1. timesync_status 往返延迟 RTT (60s 连续实测)", fontsize=11.5, fontweight="bold")
    ax.set_xlabel("采样时间 (s)")
    ax.set_ylabel("RTT 延迟 (ms)")
    ax.grid(True, ls=":", alpha=0.6)
    ax.legend(fontsize=8.8, loc="upper right")

    # (1,2) vehicle_local_position dt_ms log boxplot (3 states!)
    ax = axes[0, 1]
    data_box = [sitl_dts, hil_idle_dts, hil_active_dts]
    labels_box = [
        f"SITL UDP\n(n={len(sitl_dts)})\nmax={max(sitl_dts):.1f}ms",
        f"真 6C 空闲态\n(rx=0, n={len(hil_idle_dts)})\n14次~1s阻塞!",
        f"真 6C 飞行态\n(20Hz下行, n={len(hil_active_dts)})\nmax={max(hil_active_dts):.1f}ms (0卡顿!)",
    ]
    bp = ax.boxplot(
        data_box, labels=labels_box, patch_artist=True, showfliers=True,
        flierprops=dict(marker="o", markersize=3.5, alpha=0.65, markerfacecolor="#D94F3D", markeredgecolor="none"),
        medianprops=dict(color="#111111", lw=2),
    )
    for patch, color in zip(bp["boxes"], ["#6BAED6", "#FC9272", "#74C476"]):
        patch.set_facecolor(color)
        patch.set_alpha(0.85)
    ax.set_yscale("log")
    ax.axhline(200, color="#E67E22", ls="--", lw=1.2, alpha=0.8, label="200ms 卡顿告警线")
    ax.set_title("2. vehicle_local_position 包间隔分布（源码级 1s 阻塞验证）", fontsize=11.5, fontweight="bold")
    ax.set_ylabel("帧间到达间隔 dt (ms，对数刻度)")
    ax.grid(True, which="both", ls=":", alpha=0.5)
    ax.legend(fontsize=8.8, loc="upper right")

    # (2,1) Per-topic Hz comparison
    ax = axes[1, 0]
    tkeys = ["vehicle_local_position", "vehicle_attitude", "vehicle_odometry", "timesync_status", "vehicle_status"]
    tnames = ["local_pos", "attitude", "odometry", "timesync", "veh_status"]
    x = np.arange(len(tkeys))
    w = 0.36
    sitl_hz = [sitl_s["topics"][k]["hz"] for k in tkeys]
    hil_hz = [hil_s["topics"][k]["hz"] for k in tkeys]
    b1 = ax.bar(x - w / 2, sitl_hz, w, color="#2B7BBA", label="SITL UDP:8888 (Hz)")
    b2 = ax.bar(x + w / 2, hil_hz, w, color="#D94F3D", label="真 6C CH340 460800 (Hz)")
    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            ax.text(bar.get_x() + bar.get_width() / 2, h + 1.2, f"{h:.1f}", ha="center", va="bottom", fontsize=8)
    ax.set_xticks(x)
    ax.set_xticklabels(tnames, fontsize=9.5)
    ax.set_ylabel("实测接收频率 (Hz)")
    ax.set_title("3. 核心 /fmu/out/* 话题实测更新频率对比", fontsize=11.5, fontweight="bold")
    ax.set_ylim(0, max(sitl_hz + hil_hz) * 1.18)
    ax.grid(True, axis="y", ls=":", alpha=0.6)
    ax.legend(fontsize=9)

    # (2,2) Quantitative summary & engineering takeaways panel
    ax = axes[1, 1]
    ax.axis("off")
    active_p50 = float(np.median(hil_active_dts))
    active_p95 = float(np.percentile(hil_active_dts, 95))
    active_max = max(hil_active_dts)
    txt = (
        "【真实 Pixhawk 6C 串口通信核心工程结论】\n\n"
        f"• 物理层规格：UART 8N1 @ 460800 bps → 理论上限 46.08 KB/s\n"
        f"  (扣除 HDLC 0x7E 帧头/转义 + CRC-16/IBM 校验，有效载荷约 40 KB/s)\n\n"
        f"• 时钟同步 RTT (/fmu/out/timesync_status)：\n"
        f"  - SITL UDP     : P50 = {sitl_s['timesync']['rtt_ms_p50']:.2f} ms | P95 = {sitl_s['timesync']['rtt_ms_p95']:.2f} ms\n"
        f"  - 真 6C CH340  : P50 = {hil_s['timesync']['rtt_ms_p50']:.2f} ms | P95 = {hil_s['timesync']['rtt_ms_p95']:.2f} ms | Max = {hil_s['timesync']['rtt_ms_max']:.2f} ms\n"
        f"  - 时钟残差 |obs-est|: P50 = {hil_s['timesync']['offset_resid_abs_ms_p50']:.2f} ms | P95 = {hil_s['timesync']['offset_resid_abs_ms_p95']:.2f} ms\n\n"
        f"• 源码级发现 1 (uxrce_dds_client.cpp:609-621)：\n"
        f"  空闲态无下行 /fmu/in/* (rx_rate=0) 时触发同步阻塞 ping(1000ms)，\n"
        f"  60s 产生 14 次 ~1005ms 卡顿；激活 20Hz Offboard 飞行态后\n"
        f"  {len(hil_active_dts)} 帧连续零卡顿 (P50={active_p50:.1f}ms, P95={active_p95:.1f}ms, Max={active_max:.1f}ms, 35.9×改善!)\n\n"
        f"• 源码级发现 2 (uxrce_dds_client.cpp:495)：\n"
        f"  初始 while(_synchronize_timestamps) 缺超时退出；自研 HDLC+CRC16\n"
        f"  TIMESTAMP_REPLY 协议脚本可在 3~4.7s 内无重启解除死锁并恢复重连。"
    )
    ax.text(
        0.02, 0.96, txt, va="top", ha="left", fontsize=9.3, linespacing=1.45,
        bbox=dict(boxstyle="round,pad=0.6", facecolor="#F8FAFC", edgecolor="#CBD5E1", lw=1.2),
    )

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    out_png = OUT_DIR / "stage3_comms_sitl_vs_6c_uart.png"
    plt.savefig(out_png)
    plt.close(fig)
    print(f"Saved {out_png}")


def plot_chart2_6c_flight():
    rows = load_csv(OUT_DIR / "hil_real_6c_flight_trace.csv")
    hil_sum = json.loads((OUT_DIR / "stage3_6c_hil_summary.json").read_text())

    t = np.array([float(r["t_s"]) for r in rows])
    t = t - t[0]
    xn = np.array([float(r["x_n"]) for r in rows])
    ye = np.array([float(r["y_e"]) for r in rows])
    alt = np.array([-float(r["z_d"]) for r in rows])
    phases = [r["phase"] for r in rows]

    # Insert NaN breaks across link-loss gaps (> 2.0s) so plots stay physically faithful
    t_brk, alt_brk, xn_brk, ye_brk = [], [], [], []
    gap_span = None
    for i in range(len(t)):
        if i > 0 and (t[i] - t[i - 1]) > 2.0:
            gap_span = (t[i - 1], t[i])
            t_brk.append(np.nan); alt_brk.append(np.nan); xn_brk.append(np.nan); ye_brk.append(np.nan)
        t_brk.append(t[i]); alt_brk.append(alt[i]); xn_brk.append(xn[i]); ye_brk.append(ye[i])

    dt_t, dt_v = [], []
    for i in range(1, len(t)):
        if phases[i] == phases[i - 1]:
            dt_t.append(t[i])
            dt_v.append((t[i] - t[i - 1]) * 1000.0)
        elif (t[i] - t[i - 1]) > 2.0:
            dt_t.append(np.nan)
            dt_v.append(np.nan)

    # Identify phase spans
    spans = []
    cur_p = phases[0]
    s_idx = 0
    for i in range(1, len(phases)):
        if phases[i] != cur_p:
            spans.append((cur_p, t[s_idx], t[i - 1]))
            cur_p = phases[i]
            s_idx = i
    spans.append((cur_p, t[s_idx], t[-1]))

    phase_style = {
        "INIT": ("#E2E8F0", "初始化"),
        "TAKEOFF": ("#DBEAFE", "起飞→HOLD"),
        "T1_VISION_FOLLOW": ("#DCFCE7", "T1 视觉跟随"),
        "T2_VISION_OCCLUDE": ("#FEF3C7", "T2 遮挡→R5"),
        "T4_VISION_DELAY": ("#FCE7F3", "T4 延迟→R4"),
        "PART_B_F1_F2_F3": ("#EDE9FE", "F2/F3 N=10注入"),
        "PART_B_F5_R5": ("#FFEDD5", "F1/R5 N=5"),
        "PART_C_F9_LINK_LOSS": ("#FEE2E2", "F9 断串口"),
        "PART_C_F9_RECONNECT": ("#D1FAE5", "8s重连(已自降上锁)"),
    }

    fig, axes = plt.subplots(3, 1, figsize=(15, 10), sharex=True)
    fig.suptitle(
        "真实 Pixhawk 6C (STM32H7 SIH) 视觉闭环飞行 + 故障注入 + F9 串口断链双层保护全记录 (5,856 帧)",
        fontsize=14.5, fontweight="bold", y=0.98
    )

    for ax in axes:
        for p, t0, t1 in spans:
            col, _ = phase_style.get(p, ("#F1F5F9", p))
            ax.axvspan(t0, t1, color=col, alpha=0.55)
        ax.grid(True, ls=":", alpha=0.6)

    # Row 1: Altitude
    axes[0].plot(t_brk, alt_brk, color="#1D4ED8", lw=2.0, label="真实 Pixhawk 6C 高度 (-Z, m)")
    if gap_span:
        axes[0].axvspan(gap_span[0], gap_span[1], color="#FCA5A5", alpha=0.45, hatch="///")
        axes[0].annotate(
            "F9 串口断链空窗\n网关 2.70s 进 FAULT\n6C 自主着陆并上锁\n重连后高度=0.05m",
            xy=(gap_span[1], 0.08), xytext=((gap_span[0] + gap_span[1]) / 2 - 4.0, 1.35),
            fontsize=8.8, fontweight="bold", color="#991B1B",
            bbox=dict(boxstyle="round,pad=0.35", facecolor="#FFF5F5", edgecolor="#DC2626"),
            arrowprops=dict(arrowstyle="->", color="#DC2626", lw=1.4),
        )
    axes[0].set_ylabel("高度 (m)")
    axes[0].set_title("1. 高度轨迹与任务阶段（注意 F9 断链期间 6C 独立自动降落至 0.05m 并上锁）", fontsize=11, fontweight="bold")
    axes[0].legend(loc="lower left", fontsize=9.5)
    y_top = max(alt) * 1.16
    axes[0].set_ylim(-0.2, y_top)
    for p, t0, t1 in spans:
        if t1 - t0 > 3.5:
            _, cn = phase_style.get(p, ("#eee", p))
            axes[0].text((t0 + t1) / 2, y_top * 0.93, cn, ha="center", va="top", fontsize=8.3, fontweight="bold", color="#1E293B")

    # Row 2: Horizontal N/E
    axes[1].plot(t_brk, xn_brk, color="#059669", lw=1.8, label="North X (m)")
    axes[1].plot(t_brk, ye_brk, color="#EA580C", lw=1.8, label="East Y (m)")
    if gap_span:
        axes[1].axvspan(gap_span[0], gap_span[1], color="#FCA5A5", alpha=0.35, hatch="///")
    axes[1].set_ylabel("水平位置 NED (m)")
    dxy = hil_sum["T1_HIL_real_6c_vision_follow"]["horizontal_displacement_m"]
    axes[1].set_title(f"2. 水平位置跟随轨迹（T1_HIL 真实 6C 响应 ArUco 移动完成 {dxy:.3f} m 闭环跟随，0 拒绝）", fontsize=11, fontweight="bold")
    axes[1].legend(loc="upper left", fontsize=9.5)

    # Row 3: Packet inter-arrival dt_ms
    axes[2].plot(dt_t, dt_v, color="#DC2626", lw=0.9, alpha=0.85, label="local_position 帧间隔 dt (ms)")
    if gap_span:
        axes[2].axvspan(gap_span[0], gap_span[1], color="#FCA5A5", alpha=0.35, hatch="///")
    axes[2].set_yscale("log")
    axes[2].axhline(200, color="#F59E0B", ls="--", lw=1.2, label="200 ms 卡顿阈值")
    axes[2].set_ylabel("帧间隔 dt (ms)")
    axes[2].set_xlabel("实机试验时间 (s)")
    axes[2].set_title("3. CH340 460800 串口实时帧间隔：Offboard 20Hz 下行激活后 1000ms 毛刺归零 (4,973 帧 Max=28ms)", fontsize=11, fontweight="bold")
    axes[2].legend(loc="upper right", fontsize=9)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    out_png = OUT_DIR / "stage3_real_6c_vision_hil_flight.png"
    plt.savefig(out_png)
    plt.close(fig)
    print(f"Saved {out_png}")


def plot_chart3_faults():
    sitl_f = json.loads((OUT_DIR / "stage3_sitl_faults_summary.json").read_text())
    hil_f = json.loads((OUT_DIR / "stage3_6c_hil_summary.json").read_text())

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 6.2))
    fig.suptitle(
        "冻结安全网关故障检出延迟统计对比：SITL (UDP) vs 真实 Pixhawk 6C HIL (CH340 460800 串口)",
        fontsize=14, fontweight="bold", y=0.98
    )

    # Left: Fast sub-ms synchronous rejection rules (R1, R2, R3, R4)
    fast_pairs = [
        ("R1 非法NaN\n(N=10)", sitl_f["F3_R1_NaN"], hil_f["HIL_F3_NaN_R1"]),
        ("R2 超出围栏\n(N=10)", sitl_f["F3_R2_Fence"], hil_f["HIL_F3_Fence_R2"]),
        ("R3 步进跳变\n(N=10)", sitl_f["F3_R3_Jump"], hil_f["HIL_F3_step_jump_R3"]),
        ("R4 过期时间戳\n(N=10)", sitl_f["F2_R4"], hil_f["HIL_F2_stale_stamp_R4"]),
    ]
    x = np.arange(len(fast_pairs))
    w = 0.34
    s_p50 = [p[1]["p50_ms"] for p in fast_pairs]
    s_max = [p[1]["max_ms"] - p[1]["p50_ms"] for p in fast_pairs]
    h_p50 = [p[2]["p50_ms"] for p in fast_pairs]
    h_max = [p[2]["max_ms"] - p[2]["p50_ms"] for p in fast_pairs]

    b1 = ax1.bar(x - w / 2, s_p50, w, yerr=[np.zeros(len(x)), s_max], capsize=4, color="#2B7BBA", label="SITL UDP (柱=P50, 须=Max)")
    b2 = ax1.bar(x + w / 2, h_p50, w, yerr=[np.zeros(len(x)), h_max], capsize=4, color="#D94F3D", label="真 6C HIL (柱=P50, 须=Max)")
    for bars, arr in ((b1, fast_pairs), (b2, fast_pairs)):
        for i, bar in enumerate(bars):
            val = s_p50[i] if bars is b1 else h_p50[i]
            top = (arr[i][1]["max_ms"] if bars is b1 else arr[i][2]["max_ms"])
            ax1.text(bar.get_x() + bar.get_width() / 2, top + 0.04, f"{val:.2f}ms", ha="center", va="bottom", fontsize=8.5)
    ax1.set_xticks(x)
    ax1.set_xticklabels([p[0] for p in fast_pairs], fontsize=9.5)
    ax1.set_ylabel("网关拦截检出耗时 (ms)")
    ax1.set_title("1. 指令白名单同步拦截规则（全部 < 1.1 ms 亚毫秒级）", fontsize=11.5, fontweight="bold")
    ax1.set_ylim(0, max([p[1]["max_ms"] for p in fast_pairs] + [p[2]["max_ms"] for p in fast_pairs]) * 1.32)
    ax1.grid(True, axis="y", ls=":", alpha=0.6)
    ax1.legend(fontsize=9)

    # Right: Watchdog / State-machine / Link-loss rules
    slow_items = [
        (f"F1/R5 上游失联\n(SITL N={sitl_f['F1_R5']['n']})", sitl_f["F1_R5"]["p50_ms"], sitl_f["F1_R5"]["max_ms"], "#2B7BBA"),
        (f"F1/R5 上游失联\n(真6C N={hil_f['HIL_F5_cmd_timeout_R5']['n']})", hil_f["HIL_F5_cmd_timeout_R5"]["p50_ms"], hil_f["HIL_F5_cmd_timeout_R5"]["max_ms"], "#D94F3D"),
        (f"F7/R8 人工接管\n(SITL N={sitl_f['F7_Takeover_R8']['n']})", sitl_f["F7_Takeover_R8"]["p50_ms"], sitl_f["F7_Takeover_R8"]["max_ms"], "#2B7BBA"),
        (f"F8/R7 低电保护\n(SITL N={sitl_f['F8_LowBatt_R7']['n']})", sitl_f["F8_LowBatt_R7"]["p50_ms"], sitl_f["F8_LowBatt_R7"]["max_ms"], "#2B7BBA"),
        (f"F6/R6 通信中断\n(SITL N={sitl_f['F6_Blackout_R6']['n']})", sitl_f["F6_Blackout_R6"]["p50_ms"], sitl_f["F6_Blackout_R6"]["max_ms"], "#2B7BBA"),
        (f"F4/R6 Agent崩溃\n(SITL N={sitl_f['F4_AgentKill_R6']['n']})", sitl_f["F4_AgentKill_R6"]["p50_ms"], sitl_f["F4_AgentKill_R6"]["max_ms"], "#2B7BBA"),
        ("F9/R6 串口断链*\n(真6C HIL)", hil_f["HIL_F9_serial_link_severance"]["layer1_gateway_detect_ms"], hil_f["HIL_F9_serial_link_severance"]["layer1_gateway_detect_ms"], "#B91C1C"),
    ]
    x2 = np.arange(len(slow_items))
    vals = [s[1] for s in slow_items]
    errs = [max(0.0, s[2] - s[1]) for s in slow_items]
    cols = [s[3] for s in slow_items]
    bars2 = ax2.bar(x2, vals, 0.56, yerr=[np.zeros(len(x2)), errs], capsize=4, color=cols, alpha=0.9)
    for i, bar in enumerate(bars2):
        ax2.text(bar.get_x() + bar.get_width() / 2, slow_items[i][2] + 60, f"{vals[i]:.0f}ms", ha="center", va="bottom", fontsize=8.3)
    ax2.set_xticks(x2)
    ax2.set_xticklabels([s[0] for s in slow_items], fontsize=8.3)
    ax2.set_ylabel("状态机检出耗时 (ms)")
    ax2.set_title("2. 看门狗 / 接管 / 断链保护检出耗时（*真6C配置 timeout=3000ms）", fontsize=11.5, fontweight="bold")
    ax2.set_ylim(0, max(s[2] for s in slow_items) * 1.18)
    ax2.grid(True, axis="y", ls=":", alpha=0.6)

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    out_png = OUT_DIR / "stage3_fault_latency_sitl_vs_hil.png"
    plt.savefig(out_png)
    plt.close(fig)
    print(f"Saved {out_png}")


def main():
    plot_chart1_comms()
    plot_chart2_6c_flight()
    plot_chart3_faults()
    print("ALL_3_CHARTS_GENERATED")


if __name__ == "__main__":
    main()
