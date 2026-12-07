#!/usr/bin/env python3
"""Stage 4 Test 4: Raspberry Pi 4B Full-Stack Edge Thermal/CPU/Comms/Vision Soak Test.

Runs simultaneously on Pi 4B ARM64:
  - Live MicroXRCEAgent on /dev/ttyAMA0 @ 921600 (already running)
  - Frozen gateway_cmd_whitelist (mode:=shadow, zero FC actuation during unattended soak)
  - perception_node (/dev/camera_gf100 @ 640x480 MJPG, ArUco subpix + calibration)
  - mission_follow_node (subscribing perception -> publishing /gateway/cmd)

Samples every 2.0s into pi4b_soak.csv:
  t_s, temp_c, throttled_hex, cpu_pct, mem_used_mb, lpos_hz, timesync_rtt_ms, cam_fps, cam_proc_ms, cam_dropped
Default duration: 300s (5 min), configurable via --duration-s (e.g. 1800 for 30 min).
"""

import argparse
import csv
import json
import math
import os
import re
import signal
import statistics
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from px4_msgs.msg import VehicleLocalPosition, TimesyncStatus

OUT_DIR = Path("/home/xy-shiqi/ws_pi/results/stage4_pi4b")
OUT_DIR.mkdir(parents=True, exist_ok=True)
ROS_SETUP = "source /opt/ros/humble/setup.bash && source /home/xy-shiqi/ws_pi/install/setup.bash"


def read_cpu_stat():
    with open("/proc/stat", "r") as f:
        parts = [int(x) for x in f.readline().split()[1:]]
    idle = parts[3] + parts[4]
    total = sum(parts)
    return idle, total


def read_mem_used_mb():
    info = {}
    with open("/proc/meminfo", "r") as f:
        for line in f:
            k, v = line.split(":", 1)
            info[k.strip()] = int(v.strip().split()[0])
    used_kb = info["MemTotal"] - info.get("MemAvailable", info["MemFree"])
    return round(used_kb / 1024.0, 1)


def read_vcgencmd():
    temp_c = float("nan")
    throt = "0x0"
    try:
        out = subprocess.check_output(["vcgencmd", "measure_temp"], text=True, timeout=2.0)
        m = re.search(r"([0-9.]+)", out)
        if m:
            temp_c = float(m.group(1))
    except Exception:
        pass
    try:
        out = subprocess.check_output(["vcgencmd", "get_throttled"], text=True, timeout=2.0)
        m = re.search(r"(0x[0-9a-fA-F]+)", out)
        if m:
            throt = m.group(1)
    except Exception:
        pass
    return temp_c, throt


def start_bg(cmd: str, log_path: Path):
    full = f"bash -lc '{ROS_SETUP} && exec {cmd}'"
    fp = open(log_path, "w", encoding="utf-8")
    p = subprocess.Popen(full, shell=True, stdout=fp, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    return p, fp


def stop_bg(p, fp):
    if p is not None and p.poll() is None:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGINT)
            p.wait(timeout=5.0)
        except Exception:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            except Exception:
                pass
    if fp is not None:
        fp.close()


class SoakMonitor(Node):
    def __init__(self):
        super().__init__("pi4b_soak_monitor")
        qos_be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.lpos_cnt = 0
        self.last_rtt_ms = float("nan")
        self.last_cam = {}
        self.total_dropped = 0
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self._on_lp, qos_be)
        self.create_subscription(TimesyncStatus, "/fmu/out/timesync_status", self._on_ts, qos_be)
        self.create_subscription(String, "/perception/stats", self._on_cam, 10)

    def _on_lp(self, _m):
        self.lpos_cnt += 1

    def _on_ts(self, m):
        self.last_rtt_ms = round(float(m.round_trip_time) / 1000.0, 3)

    def _on_cam(self, m):
        try:
            d = json.loads(m.data)
            self.last_cam = d
            self.total_dropped += int(d.get("dropped_frames", 0))
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration-s", type=float, default=300.0)
    ap.add_argument("--interval-s", type=float, default=2.0)
    args = ap.parse_args()

    subprocess.run("v4l2-ctl -d /dev/camera_gf100 --set-ctrl=exposure_dynamic_framerate=0 2>/dev/null || true", shell=True)

    gw_p, gw_f = start_bg(
        "ros2 run gateway gateway_cmd_whitelist --ros-args -p mode:=shadow -p feedback_timeout_ms:=1500",
        OUT_DIR / "soak_gateway.log",
    )
    perc_p, perc_f = start_bg(
        "ros2 run perception perception_node --ros-args "
        "-p camera_device:=/dev/camera_gf100 -p width:=640 -p height:=480 -p fps:=60 -p fourcc:=MJPG "
        "-p calibration_file:=/home/xy-shiqi/ws_pi/src/perception/config/gf100_intrinsics.yaml",
        OUT_DIR / "soak_perception.log",
    )
    mf_p, mf_f = start_bg(
        "ros2 run mission_follow mission_follow_node",
        OUT_DIR / "soak_mission_follow.log",
    )

    rclpy.init()
    mon = SoakMonitor()
    rows = []

    try:
        # Warmup 3s
        t_warm = time.monotonic()
        while time.monotonic() - t_warm < 3.0:
            rclpy.spin_once(mon, timeout_sec=0.05)

        mon.lpos_cnt = 0
        mon.total_dropped = 0
        prev_idle, prev_total = read_cpu_stat()
        t_start = time.monotonic()
        t_prev = t_start
        next_sample = t_start + args.interval_s

        print(f"=== Starting Pi 4B Full-Stack Soak Test ({args.duration_s:.0f}s) ===", flush=True)
        while True:
            now = time.monotonic()
            if now - t_start >= args.duration_s:
                break
            rclpy.spin_once(mon, timeout_sec=0.05)
            now = time.monotonic()
            if now >= next_sample:
                dt = now - t_prev
                cur_idle, cur_total = read_cpu_stat()
                d_total = max(1, cur_total - prev_total)
                cpu_pct = round(100.0 * (1.0 - (cur_idle - prev_idle) / float(d_total)), 1)
                prev_idle, prev_total = cur_idle, cur_total

                lpos_hz = round(mon.lpos_cnt / dt, 2)
                mon.lpos_cnt = 0
                temp_c, throt = read_vcgencmd()
                mem_mb = read_mem_used_mb()
                cam_fps = mon.last_cam.get("fps", float("nan"))
                cam_proc = mon.last_cam.get("proc_ms", float("nan"))
                cam_drop = mon.last_cam.get("dropped_frames", 0)
                t_s = round(now - t_start, 2)

                row = {
                    "t_s": t_s,
                    "temp_c": temp_c,
                    "throttled_hex": throt,
                    "cpu_pct": cpu_pct,
                    "mem_used_mb": mem_mb,
                    "lpos_hz": lpos_hz,
                    "timesync_rtt_ms": mon.last_rtt_ms,
                    "cam_fps": cam_fps,
                    "cam_proc_ms": cam_proc,
                    "cam_dropped": cam_drop,
                }
                rows.append(row)
                if len(rows) % 15 == 1 or len(rows) == 1:
                    print(
                        f"  t={t_s:6.1f}s | temp={temp_c:.1f}C throt={throt} | cpu={cpu_pct:4.1f}% mem={mem_mb:.0f}MB | "
                        f"6C_lpos={lpos_hz:.1f}Hz rtt={mon.last_rtt_ms:.2f}ms | cam={cam_fps}fps proc={cam_proc}ms drop={cam_drop}",
                        flush=True,
                    )
                t_prev = now
                next_sample += args.interval_s

        # Verify all 3 child processes stayed alive throughout soak
        alive = {
            "gateway": gw_p.poll() is None,
            "perception": perc_p.poll() is None,
            "mission_follow": mf_p.poll() is None,
        }
    finally:
        mon.destroy_node()
        rclpy.shutdown()
        stop_bg(mf_p, mf_f)
        stop_bg(perc_p, perc_f)
        stop_bg(gw_p, gw_f)

    csv_path = OUT_DIR / "pi4b_soak.csv"
    if rows:
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)

    temps = [r["temp_c"] for r in rows if not math.isnan(r["temp_c"])]
    cpus = [r["cpu_pct"] for r in rows]
    mems = [r["mem_used_mb"] for r in rows]
    hzs = [r["lpos_hz"] for r in rows]
    rtts = [r["timesync_rtt_ms"] for r in rows if not math.isnan(r["timesync_rtt_ms"])]
    fpss = [float(r["cam_fps"]) for r in rows if not math.isnan(float(r["cam_fps"]))]
    procs = [float(r["cam_proc_ms"]) for r in rows if not math.isnan(float(r["cam_proc_ms"]))]
    throts = sorted(set(r["throttled_hex"] for r in rows))

    summary = {
        "duration_s": args.duration_s,
        "samples": len(rows),
        "all_processes_alive": all(alive.values()),
        "processes_alive": alive,
        "temp_c": {"min": min(temps), "mean": round(statistics.mean(temps), 2), "max": max(temps)} if temps else {},
        "throttled_flags_seen": throts,
        "zero_throttling": (throts == ["0x0"]),
        "cpu_pct": {"min": min(cpus), "mean": round(statistics.mean(cpus), 1), "max": max(cpus)} if cpus else {},
        "mem_used_mb": {"start": mems[0], "end": mems[-1], "delta": round(mems[-1] - mems[0], 1), "max": max(mems)} if mems else {},
        "lpos_hz": {"min": min(hzs), "mean": round(statistics.mean(hzs), 2), "max": max(hzs)} if hzs else {},
        "timesync_rtt_ms": {"min": min(rtts), "mean": round(statistics.mean(rtts), 2), "max": max(rtts)} if rtts else {},
        "cam_fps": {"min": min(fpss), "mean": round(statistics.mean(fpss), 2), "max": max(fpss)} if fpss else {},
        "cam_proc_ms": {"min": min(procs), "mean": round(statistics.mean(procs), 2), "max": max(procs)} if procs else {},
        "total_cam_dropped_frames": mon.total_dropped,
    }
    (OUT_DIR / "pi4b_soak_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\n=== SOAK SUMMARY ===", flush=True)
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
