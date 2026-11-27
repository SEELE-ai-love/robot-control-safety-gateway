#!/usr/bin/env python3
"""Deep uXRCE-DDS communication link profiler for PX4 (SITL UDP / Real 6C CH340 UART / Pi PL011).

Records exact arrival timestamps, inter-packet dt quantiles (P50/P95/P99/max),
effective Hz, payload bitrates, timesync_status RTT (ms), and clock offset jitter.
"""

import csv
import json
import math
import statistics
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from px4_msgs.msg import (
    TimesyncStatus,
    VehicleAttitude,
    VehicleLocalPosition,
    VehicleOdometry,
    VehicleStatus,
)


def pct(vals, p):
    if not vals:
        return None
    s = sorted(vals)
    idx = (len(s) - 1) * (p / 100.0)
    lo = int(math.floor(idx))
    hi = int(math.ceil(idx))
    if lo == hi:
        return s[lo]
    return s[lo] + (s[hi] - s[lo]) * (idx - lo)


class CommsProfiler(Node):
    def __init__(self, label: str, duration_s: float, out_dir: Path):
        super().__init__("comms_profiler")
        self.label = label
        self.duration_s = duration_s
        self.out_dir = out_dir
        self.t_start = time.monotonic()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )

        self.topics = {
            "vehicle_local_position": [],
            "vehicle_attitude": [],
            "vehicle_odometry": [],
            "vehicle_status": [],
            "timesync_status": [],
        }
        # Rough CDR serialized payload sizes (bytes) per PX4 v1.15.4 msg definition
        self.msg_bytes = {
            "vehicle_local_position": 220,
            "vehicle_attitude": 48,
            "vehicle_odometry": 144,
            "vehicle_status": 80,
            "timesync_status": 48,
        }
        self.timesync_rows = []
        self.lpos_dt_rows = []
        self._last_t = {}

        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position",
            lambda m: self._on_msg("vehicle_local_position", m),
            qos,
        )
        self.create_subscription(
            VehicleAttitude,
            "/fmu/out/vehicle_attitude",
            lambda m: self._on_msg("vehicle_attitude", m),
            qos,
        )
        self.create_subscription(
            VehicleOdometry,
            "/fmu/out/vehicle_odometry",
            lambda m: self._on_msg("vehicle_odometry", m),
            qos,
        )
        self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status",
            lambda m: self._on_msg("vehicle_status", m),
            qos,
        )
        self.create_subscription(
            TimesyncStatus,
            "/fmu/out/timesync_status",
            self._on_timesync,
            qos,
        )

    def _on_msg(self, name: str, msg):
        now = time.monotonic()
        rel = now - self.t_start
        self.topics[name].append(rel)
        if name == "vehicle_local_position" and name in self._last_t:
            dt_ms = (now - self._last_t[name]) * 1000.0
            self.lpos_dt_rows.append((rel, dt_ms, float(msg.x), float(msg.y), float(msg.z)))
        self._last_t[name] = now

    def _on_timesync(self, msg: TimesyncStatus):
        now = time.monotonic()
        rel = now - self.t_start
        self.topics["timesync_status"].append(rel)
        self._last_t["timesync_status"] = now
        rtt_ms = float(msg.round_trip_time) / 1000.0
        obs_off = int(msg.observed_offset)
        est_off = int(msg.estimated_offset)
        resid_ms = (obs_off - est_off) / 1000.0
        self.timesync_rows.append(
            (rel, int(msg.source_protocol), int(msg.round_trip_time), rtt_ms, obs_off, est_off, resid_ms)
        )

    def save_results(self):
        elapsed = time.monotonic() - self.t_start
        self.out_dir.mkdir(parents=True, exist_ok=True)

        # Save raw timesync CSV
        ts_csv = self.out_dir / f"{self.label}_timesync.csv"
        with open(ts_csv, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "source_protocol", "rtt_us", "rtt_ms", "observed_offset_us", "estimated_offset_us", "offset_residual_ms"])
            for r in self.timesync_rows:
                w.writerow([f"{r[0]:.3f}", r[1], r[2], f"{r[3]:.3f}", r[4], r[5], f"{r[6]:.3f}"])

        # Save raw vehicle_local_position dt CSV
        lp_csv = self.out_dir / f"{self.label}_lpos_dt.csv"
        with open(lp_csv, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "dt_ms", "x", "y", "z"])
            for r in self.lpos_dt_rows:
                w.writerow([f"{r[0]:.3f}", f"{r[1]:.3f}", f"{r[2]:.4f}", f"{r[3]:.4f}", f"{r[4]:.4f}"])

        summary = {
            "label": self.label,
            "duration_s": round(elapsed, 2),
            "topics": {},
            "timesync": {},
        }
        total_kbps = 0.0
        for name, ts_list in self.topics.items():
            dts = [(ts_list[i] - ts_list[i - 1]) * 1000.0 for i in range(1, len(ts_list))]
            hz = len(ts_list) / elapsed if elapsed > 0 else 0.0
            kbps = (hz * self.msg_bytes[name]) / 1024.0
            total_kbps += kbps
            summary["topics"][name] = {
                "count": len(ts_list),
                "hz": round(hz, 2),
                "est_kbps": round(kbps, 2),
                "dt_ms_p50": round(pct(dts, 50), 2) if dts else None,
                "dt_ms_p95": round(pct(dts, 95), 2) if dts else None,
                "dt_ms_p99": round(pct(dts, 99), 2) if dts else None,
                "dt_ms_max": round(max(dts), 2) if dts else None,
                "dt_ms_mean": round(statistics.mean(dts), 2) if dts else None,
                "gaps_gt_200ms": sum(1 for d in dts if d > 200.0),
                "gaps_gt_500ms": sum(1 for d in dts if d > 500.0),
            }
        summary["tracked_5topics_est_kbps"] = round(total_kbps, 2)

        rtts = [r[3] for r in self.timesync_rows]
        resids = [abs(r[6]) for r in self.timesync_rows]
        if rtts:
            summary["timesync"] = {
                "samples": len(rtts),
                "rtt_ms_min": round(min(rtts), 3),
                "rtt_ms_p50": round(pct(rtts, 50), 3),
                "rtt_ms_p95": round(pct(rtts, 95), 3),
                "rtt_ms_p99": round(pct(rtts, 99), 3),
                "rtt_ms_max": round(max(rtts), 3),
                "rtt_ms_mean": round(statistics.mean(rtts), 3),
                "offset_resid_abs_ms_p50": round(pct(resids, 50), 3),
                "offset_resid_abs_ms_p95": round(pct(resids, 95), 3),
                "offset_resid_abs_ms_max": round(max(resids), 3),
            }

        out_json = self.out_dir / f"{self.label}_summary.json"
        out_json.write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print(json.dumps(summary, indent=2), flush=True)


def main():
    label = sys.argv[1] if len(sys.argv) > 1 else "comms_run"
    duration_s = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0
    out_dir = Path(sys.argv[3]) if len(sys.argv) > 3 else Path("/home/xy-shiqi/ws_offboard_control/results/stage3_hil")

    rclpy.init()
    node = CommsProfiler(label, duration_s, out_dir)
    deadline = time.monotonic() + duration_s
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.save_results()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
