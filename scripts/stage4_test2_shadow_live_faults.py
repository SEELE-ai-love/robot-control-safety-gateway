#!/usr/bin/env python3
"""Stage 4 Test 2 on Raspberry Pi 4B ARM64 + Real Pixhawk 6C (PL011 @ 921600):
  Part A: Shadow-Mode Zero-Write Isolation Proof via real ros2 bag record
          (proves /fmu/in/trajectory_setpoint = 0, /fmu/in/offboard_control_mode = 0,
           /fmu/in/vehicle_command = 0 while /gateway/cmd receives valid+invalid cmds).
  Part B: Live Pixhawk 6C Offboard Flight + ros2 bag record for F6_heartbeat.png
          (/fmu/in/offboard_control_mode 20 Hz interval histogram + active 921600 lpos dt).
  Part C: Real Pixhawk 6C on Pi 4B ARM64 N=10 Fault Injection (R1, R2, R3, R4, F1/R5).

Strict rules:
  - Runs FROZEN gateway_cmd_whitelist binary unmodified.
  - Never modifies Pixhawk 6C parameters or firmware.
  - All numbers written directly from raw rosbag2 sqlite3 DB + raw gateway logs.
"""

import csv
import glob
import json
import math
import os
import re
import shutil
import signal
import sqlite3
import statistics
import subprocess
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus

WS = Path("/home/xy-shiqi/ws_pi")
OUT_DIR = WS / "results" / "stage4_pi4b"
OUT_DIR.mkdir(parents=True, exist_ok=True)
ROS_SETUP = "source /opt/ros/humble/setup.bash && source /home/xy-shiqi/ws_pi/install/setup.bash"

LINE_RE = re.compile(
    r"^(?:\[(?P<mono>[0-9.]+)\]\s+)?\[(?P<lvl>INFO|WARN|ERROR)\]\s+\[(?P<ros_ts>[0-9.]+)\]\s+\[gateway\]:\s+(?P<body>.*)$"
)
NAN_SANITIZE_RE = re.compile(r'(?<=[:,\s])(-?nan|-?inf)(?=[,\}\s])', re.IGNORECASE)


def pct(vals, p):
    if not vals:
        return None
    s = sorted(vals)
    idx = (len(s) - 1) * (p / 100.0)
    lo, hi = int(math.floor(idx)), int(math.ceil(idx))
    return s[lo] if lo == hi else s[lo] + (s[hi] - s[lo]) * (idx - lo)


def stats_ms(vals):
    if not vals:
        return {"n": 0}
    return {
        "n": len(vals),
        "min_ms": round(min(vals), 3),
        "p50_ms": round(pct(vals, 50), 3),
        "p95_ms": round(pct(vals, 95), 3),
        "p99_ms": round(pct(vals, 99), 3),
        "max_ms": round(max(vals), 3),
        "mean_ms": round(statistics.mean(vals), 3),
    }


class LogCollector:
    def __init__(self, proc: subprocess.Popen, log_path: Path):
        self.proc = proc
        self.log_path = log_path
        self.lines: list[tuple[float, str]] = []
        self.lock = threading.Lock()
        self._stop = False
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self):
        with open(self.log_path, "w", encoding="utf-8", buffering=1) as f:
            for raw in iter(self.proc.stdout.readline, ""):
                if not raw:
                    break
                ts = time.monotonic()
                line = raw.rstrip("\r\n")
                f.write(f"[{ts:.6f}] {line}\n")
                with self.lock:
                    self.lines.append((ts, line))
                if self._stop:
                    break

    def cursor(self) -> int:
        with self.lock:
            return len(self.lines)

    def wait_for(self, pattern: str, since: int = 0, timeout: float = 20.0):
        rx = re.compile(pattern)
        t0 = time.monotonic()
        idx = since
        while time.monotonic() - t0 < timeout:
            with self.lock:
                cur_len = len(self.lines)
                while idx < cur_len:
                    ts, line = self.lines[idx]
                    idx += 1
                    if rx.search(line):
                        return ts, line
            time.sleep(0.005)
        return None, None

    def stop(self):
        self._stop = True


def start_bg(cmd: str, stdout_pipe=False):
    full = f"bash -lc '{ROS_SETUP} && exec {cmd}'"
    if stdout_pipe:
        return subprocess.Popen(
            full,
            shell=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            preexec_fn=os.setsid,
        )
    return subprocess.Popen(
        full,
        shell=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )


def stop_proc(proc: subprocess.Popen, sig=signal.SIGINT, timeout=8.0):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), sig)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait(timeout=3.0)


def read_bag_counts_and_timestamps(bag_dir: Path):
    db_files = sorted(glob.glob(str(bag_dir / "*.db3")))
    counts = {}
    ts_by_topic = {}
    for db in db_files:
        conn = sqlite3.connect(db)
        cur = conn.cursor()
        topic_map = {tid: name for tid, name in cur.execute("SELECT id, name FROM topics")}
        for name in topic_map.values():
            counts.setdefault(name, 0)
            ts_by_topic.setdefault(name, [])
        for tid, ts in cur.execute("SELECT topic_id, timestamp FROM messages ORDER BY timestamp ASC"):
            name = topic_map[tid]
            counts[name] += 1
            ts_by_topic[name].append(int(ts))
        conn.close()
    return counts, ts_by_topic


class Stage4Driver(Node):
    def __init__(self):
        super().__init__("stage4_pi4b_driver")
        self.cmd_pub = self.create_publisher(PoseStamped, "/gateway/cmd", 10)
        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.last_lpos = None
        self.last_vs = None
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self._on_lpos, qos_be)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status", self._on_vs, qos_be)
        self.cli_takeoff = self.create_client(Trigger, "/gateway/request_takeoff")
        self.cli_enable = self.create_client(Trigger, "/gateway/enable_mission")
        self.cli_disable = self.create_client(Trigger, "/gateway/disable_mission")
        self.cli_land = self.create_client(Trigger, "/gateway/request_land")
        self.cli_reset = self.create_client(Trigger, "/gateway/reset")

    def _on_lpos(self, msg):
        self.last_lpos = msg

    def _on_vs(self, msg):
        self.last_vs = msg

    def spin_sleep(self, duration_s: float):
        t0 = time.monotonic()
        while time.monotonic() - t0 < duration_s:
            rclpy.spin_once(self, timeout_sec=0.02)

    def call_trigger(self, client, name: str, timeout: float = 8.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"Service {name} unavailable")
        fut = client.call_async(Trigger.Request())
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.02)
        if not fut.done():
            raise RuntimeError(f"Service {name} timed out")
        res = fut.result()
        return bool(res.success), str(res.message)

    def publish_cmd(self, x: float, y: float, z: float, stamp_offset_s: float = 0.0):
        msg = PoseStamped()
        now_ns = self.get_clock().now().nanoseconds + int(stamp_offset_s * 1e9)
        if now_ns < 0:
            now_ns = 1
        msg.header.stamp.sec = int(now_ns // 1_000_000_000)
        msg.header.stamp.nanosec = int(now_ns % 1_000_000_000)
        msg.header.frame_id = "ned"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        msg.pose.orientation.w = 1.0
        t_pub = time.monotonic()
        self.cmd_pub.publish(msg)
        return t_pub


def run_part_a_shadow(driver: Stage4Driver):
    print("\n=== PART A: Shadow-Mode Output Isolation (rosbag2 on Pi 4B + Real 6C) ===", flush=True)
    bag_dir = OUT_DIR / "bag_shadow_isolation"
    if bag_dir.exists():
        shutil.rmtree(bag_dir)
    gw_log = OUT_DIR / "shadow_gateway.log"

    gw = start_bg(
        "ros2 run gateway gateway_cmd_whitelist --ros-args "
        "-p mode:=shadow -p feedback_timeout_ms:=1500",
        stdout_pipe=True,
    )
    lc = LogCollector(gw, gw_log)
    bag = None
    try:
        # Wait until gateway receives live 6C position + status + battery ("health":"")
        ts_ok, _ = lc.wait_for(r'"health":""', timeout=15.0)
        if ts_ok is None:
            print("[WARN] Part A: gateway did not reach health:\"\" within 15s (continuing)", flush=True)
        bag = start_bg(
            f"ros2 bag record -o {bag_dir} "
            "/gateway/cmd /fmu/in/trajectory_setpoint /fmu/in/offboard_control_mode /fmu/in/vehicle_command"
        )
        driver.spin_sleep(4.5)

        # Send 50 valid targets at 10 Hz
        valid_sent = 0
        for i in range(50):
            x = 0.5 + 0.02 * i
            driver.publish_cmd(x, 0.2, -2.5)
            valid_sent += 1
            driver.spin_sleep(0.1)

        # Send 3 invalid targets (R1 NaN, R2 Fence, R4 Stale) to prove rules still run in shadow
        driver.publish_cmd(float("nan"), 0.0, -2.5)
        driver.spin_sleep(0.15)
        driver.publish_cmd(25.0, 0.0, -2.5)
        driver.spin_sleep(0.15)
        driver.publish_cmd(1.0, 0.0, -2.5, stamp_offset_s=-2.0)
        driver.spin_sleep(0.15)

        # Attempt service call in shadow mode (must be rejected / zero vehicle_command emitted)
        tk_ok, tk_msg = driver.call_trigger(driver.cli_takeoff, "/gateway/request_takeoff")
        driver.spin_sleep(1.5)
    finally:
        stop_proc(bag, signal.SIGINT, timeout=10.0)
        lc.stop()
        stop_proc(gw, signal.SIGINT, timeout=5.0)

    # Save ros2 bag info verbatim
    info_res = subprocess.run(
        f"bash -lc '{ROS_SETUP} && ros2 bag info {bag_dir}'",
        shell=True,
        capture_output=True,
        text=True,
        timeout=15.0,
    )
    (OUT_DIR / "shadow_bag_info.txt").write_text(info_res.stdout + info_res.stderr, encoding="utf-8")

    counts, _ = read_bag_counts_and_timestamps(bag_dir)

    # Parse shadow_gateway.log events
    shadow_accepts = 0
    shadow_rejects = {}
    for line in gw_log.read_text(encoding="utf-8", errors="replace").splitlines():
        m = LINE_RE.match(line.strip())
        if not m:
            continue
        body = m.group("body").strip()
        if body.startswith("{") and body.endswith("}"):
            try:
                obj = json.loads(NAN_SANITIZE_RE.sub("null", body))
            except json.JSONDecodeError:
                continue
            ev = obj.get("event")
            if ev == "shadow":
                shadow_accepts += 1
            elif ev == "reject":
                rule = obj.get("rule", "UNKNOWN")
                shadow_rejects[rule] = shadow_rejects.get(rule, 0) + 1

    summary = {
        "mode": "shadow",
        "platform": "Raspberry Pi 4B ARM64 + Pixhawk 6C (PL011 @ 921600)",
        "valid_cmds_sent": 50,
        "invalid_cmds_sent": 3,
        "takeoff_service_in_shadow": {"success": tk_ok, "message": tk_msg},
        "rosbag2_topic_counts": {
            "/gateway/cmd": counts.get("/gateway/cmd", 0),
            "/fmu/in/trajectory_setpoint": counts.get("/fmu/in/trajectory_setpoint", 0),
            "/fmu/in/offboard_control_mode": counts.get("/fmu/in/offboard_control_mode", 0),
            "/fmu/in/vehicle_command": counts.get("/fmu/in/vehicle_command", 0),
        },
        "gateway_log_counts": {
            "shadow_would_send": shadow_accepts,
            "reject_by_rule": shadow_rejects,
        },
        "pass": (
            counts.get("/gateway/cmd", 0) >= 50
            and shadow_accepts == 50
            and counts.get("/fmu/in/trajectory_setpoint", 0) == 0
            and counts.get("/fmu/in/offboard_control_mode", 0) == 0
            and counts.get("/fmu/in/vehicle_command", 0) == 0
        ),
    }
    (OUT_DIR / "shadow_isolation_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2), flush=True)
    return summary


def run_part_b_and_c_live(driver: Stage4Driver):
    print("\n=== PART B & C: Live 6C Flight + rosbag2 F6 Heartbeat + N=10 Faults (Pi 4B @ 921600) ===", flush=True)
    bag_dir = OUT_DIR / "bag_live_6c_f6"
    if bag_dir.exists():
        shutil.rmtree(bag_dir)
    gw_log = OUT_DIR / "pi4b_live_gateway.log"

    gw = start_bg(
        "ros2 run gateway gateway_cmd_whitelist --ros-args "
        "-p mode:=live -p feedback_timeout_ms:=1500 -p cmd_timeout_ms:=1000",
        stdout_pipe=True,
    )
    lc = LogCollector(gw, gw_log)
    bag = None
    fault_results = {}
    flight_info = {}

    try:
        # Wait until gateway confirms healthy 6C position + vehicle_status + battery_status
        ts_ok, line_ok = lc.wait_for(r'"health":""', timeout=20.0)
        if ts_ok is None:
            raise RuntimeError('Gateway did not reach health:"" within 20s')
        print(f"[READY] Gateway healthy: {line_ok}", flush=True)
        bag = start_bg(
            f"ros2 bag record -o {bag_dir} "
            "/fmu/in/offboard_control_mode /fmu/in/trajectory_setpoint "
            "/fmu/out/vehicle_local_position /fmu/out/vehicle_status /gateway/cmd"
        )
        driver.spin_sleep(4.0)

        # 1. Takeoff
        cur = lc.cursor()
        ok, msg = driver.call_trigger(driver.cli_takeoff, "/gateway/request_takeoff")
        print(f"[TAKEOFF] trigger ok={ok} msg={msg}", flush=True)
        if not ok:
            raise RuntimeError(f"Takeoff rejected: {msg}")
        ts_hold, line_hold = lc.wait_for(r"state TAKEOFF -> HOLD:", since=cur, timeout=30.0)
        if ts_hold is None:
            raise RuntimeError("Timed out waiting for TAKEOFF -> HOLD")
        print(f"[TAKEOFF] reached HOLD: {line_hold}", flush=True)
        flight_info["takeoff_ok"] = True
        driver.spin_sleep(1.0)

        # 2. Enable mission & fly smooth 18-second box trajectory at 10 Hz
        cur = lc.cursor()
        ok, msg = driver.call_trigger(driver.cli_enable, "/gateway/enable_mission")
        print(f"[MISSION] enable ok={ok} msg={msg}", flush=True)
        if not ok:
            raise RuntimeError(f"Enable mission rejected: {msg}")

        # Smooth waypoints around origin at z=-2.5 m (staying within gentle velocity < 0.8 m/s)
        waypoints = [
            (0.0, 0.0, -2.5),
            (1.5, 0.0, -2.5),
            (1.5, 1.5, -2.5),
            (0.0, 1.5, -2.5),
            (0.0, 0.0, -2.5),
        ]
        # 4 segments * 4.5s = 18.0s (180 commands @ 10 Hz)
        seg_steps = 45
        t_flight_start = time.monotonic()
        pos_trace = []
        for s_idx in range(len(waypoints) - 1):
            x0, y0, z0 = waypoints[s_idx]
            x1, y1, z1 = waypoints[s_idx + 1]
            for k in range(1, seg_steps + 1):
                alpha = k / float(seg_steps)
                tx = x0 + (x1 - x0) * alpha
                ty = y0 + (y1 - y0) * alpha
                tz = z0 + (z1 - z0) * alpha
                driver.publish_cmd(tx, ty, tz)
                if driver.last_lpos is not None:
                    pos_trace.append((
                        round(time.monotonic() - t_flight_start, 3),
                        round(tx, 3), round(ty, 3), round(tz, 3),
                        round(driver.last_lpos.x, 3), round(driver.last_lpos.y, 3), round(driver.last_lpos.z, 3),
                    ))
                driver.spin_sleep(0.1)

        # Hold at origin 1.5s while still publishing valid cmds
        for _ in range(15):
            driver.publish_cmd(0.0, 0.0, -2.5)
            driver.spin_sleep(0.1)

        # Save clean flight trace CSV
        with open(OUT_DIR / "pi4b_live_6c_flight_trace.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "cmd_x", "cmd_y", "cmd_z", "pos_x", "pos_y", "pos_z"])
            w.writerows(pos_trace)

        # Stop rosbag2 NOW so F6 bag strictly contains clean TAKEOFF->HOLD->MISSION flight!
        print("[BAG] Stopping bag_live_6c_f6 cleanly after normal flight...", flush=True)
        stop_proc(bag, signal.SIGINT, timeout=10.0)
        bag = None

        # PART C: N=10 Fault Injection while airborne on real 6C + Pi 4B ARM64 @ 921600
        print("\n=== PART C: Real 6C + Pi 4B ARM64 N=10 Fault Injection (R1, R2, R3, R4, F1/R5) ===", flush=True)

        def keepalive(n=3):
            for _ in range(n):
                driver.publish_cmd(0.0, 0.0, -2.5)
                driver.spin_sleep(0.1)

        keepalive(5)

        # Fast reject rules: R1 (NaN), R2 (Fence), R3 (Jump), R4 (Stale), N=10 each
        fast_cases = [
            ("PI4B_F3_NaN_R1", "R1", lambda: driver.publish_cmd(float("nan"), 0.0, -2.5)),
            ("PI4B_F3_Fence_R2", "R2", lambda: driver.publish_cmd(25.0, 0.0, -2.5)),
            ("PI4B_F3_Jump_R3", "R3", lambda: driver.publish_cmd(7.5, 0.0, -2.5)),
            ("PI4B_F2_Stale_R4", "R4", lambda: driver.publish_cmd(0.0, 0.0, -2.5, stamp_offset_s=-1.0)),
        ]
        for key, rule, fn in fast_cases:
            vals = []
            for trial in range(10):
                keepalive(2)
                cur = lc.cursor()
                t_pub = fn()
                ts_hit, hit_line = lc.wait_for(rf'"event":"reject".*"rule":"{rule}"', since=cur, timeout=3.0)
                if ts_hit is not None:
                    vals.append(round((ts_hit - t_pub) * 1000.0, 3))
                else:
                    print(f"[WARN] {key} trial {trial+1} missed!", flush=True)
                driver.spin_sleep(0.05)
            st = stats_ms(vals)
            st["raw_ms"] = vals
            st["pass"] = (len(vals) == 10)
            fault_results[key] = st
            print(f"[{key}] {st}", flush=True)

        # F1/R5 Command Timeout (N=10): MISSION -> stop cmds -> HOLD
        r5_wall_vals = []
        r5_ros_vals = []
        for trial in range(10):
            # Ensure we are in MISSION
            if trial > 0:
                ok, msg = driver.call_trigger(driver.cli_enable, "/gateway/enable_mission")
                if not ok:
                    raise RuntimeError(f"R5 trial {trial+1} re-enable failed: {msg}")
                driver.spin_sleep(0.15)
            # Send 5 valid cmds @ 10 Hz
            t_last_pub = None
            for _ in range(5):
                t_last_pub = driver.publish_cmd(0.0, 0.0, -2.5)
                driver.spin_sleep(0.1)
            cur = lc.cursor()
            ts_r5, line_r5 = lc.wait_for(r"state MISSION -> HOLD: R5", since=cur, timeout=4.0)
            if ts_r5 is not None:
                dt_wall = round((ts_r5 - t_last_pub) * 1000.0, 2)
                r5_wall_vals.append(dt_wall)
                # Also compute exact ROS timestamp delta from last accept
                m_r5 = LINE_RE.match(line_r5)
                if m_r5:
                    ros_r5 = float(m_r5.group("ros_ts"))
                    # find last accept before cur
                    with lc.lock:
                        prior_lines = list(lc.lines[:cur + 20])
                    last_acc_ros = None
                    for _, pl in prior_lines:
                        mp = LINE_RE.match(pl)
                        if mp and '"event":"accept"' in mp.group("body"):
                            rts = float(mp.group("ros_ts"))
                            if rts < ros_r5:
                                last_acc_ros = rts
                    if last_acc_ros is not None:
                        r5_ros_vals.append(round((ros_r5 - last_acc_ros) * 1000.0, 2))
            else:
                print(f"[WARN] F1/R5 trial {trial+1} missed!", flush=True)
            driver.spin_sleep(0.3)

        r5_st = stats_ms(r5_ros_vals if len(r5_ros_vals) == 10 else r5_wall_vals)
        r5_st["raw_ros_ms"] = r5_ros_vals
        r5_st["raw_wall_ms"] = r5_wall_vals
        r5_st["pass"] = (len(r5_wall_vals) == 10)
        fault_results["PI4B_F1_CmdTimeout_R5"] = r5_st
        print(f"[PI4B_F1_CmdTimeout_R5] {r5_st}", flush=True)

        # Land cleanly
        cur = lc.cursor()
        ok, msg = driver.call_trigger(driver.cli_land, "/gateway/request_land")
        print(f"[LAND] trigger ok={ok} msg={msg}", flush=True)
        ts_idle, line_idle = lc.wait_for(r"state LAND -> IDLE:", since=cur, timeout=35.0)
        print(f"[LAND] reached IDLE: {line_idle}", flush=True)
        flight_info["land_ok"] = (ts_idle is not None)
        if driver.last_lpos is not None:
            flight_info["final_z_m"] = round(driver.last_lpos.z, 3)
        if driver.last_vs is not None:
            flight_info["final_arming_state"] = int(driver.last_vs.arming_state)
    finally:
        if bag is not None:
            stop_proc(bag, signal.SIGINT, timeout=10.0)
        lc.stop()
        stop_proc(gw, signal.SIGINT, timeout=5.0)

    # Save ros2 bag info verbatim
    info_res = subprocess.run(
        f"bash -lc '{ROS_SETUP} && ros2 bag info {bag_dir}'",
        shell=True,
        capture_output=True,
        text=True,
        timeout=15.0,
    )
    (OUT_DIR / "f6_bag_info.txt").write_text(info_res.stdout + info_res.stderr, encoding="utf-8")

    # Parse rosbag2 sqlite3 timestamps for F6 heartbeat and active 921600 lpos
    counts, ts_by_topic = read_bag_counts_and_timestamps(bag_dir)
    hb_ts = ts_by_topic.get("/fmu/in/offboard_control_mode", [])
    hb_dts = []
    if len(hb_ts) >= 2:
        t0_ns = hb_ts[0]
        with open(OUT_DIR / "f6_offboard_heartbeat_dt.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["seq", "t_ns", "t_s", "dt_ms"])
            for i in range(1, len(hb_ts)):
                dt_ms = (hb_ts[i] - hb_ts[i - 1]) / 1e6
                hb_dts.append(dt_ms)
                w.writerow([i, hb_ts[i], f"{(hb_ts[i] - t0_ns) / 1e9:.6f}", f"{dt_ms:.3f}"])

    lp_ts = ts_by_topic.get("/fmu/out/vehicle_local_position", [])
    lp_dts = []
    if len(lp_ts) >= 2:
        t0_ns = lp_ts[0]
        with open(OUT_DIR / "pi4b_pl011_921600_active_lpos_dt.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["seq", "t_ns", "t_s", "dt_ms"])
            for i in range(1, len(lp_ts)):
                dt_ms = (lp_ts[i] - lp_ts[i - 1]) / 1e6
                lp_dts.append(dt_ms)
                w.writerow([i, lp_ts[i], f"{(lp_ts[i] - t0_ns) / 1e9:.6f}", f"{dt_ms:.3f}"])

    live_summary = {
        "platform": "Raspberry Pi 4B ARM64 + Pixhawk 6C (PL011 @ 921600)",
        "flight": flight_info,
        "bag_counts": counts,
        "f6_offboard_heartbeat_dt_ms": stats_ms(hb_dts),
        "f6_heartbeat_hz": round(1000.0 / statistics.mean(hb_dts), 2) if hb_dts else 0.0,
        "f6_heartbeat_gt_100ms": sum(1 for x in hb_dts if x > 100.0),
        "f6_heartbeat_gt_200ms": sum(1 for x in hb_dts if x > 200.0),
        "active_921600_lpos_dt_ms": stats_ms(lp_dts),
        "active_921600_lpos_gaps_gt_200ms": sum(1 for x in lp_dts if x > 200.0),
        "faults": fault_results,
    }
    (OUT_DIR / "stage4_pi4b_6c_summary.json").write_text(json.dumps(live_summary, indent=2), encoding="utf-8")
    print("\n=== LIVE SUMMARY ===", flush=True)
    print(json.dumps(live_summary, indent=2), flush=True)
    return live_summary


def main():
    skip_shadow = "--skip-shadow" in sys.argv
    rclpy.init()
    driver = Stage4Driver()
    batt_shim = start_bg("python3 /home/xy-shiqi/ws_pi/scripts/sih_battery_shim.py --remaining 0.95 --hz 2.0")
    try:
        driver.spin_sleep(1.5)
        if not skip_shadow:
            run_part_a_shadow(driver)
        run_part_b_and_c_live(driver)
    finally:
        stop_proc(batt_shim, signal.SIGINT, timeout=4.0)
        driver.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
