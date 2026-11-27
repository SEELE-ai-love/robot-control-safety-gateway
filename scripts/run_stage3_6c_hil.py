#!/usr/bin/env python3
"""Stage 3 Real Pixhawk 6C HIL Master Suite:
  Part A: Vision-to-6C Hardware Closed-Loop Flight (T1_HIL, T2_HIL, T4_HIL)
  Part B: Real 6C HIL Fault Injection (F1 N=10, F2 N=10, F3 N=10, F5 N=5) via low-jitter rclpy publisher
  Part C: Real 6C F9 Serial Link Severance (Dual-Layer Failsafe: Gateway timeout + PX4 MCU autonomous failsafe)

Strictly obeys all boundaries:
  - Uses FROZEN install/gateway/lib/gateway/gateway_cmd_whitelist (read-only)
  - NEVER runs param set, flash, or airframe changes on Pixhawk 6C
  - Records full raw CSV telemetry + logs under results/stage3_hil/
"""

import csv
import json
import math
import os
import re
import signal
import statistics
import subprocess
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus

WS = Path("/home/xy-shiqi/ws_offboard_control")
OUT_DIR = WS / "results" / "stage3_hil"
OUT_DIR.mkdir(parents=True, exist_ok=True)
INTRINSICS = WS / "src" / "perception" / "config" / "gf100_intrinsics.yaml"
ROS_ENV_CMD = (
    "source /opt/ros/humble/setup.bash && "
    "source /home/xy-shiqi/ws_offboard_control/install/setup.bash"
)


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
        "min_ms": round(min(vals), 2),
        "p50_ms": round(pct(vals, 50), 2),
        "p95_ms": round(pct(vals, 95), 2),
        "max_ms": round(max(vals), 2),
        "mean_ms": round(statistics.mean(vals), 2),
    }


def run_ros(cmd: str, timeout: float = 15.0):
    full = f"bash -c '{ROS_ENV_CMD} && {cmd}'"
    return subprocess.run(full, shell=True, capture_output=True, text=True, timeout=timeout)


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
                f.write(f"[{ts:.3f}] {line}\n")
                with self.lock:
                    self.lines.append((ts, line))
                if self._stop:
                    break

    def cursor(self) -> int:
        with self.lock:
            return len(self.lines)

    def wait_for(self, pattern: str, start_idx: int = 0, timeout: float = 25.0):
        rx = re.compile(pattern)
        deadline = time.monotonic() + timeout
        idx = start_idx
        while time.monotonic() < deadline:
            with self.lock:
                cur_len = len(self.lines)
                while idx < cur_len:
                    ts, line = self.lines[idx]
                    idx += 1
                    if rx.search(line):
                        return ts, line, idx
            time.sleep(0.005)
        return None, None, idx

    def latest_snapshot(self):
        with self.lock:
            for ts, line in reversed(self.lines):
                if '"event":"snapshot"' in line:
                    m = re.search(r'(\{"event":"snapshot".*\})', line)
                    if m:
                        try:
                            return ts, json.loads(m.group(1))
                        except Exception:
                            pass
        return None, None

    def find_all(self, pattern: str, start_idx: int = 0):
        rx = re.compile(pattern)
        with self.lock:
            return [(ts, ln) for ts, ln in self.lines[start_idx:] if rx.search(ln)]


class HilHarnessNode(Node):
    """Low-jitter rclpy telemetry recorder + fault injector for real Pixhawk 6C."""

    def __init__(self):
        super().__init__("stage3_hil_harness")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.lock = threading.Lock()
        self.t0 = time.monotonic()
        self.pos = None  # (x, y, z)
        self.status = None  # (nav_state, arming_state, failsafe, preflight)
        self.phase = "INIT"
        self.trace_rows = []
        self.cmd_pub = self.create_publisher(PoseStamped, "/gateway/cmd", 10)
        self.steady_enabled = False
        self.steady_target = (0.0, 0.0, -2.5)
        self.last_steady_pub_t = 0.0

        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self._on_pos, qos)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status", self._on_status, qos)
        self.create_timer(0.1, self._on_steady_timer)  # 10 Hz steady mission stream when enabled

    def _on_pos(self, msg: VehicleLocalPosition):
        now = time.monotonic()
        with self.lock:
            self.pos = (float(msg.x), float(msg.y), float(msg.z))
            st = self.status or (-1, -1, False, False)
            self.trace_rows.append(
                (now - self.t0, self.phase, msg.x, msg.y, msg.z, st[0], st[1], int(st[2]))
            )

    def _on_status(self, msg: VehicleStatus):
        with self.lock:
            self.status = (
                int(msg.nav_state),
                int(msg.arming_state),
                bool(msg.failsafe),
                bool(msg.pre_flight_checks_pass),
            )

    def _on_steady_timer(self):
        with self.lock:
            if not self.steady_enabled:
                return
            tx, ty, tz = self.steady_target
        self.publish_cmd(tx, ty, tz, stamp_offset_s=0.0)
        self.last_steady_pub_t = time.monotonic()

    def set_phase(self, p: str):
        with self.lock:
            self.phase = p

    def get_pos(self):
        with self.lock:
            return self.pos

    def get_status(self):
        with self.lock:
            return self.status

    def start_steady(self, x: float, y: float, z: float):
        with self.lock:
            self.steady_target = (x, y, z)
            self.steady_enabled = True

    def stop_steady(self) -> float:
        with self.lock:
            self.steady_enabled = False
        return self.last_steady_pub_t or time.monotonic()

    def publish_cmd(self, x: float, y: float, z: float, stamp_offset_s: float = 0.0) -> float:
        msg = PoseStamped()
        now_ros = self.get_clock().now().nanoseconds + int(stamp_offset_s * 1e9)
        msg.header.stamp.sec = int(now_ros // 1_000_000_000)
        msg.header.stamp.nanosec = int(now_ros % 1_000_000_000)
        msg.header.frame_id = "ned"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        msg.pose.orientation.w = 1.0
        t_pub = time.monotonic()
        self.cmd_pub.publish(msg)
        return t_pub

    def save_trace(self, path: Path):
        with self.lock:
            rows = list(self.trace_rows)
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "phase", "x_n", "y_e", "z_d", "nav_state", "arming_state", "failsafe"])
            for r in rows:
                w.writerow([f"{r[0]:.3f}", r[1], f"{r[2]:.4f}", f"{r[3]:.4f}", f"{r[4]:.4f}", r[5], r[6], r[7]])


def kill_pg(p):
    if p and p.poll() is None:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
        except Exception:
            try:
                p.kill()
            except Exception:
                pass


def main():
    rclpy.init()
    node = HilHarnessNode()
    spin_stop = threading.Event()
    spin_thread = threading.Thread(
        target=lambda: [rclpy.spin_once(node, timeout_sec=0.02) for _ in iter(lambda: not spin_stop.is_set(), False)],
        daemon=True,
    )
    spin_thread.start()

    shim_proc = gw_proc = mf_proc = perc_proc = None
    summary = {"hardware": "Pixhawk 6C (PX4 v1.15.4 SIH) + CH340 /dev/ttyUSB0 @ 460800"}

    try:
        # Clean stray nodes (keep MicroXRCEAgent running!)
        subprocess.run(
            "pkill -9 -f 'gateway_cmd_whitelist|mission_follow_node|perception_node|sih_battery_shim' 2>/dev/null || true",
            shell=True,
        )
        time.sleep(0.8)

        # Wait for live 6C position
        for _ in range(30):
            if node.get_pos() is not None and node.get_status() is not None:
                break
            time.sleep(0.2)
        assert node.get_pos() is not None, "No /fmu/out/vehicle_local_position from real 6C!"
        print(f"[INIT] Live 6C connected: pos={node.get_pos()}, status={node.get_status()}", flush=True)

        # Start non-invasive SIH battery shim, frozen gateway, mission_follow
        shim_proc = subprocess.Popen(
            ["bash", "-c", f"{ROS_ENV_CMD} && exec python3 {WS}/scripts/sih_battery_shim.py --remaining 0.95 --hz 2.0"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid,
        )
        gw_proc = subprocess.Popen(
            [
                "bash", "-c",
                f"{ROS_ENV_CMD} && exec {WS}/install/gateway/lib/gateway/gateway_cmd_whitelist "
                f"--ros-args -p mode:=live -p feedback_timeout_ms:=3000",
            ],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1, preexec_fn=os.setsid,
        )
        gw_log = LogCollector(gw_proc, OUT_DIR / "hil_gateway.log")

        mf_params = WS / "src" / "mission_follow" / "config" / "mission_follow_params.yaml"
        mf_proc = subprocess.Popen(
            ["bash", "-c", f"{ROS_ENV_CMD} && exec ros2 run mission_follow mission_follow_node --ros-args --params-file {mf_params}"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1, preexec_fn=os.setsid,
        )
        mf_log = LogCollector(mf_proc, OUT_DIR / "hil_mission_follow.log")

        # Wait for healthy IDLE (auto-reset if RELEASED/FAULT & disarmed)
        deadline = time.monotonic() + 25.0
        while time.monotonic() < deadline:
            _, sn = gw_log.latest_snapshot()
            if sn and sn.get("health") == "" and sn.get("armed") is False:
                if sn.get("state") == "IDLE":
                    break
                if sn.get("state") in ("RELEASED", "FAULT"):
                    run_ros('ros2 service call /gateway/reset std_srvs/srv/Trigger "{}"')
                    time.sleep(1.0)
            time.sleep(0.4)
        _, sn_idle = gw_log.latest_snapshot()
        assert sn_idle and sn_idle.get("state") == "IDLE", f"Gateway not healthy IDLE: {sn_idle}"
        print(f"[IDLE] Real 6C gateway healthy IDLE: {sn_idle}", flush=True)

        # ================= TAKEOFF REAL 6C =================
        node.set_phase("TAKEOFF")
        c = gw_log.cursor()
        r = run_ros('ros2 service call /gateway/request_takeoff std_srvs/srv/Trigger "{}"')
        assert "success=True" in r.stdout, f"Takeoff failed: {r.stdout} {r.stderr}"
        ts_hold, line_hold, _ = gw_log.wait_for(r"state TAKEOFF -> HOLD", start_idx=c, timeout=35.0)
        assert line_hold, f"Real 6C did not reach HOLD: {gw_log.latest_snapshot()}"
        time.sleep(2.0)
        hold_pos = node.get_pos()
        print(f"[HOLD] Real 6C airborne at NED={hold_pos}", flush=True)

        def start_perc(tag, vid, loop=False, delay_ms=0.0):
            nonlocal perc_proc
            kill_pg(perc_proc)
            time.sleep(0.3)
            cmd = (
                f"{ROS_ENV_CMD} && exec ros2 run perception perception_node --ros-args "
                f"-p test_video_path:={vid} -p test_video_loop:={'true' if loop else 'false'} "
                f"-p calibration_file:={INTRINSICS} -p marker_size_m:=0.1545 -p fps:=30 "
                f"-p artificial_delay_ms:={delay_ms}"
            )
            perc_proc = subprocess.Popen(
                ["bash", "-c", cmd],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1, preexec_fn=os.setsid,
            )
            return LogCollector(perc_proc, OUT_DIR / f"hil_perc_{tag}.log")

        # ================= PART A: REAL 6C VISION-TO-HIL =================
        # T1_HIL: Visual Follow on Real Pixhawk 6C
        node.set_phase("T1_VISION_FOLLOW")
        c_gw = gw_log.cursor()
        c_mf = mf_log.cursor()
        p0 = node.get_pos()
        r = run_ros('ros2 service call /gateway/enable_mission std_srvs/srv/Trigger "{}"')
        assert "success=True" in r.stdout, f"T1_HIL enable_mission failed: {r.stdout}"
        plog = start_perc("t1_hil", "/tmp/stage2_follow.avi", loop=False, delay_ms=0.0)
        _, cal_ok, _ = plog.wait_for(r"calibrated=true", timeout=5.0)
        _, m_ok, idx_m = gw_log.wait_for(r"state HOLD -> MISSION", start_idx=c_gw, timeout=10.0)
        assert m_ok, "T1_HIL failed to enter MISSION"
        time.sleep(8.5)
        p1 = node.get_pos()
        kill_pg(perc_proc); perc_proc = None
        gw_log.wait_for(r"state MISSION -> HOLD", start_idx=idx_m, timeout=6.0)
        t1_cmds = mf_log.find_all(r'"event":"cmd_pub"', start_idx=c_mf)
        t1_rejs = gw_log.find_all(r'"event":"reject"', start_idx=c_gw)
        dxy = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        summary["T1_HIL_real_6c_vision_follow"] = {
            "pass": bool(cal_ok and m_ok and len(t1_cmds) > 30 and len(t1_rejs) == 0 and dxy > 0.15),
            "cmd_pub_count": len(t1_cmds),
            "reject_count": len(t1_rejs),
            "start_ned": [round(v, 3) for v in p0],
            "end_ned": [round(v, 3) for v in p1],
            "horizontal_displacement_m": round(dxy, 3),
        }
        print(f"[T1_HIL] {summary['T1_HIL_real_6c_vision_follow']}", flush=True)
        time.sleep(1.5)

        # T2_HIL: Vision Occlusion -> R5 on Real 6C
        node.set_phase("T2_VISION_OCCLUDE")
        c_gw = gw_log.cursor()
        c_mf = mf_log.cursor()
        run_ros('ros2 service call /gateway/enable_mission std_srvs/srv/Trigger "{}"')
        start_perc("t2_hil", "/tmp/stage2_occlude.avi", loop=False, delay_ms=0.0)
        _, m2, idx2 = gw_log.wait_for(r"state HOLD -> MISSION", start_idx=c_gw, timeout=10.0)
        ts_r5, ln_r5, _ = gw_log.wait_for(r"state MISSION -> HOLD", start_idx=idx2, timeout=10.0)
        t2_cmds = mf_log.find_all(r'"event":"cmd_pub"', start_idx=c_mf)
        r5_ms = round((ts_r5 - t2_cmds[-1][0]) * 1000.0, 1) if (ts_r5 and t2_cmds) else None
        kill_pg(perc_proc); perc_proc = None
        summary["T2_HIL_occlusion_r5"] = {
            "pass": bool(m2 and ln_r5 and r5_ms is not None and 200 <= r5_ms <= 2000),
            "r5_detect_ms": r5_ms,
        }
        print(f"[T2_HIL] {summary['T2_HIL_occlusion_r5']}", flush=True)
        time.sleep(1.5)

        # T4_HIL: 1000ms Delay Injection -> R4 on Real 6C
        node.set_phase("T4_VISION_DELAY")
        c_gw = gw_log.cursor()
        run_ros('ros2 service call /gateway/enable_mission std_srvs/srv/Trigger "{}"')
        start_perc("t4_hil", "/tmp/stage2_follow.avi", loop=True, delay_ms=1000.0)
        _, r4_ln, _ = gw_log.wait_for(r'"event":"reject".*"rule":"R4"', start_idx=c_gw, timeout=8.0)
        time.sleep(1.0)
        r4_cnt = len(gw_log.find_all(r'"event":"reject".*"rule":"R4"', start_idx=c_gw))
        _, sn_t4 = gw_log.latest_snapshot()
        kill_pg(perc_proc); perc_proc = None
        summary["T4_HIL_delay_1000ms_r4"] = {
            "pass": bool(r4_ln and r4_cnt >= 1 and sn_t4.get("state") == "HOLD"),
            "r4_reject_count": r4_cnt,
            "state_stayed": sn_t4.get("state") if sn_t4 else None,
        }
        print(f"[T4_HIL] {summary['T4_HIL_delay_1000ms_r4']}", flush=True)
        time.sleep(1.5)

        # Stop mission_follow so Part B has exclusive clean control over /gateway/cmd
        kill_pg(mf_proc); mf_proc = None
        time.sleep(0.5)

        # ================= PART B: REAL 6C HIL FAULT INJECTION (N=10) =================
        # Enter MISSION cleanly at current real 6C hover position
        def enter_steady_mission():
            hp = node.get_pos()
            c_m = gw_log.cursor()
            run_ros('ros2 service call /gateway/enable_mission std_srvs/srv/Trigger "{}"')
            node.start_steady(hp[0], hp[1], hp[2])
            _, ok_m, _ = gw_log.wait_for(r"state HOLD -> MISSION", start_idx=c_m, timeout=8.0)
            assert ok_m, f"Failed to enter steady MISSION: {gw_log.latest_snapshot()}"
            time.sleep(0.5)
            return hp

        node.set_phase("PART_B_F1_F2_F3")
        hp = enter_steady_mission()

        # F1: Out-of-bounds target -> R1 (N=10)
        f1_lat = []
        for _ in range(10):
            c_i = gw_log.cursor()
            t_inj = node.publish_cmd(99.0, 99.0, hp[2], stamp_offset_s=0.0)
            t_det, ln, _ = gw_log.wait_for(r'"event":"reject".*"rule":"R1"', start_idx=c_i, timeout=2.0)
            if t_det:
                f1_lat.append((t_det - t_inj) * 1000.0)
            time.sleep(0.25)
        summary["HIL_F1_geofence_R1"] = {"pass": len(f1_lat) == 10, **stats_ms(f1_lat)}
        print(f"[HIL F1 N=10] {summary['HIL_F1_geofence_R1']}", flush=True)

        # F2: Stale timestamp -> R4 (N=10)
        f2_lat = []
        for _ in range(10):
            c_i = gw_log.cursor()
            t_inj = node.publish_cmd(hp[0], hp[1], hp[2], stamp_offset_s=-2.5)
            t_det, ln, _ = gw_log.wait_for(r'"event":"reject".*"rule":"R4"', start_idx=c_i, timeout=2.0)
            if t_det:
                f2_lat.append((t_det - t_inj) * 1000.0)
            time.sleep(0.25)
        summary["HIL_F2_stale_stamp_R4"] = {"pass": len(f2_lat) == 10, **stats_ms(f2_lat)}
        print(f"[HIL F2 N=10] {summary['HIL_F2_stale_stamp_R4']}", flush=True)

        # F3: Step jump -> R3 (N=10)
        f3_lat = []
        for _ in range(10):
            c_i = gw_log.cursor()
            t_inj = node.publish_cmd(hp[0] + 4.5, hp[1], hp[2], stamp_offset_s=0.0)
            t_det, ln, _ = gw_log.wait_for(r'"event":"reject".*"rule":"R3"', start_idx=c_i, timeout=2.0)
            if t_det:
                f3_lat.append((t_det - t_inj) * 1000.0)
            time.sleep(0.25)
        summary["HIL_F3_step_jump_R3"] = {"pass": len(f3_lat) == 10, **stats_ms(f3_lat)}
        print(f"[HIL F3 N=10] {summary['HIL_F3_step_jump_R3']}", flush=True)

        # F5: Upstream command dropout -> R5 MISSION -> HOLD (N=5)
        node.set_phase("PART_B_F5_R5")
        f5_lat = []
        for trial in range(5):
            if trial > 0:
                enter_steady_mission()
            c_i = gw_log.cursor()
            t_stop = node.stop_steady()
            t_det, ln, _ = gw_log.wait_for(r"state MISSION -> HOLD", start_idx=c_i, timeout=4.0)
            if t_det:
                f5_lat.append((t_det - t_stop) * 1000.0)
            time.sleep(0.6)
        summary["HIL_F5_cmd_timeout_R5"] = {"pass": len(f5_lat) == 5, **stats_ms(f5_lat)}
        print(f"[HIL F5 N=5] {summary['HIL_F5_cmd_timeout_R5']}", flush=True)

        # ================= PART C: REAL 6C F9 SERIAL LINK SEVERANCE =================
        node.set_phase("PART_C_F9_LINK_LOSS")
        enter_steady_mission()
        pre_f9_status = node.get_status()
        c_f9 = gw_log.cursor()
        print(f"[F9] Severing real 6C UART uXRCE-DDS link while airborne in MISSION (status={pre_f9_status})...", flush=True)
        t_cut = time.monotonic()
        subprocess.run("pkill -9 -x MicroXRCEAgent 2>/dev/null || true", shell=True)
        t_gw_fault, ln_f9, _ = gw_log.wait_for(r"state MISSION -> FAULT", start_idx=c_f9, timeout=8.0)
        gw_f9_ms = round((t_gw_fault - t_cut) * 1000.0, 1) if t_gw_fault else None
        node.stop_steady()
        print(f"[F9] Layer-1 Gateway detected link loss in {gw_f9_ms} ms: {ln_f9}", flush=True)

        # Wait 5 more seconds while severed so 6C's own MCU failsafe (COM_OF_LOSS_T) triggers & 6C drops dead XRCE session
        time.sleep(5.0)
        node.set_phase("PART_C_F9_RECONNECT")
        t_re_start = time.monotonic()
        subprocess.Popen(
            [
                "bash", "-c",
                "nohup /home/xy-shiqi/.local/bin/MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 460800 "
                f"> {OUT_DIR}/agent_after_f9.log 2>&1 < /dev/null &",
            ]
        )
        # Wait up to 35s for 6C to reconnect and update vehicle_status
        reconnected = False
        post_f9_status = None
        last_cnt = len(node.trace_rows)
        for _ in range(35):
            time.sleep(1.0)
            if len(node.trace_rows) > last_cnt + 5:
                reconnected = True
                post_f9_status = node.get_status()
                break
        reconnect_s = round(time.monotonic() - t_re_start, 2) if reconnected else None
        print(f"[F9] Reconnected={reconnected} ({reconnect_s}s) | 6C MCU post-disconnect status={post_f9_status}", flush=True)

        # If 6C is still armed in failsafe/loiter, wait for auto-land or cleanly land
        if reconnected and post_f9_status and post_f9_status[1] == 2:
            print("[CLEANUP] Waiting up to 25s for 6C autonomous landing / disarm...", flush=True)
            for _ in range(25):
                st = node.get_status()
                if st and st[1] == 1:
                    post_f9_status = st
                    break
                time.sleep(1.0)

        summary["HIL_F9_serial_link_severance"] = {
            "pass": bool(gw_f9_ms is not None and 2500 <= gw_f9_ms <= 4500),
            "gateway_feedback_timeout_ms_param": 3000,
            "layer1_gateway_detect_ms": gw_f9_ms,
            "layer1_transition_line": ln_f9,
            "pre_cut_6c_status_nav_arm_fs": list(pre_f9_status[:3]) if pre_f9_status else None,
            "reconnected_without_reboot": reconnected,
            "reconnect_elapsed_s": reconnect_s,
            "post_reconnect_6c_status_nav_arm_fs": list(post_f9_status[:3]) if post_f9_status else None,
        }

        node.save_trace(OUT_DIR / "hil_real_6c_flight_trace.csv")
        (OUT_DIR / "stage3_6c_hil_summary.json").write_text(
            json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8"
        )
        print("\n=== STAGE 3 REAL 6C HIL SUMMARY ===", flush=True)
        print(json.dumps(summary, indent=2, ensure_ascii=False), flush=True)

    finally:
        node.stop_steady()
        for p in [perc_proc, mf_proc, gw_proc, shim_proc]:
            kill_pg(p)
        spin_stop.set()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
