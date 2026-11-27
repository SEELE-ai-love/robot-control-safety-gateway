#!/usr/bin/env python3
"""Stage 3 SITL Baseline Suite:
  Part 1: 60s SITL UDP (127.0.0.1:8888) uXRCE-DDS communication link profiling
  Part 2: Canonical F1-F8 statistical fault injection baseline (low-jitter rclpy publisher)
          - F1 (R5 cmd timeout): N=10
          - F2 (R4 stale stamp): N=10
          - F3 (R1 NaN, R2 Fence, R3 Jump): N=10 each
          - F4 (R6 Agent kill), F6 (R6 Agent SIGSTOP), F7 (R8 manual takeover), F8 (R7 low battery): N=flight_trials each
"""

import argparse
import json
import math
import os
import re
import signal
import statistics
import subprocess
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

WS = Path("/home/xy-shiqi/ws_offboard_control")
PX4_DIR = Path("/home/xy-shiqi/PX4-Autopilot")
OUT_DIR = WS / "results" / "stage3_hil"
OUT_DIR.mkdir(parents=True, exist_ok=True)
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
        self.lines = []
        self.lock = threading.Lock()
        self._stop = False
        threading.Thread(target=self._reader, daemon=True).start()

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

    def cursor(self):
        with self.lock:
            return len(self.lines)

    def wait_for(self, pattern, start_idx=0, timeout=25.0):
        rx = re.compile(pattern)
        deadline = time.monotonic() + timeout
        idx = start_idx
        while time.monotonic() < deadline:
            with self.lock:
                cur = len(self.lines)
                while idx < cur:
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


class SitlCmdInjector(Node):
    def __init__(self):
        super().__init__("sitl_n10_injector")
        self.pub = self.create_publisher(PoseStamped, "/gateway/cmd", 10)
        self.lock = threading.Lock()
        self.steady = False
        self.target = (0.5, 0.0, -2.3)
        self.last_pub_t = 0.0
        self.create_timer(0.1, self._tick)

    def _tick(self):
        with self.lock:
            if not self.steady:
                return
            x, y, z = self.target
        self.pub_once(x, y, z, 0.0)
        self.last_pub_t = time.monotonic()

    def start_steady(self, x=0.5, y=0.0, z=-2.3):
        with self.lock:
            self.target = (x, y, z)
            self.steady = True

    def stop_steady(self):
        with self.lock:
            self.steady = False
        return self.last_pub_t or time.monotonic()

    def pub_once(self, x, y, z, stamp_offset_s=0.0):
        m = PoseStamped()
        ns = self.get_clock().now().nanoseconds + int(stamp_offset_s * 1e9)
        m.header.stamp.sec = int(ns // 1_000_000_000)
        m.header.stamp.nanosec = int(ns % 1_000_000_000)
        m.header.frame_id = "ned"
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(z)
        m.pose.orientation.w = 1.0
        t = time.monotonic()
        self.pub.publish(m)
        return t


class SitlRig:
    def __init__(self):
        self.gz_proc = self.px4_proc = self.agent_proc = self.gw_proc = self.gw_log = None

    def _kill(self, p):
        if p and p.poll() is None:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            except Exception:
                try:
                    p.kill()
                except Exception:
                    pass

    def kill_all(self):
        for p in [self.gw_proc, self.agent_proc, self.px4_proc, self.gz_proc]:
            self._kill(p)
        subprocess.run(
            "pkill -9 -f 'gateway_cmd_whitelist|MicroXRCEAgent|bin/px4|gz sim' 2>/dev/null || true",
            shell=True,
        )
        time.sleep(1.5)

    def start_gazebo(self):
        env = os.environ.copy()
        env["PX4_GZ_SIM_RENDER_ENGINE"] = "ogre"
        env["PX4_GZ_MODELS"] = str(PX4_DIR / "Tools/simulation/gz/models")
        env["PX4_GZ_WORLDS"] = str(PX4_DIR / "Tools/simulation/gz/worlds")
        env["GZ_SIM_RESOURCE_PATH"] = f"{env['PX4_GZ_MODELS']}:{env['PX4_GZ_WORLDS']}"
        self.gz_proc = subprocess.Popen(
            ["gz", "sim", "--render-engine", "ogre", "-r", "-s", str(PX4_DIR / "Tools/simulation/gz/worlds/default.sdf")],
            env=env, stdout=open(OUT_DIR / "sitl_gz.log", "w"), stderr=subprocess.STDOUT, preexec_fn=os.setsid,
        )
        for _ in range(30):
            r = subprocess.run(
                "gz service -s /world/default/scene/info --reqtype gz.msgs.Empty --reptype gz.msgs.Scene --timeout 2000 --req ''",
                shell=True, capture_output=True, text=True,
            )
            if r.returncode == 0 and "ground_plane" in r.stdout:
                return
            time.sleep(1.0)
        raise RuntimeError("Gazebo failed to start")

    def start_px4(self):
        subprocess.run(
            'gz service -s /world/default/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 2000 --req \'name: "x500_0" type: MODEL\' >/dev/null 2>&1 || true',
            shell=True,
        )
        time.sleep(0.5)
        env = os.environ.copy()
        env["PX4_GZ_STANDALONE"] = "1"
        env["PX4_SIM_MODEL"] = "gz_x500"
        env["PX4_GZ_MODELS"] = str(PX4_DIR / "Tools/simulation/gz/models")
        env["PX4_GZ_WORLDS"] = str(PX4_DIR / "Tools/simulation/gz/worlds")
        env["GZ_SIM_RESOURCE_PATH"] = f"{env['PX4_GZ_MODELS']}:{env['PX4_GZ_WORLDS']}"
        self.px4_proc = subprocess.Popen(
            [str(PX4_DIR / "build/px4_sitl_default/bin/px4")],
            cwd=str(PX4_DIR / "build/px4_sitl_default/src/modules/simulation/gz_bridge"),
            env=env, stdin=subprocess.PIPE, stdout=open(OUT_DIR / "sitl_px4.log", "w"),
            stderr=subprocess.STDOUT, text=True, bufsize=1, preexec_fn=os.setsid,
        )

    def pxh(self, cmd):
        if self.px4_proc and self.px4_proc.poll() is None and self.px4_proc.stdin:
            self.px4_proc.stdin.write(cmd + "\n")
            self.px4_proc.stdin.flush()

    def start_agent(self):
        self._kill(self.agent_proc)
        time.sleep(0.3)
        self.agent_proc = subprocess.Popen(
            ["/home/xy-shiqi/.local/bin/MicroXRCEAgent", "udp4", "-p", "8888"],
            stdout=open(OUT_DIR / "sitl_agent.log", "a"), stderr=subprocess.STDOUT, preexec_fn=os.setsid,
        )

    def start_gateway(self):
        self.gw_proc = subprocess.Popen(
            ["bash", "-c", f"{ROS_ENV_CMD} && exec ros2 run gateway gateway_cmd_whitelist"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1, preexec_fn=os.setsid,
        )
        self.gw_log = LogCollector(self.gw_proc, OUT_DIR / "sitl_n10_gateway.log")

    def wait_idle(self, timeout=45.0):
        deadline = time.monotonic() + timeout
        clean_streak = 0
        while time.monotonic() < deadline:
            _, sn = self.gw_log.latest_snapshot()
            if sn and sn.get("health") == "" and sn.get("armed") is False:
                if sn.get("state") == "IDLE":
                    clean_streak += 1
                    if clean_streak >= 3:
                        return
                elif sn.get("state") in ("RELEASED", "FAULT"):
                    clean_streak = 0
                    run_ros('ros2 service call /gateway/reset std_srvs/srv/Trigger "{}"')
                    time.sleep(0.6)
            else:
                clean_streak = 0
            time.sleep(0.4)
        raise RuntimeError(f"Timeout waiting for IDLE: {self.gw_log.latest_snapshot()}")

    def takeoff_hold(self):
        for attempt in range(3):
            self.wait_idle()
            run_ros("ros2 param set /gateway mode Live")
            c = self.gw_log.cursor()
            r = run_ros('ros2 service call /gateway/request_takeoff std_srvs/srv/Trigger "{}"')
            if "success=True" not in r.stdout:
                time.sleep(1.5)
                continue
            _, ln, _ = self.gw_log.wait_for(r"state TAKEOFF -> HOLD", start_idx=c, timeout=25.0)
            if ln:
                return
            run_ros('ros2 service call /gateway/reset std_srvs/srv/Trigger "{}"')
            time.sleep(2.0)
        raise RuntimeError(f"HOLD timeout after retries: {self.gw_log.latest_snapshot()}")

    def land_idle(self, use_pxh=True):
        if use_pxh:
            self.pxh("commander mode auto:land")
        else:
            run_ros('ros2 service call /gateway/request_land std_srvs/srv/Trigger "{}"')
        self.wait_idle(timeout=35.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--comms-sec", type=float, default=60.0)
    ap.add_argument("--skip-comms", action="store_true")
    ap.add_argument("--fast-trials", type=int, default=10)
    ap.add_argument("--flight-trials", type=int, default=5)
    args = ap.parse_args()

    rig = SitlRig()
    rclpy.init()
    inj = SitlCmdInjector()
    stop_ev = threading.Event()
    spin_th = threading.Thread(
        target=lambda: [rclpy.spin_once(inj, timeout_sec=0.02) for _ in iter(lambda: not stop_ev.is_set(), False)],
        daemon=True,
    )
    spin_th.start()

    try:
        rig.kill_all()
        print("[1/3] Booting Gazebo + PX4 SITL + MicroXRCEAgent UDP:8888...", flush=True)
        rig.start_gazebo()
        rig.start_agent()
        rig.start_px4()
        time.sleep(5.0)

        if not args.skip_comms:
            print(f"[2/3] Running {args.comms_sec:.0f}s SITL UDP uXRCE-DDS comms profiler...", flush=True)
            subprocess.run(
                f"bash -c '{ROS_ENV_CMD} && python3 {WS}/scripts/comms_profiler.py sitl_udp_8888 {args.comms_sec} {OUT_DIR}'",
                shell=True, check=True,
            )
        else:
            print("[2/3] Skipping comms profiler (already saved).", flush=True)

        print(f"[3/3] Running SITL Canonical F1-F8 Statistical Baseline (fast N={args.fast_trials}, flight N={args.flight_trials})...", flush=True)
        rig.start_gateway()
        time.sleep(2.0)

        lat = {k: [] for k in ["F1_R5", "F2_R4", "F3_R1_NaN", "F3_R2_Fence", "F3_R3_Jump", "F4_AgentKill_R6", "F6_Blackout_R6", "F7_Takeover_R8", "F8_LowBatt_R7"]}

        def enter_mission():
            c = rig.gw_log.cursor()
            run_ros('ros2 service call /gateway/enable_mission std_srvs/srv/Trigger "{}"')
            inj.start_steady(0.5, 0.0, -2.3)
            _, ok, _ = rig.gw_log.wait_for(r"state HOLD -> MISSION", start_idx=c, timeout=8.0)
            assert ok, f"enter_mission fail: {rig.gw_log.latest_snapshot()}"
            time.sleep(0.3)

        # Takeoff once for all fast trials (F2, F3_R1/R2/R3, F1)
        rig.takeoff_hold()
        enter_mission()

        # F2 (R4 Stale Stamp) x N
        for _ in range(args.fast_trials):
            c = rig.gw_log.cursor()
            t0 = inj.pub_once(0.5, 0.0, -2.3, stamp_offset_s=-2.5)
            td, _, _ = rig.gw_log.wait_for(r'"event":"reject".*"rule":"R4"', start_idx=c, timeout=2.0)
            if td:
                lat["F2_R4"].append((td - t0) * 1000.0)
            time.sleep(0.2)

        # F3 (R1 NaN, R2 Fence, R3 Jump) x N each
        for key, rule, xyz in [
            ("F3_R1_NaN", "R1", (float("nan"), 0.0, -2.3)),
            ("F3_R2_Fence", "R2", (50.0, 0.0, -2.3)),
            ("F3_R3_Jump", "R3", (8.0, 8.0, -2.3)),
        ]:
            for _ in range(args.fast_trials):
                c = rig.gw_log.cursor()
                t0 = inj.pub_once(*xyz, stamp_offset_s=0.0)
                td, _, _ = rig.gw_log.wait_for(rf'"event":"reject".*"rule":"{rule}"', start_idx=c, timeout=2.0)
                if td:
                    lat[key].append((td - t0) * 1000.0)
                time.sleep(0.2)

        # F1 (R5 Upstream command timeout) x N
        for i in range(args.fast_trials):
            if i > 0:
                enter_mission()
            c = rig.gw_log.cursor()
            t0 = inj.stop_steady()
            td, _, _ = rig.gw_log.wait_for(r"state MISSION -> HOLD: R5", start_idx=c, timeout=4.0)
            if td:
                lat["F1_R5"].append((td - t0) * 1000.0)
            time.sleep(0.3)

        def save_summary():
            summary = {k: stats_ms(v) for k, v in lat.items()}
            (OUT_DIR / "stage3_sitl_faults_summary.json").write_text(
                json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8"
            )
            return summary

        print(f"[FAST TRIALS DONE] F1={len(lat['F1_R5'])}, F2={len(lat['F2_R4'])}, F3={len(lat['F3_R1_NaN'])}/{len(lat['F3_R2_Fence'])}/{len(lat['F3_R3_Jump'])}", flush=True)
        save_summary()

        # Flight-cycle faults (F7, F8, F6, F4) x flight_trials
        for r_idx in range(args.flight_trials):
            print(f"--- Flight-cycle round {r_idx + 1}/{args.flight_trials} ---", flush=True)
            # F7: Manual takeover (already in HOLD on first round!)
            if r_idx > 0:
                rig.takeoff_hold()
            c = rig.gw_log.cursor()
            t0 = time.monotonic()
            rig.pxh("commander mode auto:loiter")
            td, _, _ = rig.gw_log.wait_for(r"state (HOLD|MISSION) -> RELEASED", start_idx=c, timeout=5.0)
            if td:
                lat["F7_Takeover_R8"].append((td - t0) * 1000.0)
            rig.land_idle(use_pxh=True)
            save_summary()

            # F8: Low battery
            rig.takeoff_hold()
            c = rig.gw_log.cursor()
            t0 = time.monotonic()
            run_ros("ros2 param set /gateway battery_min 0.999")
            td, _, _ = rig.gw_log.wait_for(r"state HOLD -> FAULT: R7", start_idx=c, timeout=8.0)
            if td:
                lat["F8_LowBatt_R7"].append((td - t0) * 1000.0)
            run_ros("ros2 param set /gateway battery_min 0.20")
            rig.land_idle(use_pxh=True)
            save_summary()

            # F6: Comm blackout SIGSTOP -> SIGCONT
            rig.takeoff_hold()
            c = rig.gw_log.cursor()
            t0 = time.monotonic()
            os.killpg(os.getpgid(rig.agent_proc.pid), signal.SIGSTOP)
            td, _, _ = rig.gw_log.wait_for(r"state HOLD -> FAULT: R6", start_idx=c, timeout=6.0)
            if td:
                lat["F6_Blackout_R6"].append((td - t0) * 1000.0)
            os.killpg(os.getpgid(rig.agent_proc.pid), signal.SIGCONT)
            time.sleep(1.5)
            rig.land_idle(use_pxh=True)
            save_summary()

            # F4: Agent SIGKILL -> restart
            rig.takeoff_hold()
            c = rig.gw_log.cursor()
            t0 = time.monotonic()
            os.killpg(os.getpgid(rig.agent_proc.pid), signal.SIGKILL)
            td, _, _ = rig.gw_log.wait_for(r"state HOLD -> FAULT: R6", start_idx=c, timeout=6.0)
            if td:
                lat["F4_AgentKill_R6"].append((td - t0) * 1000.0)
            rig.start_agent()
            time.sleep(3.5)
            rig.land_idle(use_pxh=True)
            save_summary()

        summary = save_summary()
        print("\n=== STAGE 3 SITL FAULT SUMMARY ===", flush=True)
        print(json.dumps(summary, indent=2, ensure_ascii=False), flush=True)
    finally:
        inj.stop_steady()
        stop_ev.set()
        spin_th.join(timeout=1.0)
        inj.destroy_node()
        rclpy.shutdown()
        rig.kill_all()


if __name__ == "__main__":
    main()
