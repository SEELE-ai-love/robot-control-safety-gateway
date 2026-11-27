#!/usr/bin/env python3
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

WS = Path("/home/xy-shiqi/ws_offboard_control")
PX4_DIR = Path("/home/xy-shiqi/PX4-Autopilot")
OUT_DIR = WS / "log" / "fault_injection_2rounds"
OUT_DIR.mkdir(parents=True, exist_ok=True)

ROS_ENV_CMD = "source /opt/ros/humble/setup.bash && source /home/xy-shiqi/ws_offboard_control/install/setup.bash"


def run_ros(cmd, timeout=15):
    full = f"bash -c '{ROS_ENV_CMD} && {cmd}'"
    return subprocess.run(full, shell=True, capture_output=True, text=True, timeout=timeout)


class LogCollector:
    def __init__(self, proc, log_path):
        self.proc = proc
        self.log_path = log_path
        self.lines = []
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

    def cursor(self):
        with self.lock:
            return len(self.lines)

    def wait_for(self, pattern, start_idx=0, timeout=25.0):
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
            time.sleep(0.02)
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


class SitlRig:
    def __init__(self):
        self.gz_proc = None
        self.px4_proc = None
        self.agent_proc = None
        self.gw_proc = None
        self.gw_log = None
        self.pub_proc = None

    def kill_all(self):
        self.stop_pub()
        for p in [self.gw_proc, self.agent_proc, self.px4_proc, self.gz_proc]:
            if p and p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                except Exception:
                    try:
                        p.kill()
                    except Exception:
                        pass
        subprocess.run("pkill -9 -f 'gateway_cmd_whitelist|MicroXRCEAgent|bin/px4|gz sim' 2>/dev/null || true", shell=True)
        time.sleep(1.5)
        self.gz_proc = self.px4_proc = self.agent_proc = self.gw_proc = None

    def start_gazebo(self):
        env = os.environ.copy()
        env["PX4_GZ_SIM_RENDER_ENGINE"] = "ogre"
        env["PX4_GZ_MODELS"] = str(PX4_DIR / "Tools/simulation/gz/models")
        env["PX4_GZ_WORLDS"] = str(PX4_DIR / "Tools/simulation/gz/worlds")
        env["GZ_SIM_RESOURCE_PATH"] = f"{env['PX4_GZ_MODELS']}:{env['PX4_GZ_WORLDS']}"
        gz_log = open(OUT_DIR / "gz_server.log", "w")
        self.gz_proc = subprocess.Popen(
            ["gz", "sim", "--render-engine", "ogre", "-r", "-s",
             str(PX4_DIR / "Tools/simulation/gz/worlds/default.sdf")],
            env=env, stdout=gz_log, stderr=subprocess.STDOUT, preexec_fn=os.setsid
        )
        for _ in range(25):
            r = subprocess.run(
                "gz service -s /world/default/scene/info --reqtype gz.msgs.Empty --reptype gz.msgs.Scene --timeout 2000 --req ''",
                shell=True, capture_output=True, text=True
            )
            if r.returncode == 0 and "ground_plane" in r.stdout:
                return True
            time.sleep(1.0)
        raise RuntimeError("Gazebo server failed to become ready")

    def start_px4(self, tag="init"):
        if self.px4_proc and self.px4_proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.px4_proc.pid), signal.SIGKILL)
            except Exception:
                pass
            time.sleep(1.0)
        # Remove existing x500 model in gz if present before respawning
        subprocess.run(
            'gz service -s /world/default/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 2000 --req \'name: "x500_0" type: MODEL\' >/dev/null 2>&1 || true',
            shell=True
        )
        time.sleep(0.5)
        env = os.environ.copy()
        env["PX4_GZ_STANDALONE"] = "1"
        env["PX4_SIM_MODEL"] = "gz_x500"
        env["PX4_GZ_MODELS"] = str(PX4_DIR / "Tools/simulation/gz/models")
        env["PX4_GZ_WORLDS"] = str(PX4_DIR / "Tools/simulation/gz/worlds")
        env["GZ_SIM_RESOURCE_PATH"] = f"{env['PX4_GZ_MODELS']}:{env['PX4_GZ_WORLDS']}"
        px4_bin = str(PX4_DIR / "build/px4_sitl_default/bin/px4")
        px4_cwd = str(PX4_DIR / "build/px4_sitl_default/src/modules/simulation/gz_bridge")
        self.px4_log_file = open(OUT_DIR / f"px4_{tag}.log", "w")
        self.px4_proc = subprocess.Popen(
            [px4_bin],
            cwd=px4_cwd, env=env,
            stdin=subprocess.PIPE, stdout=self.px4_log_file, stderr=subprocess.STDOUT,
            text=True, bufsize=1, preexec_fn=os.setsid
        )

    def pxh_cmd(self, cmd):
        if self.px4_proc and self.px4_proc.poll() is None and self.px4_proc.stdin:
            self.px4_proc.stdin.write(cmd + "\n")
            self.px4_proc.stdin.flush()

    def start_agent(self):
        if self.agent_proc and self.agent_proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.agent_proc.pid), signal.SIGKILL)
            except Exception:
                pass
            time.sleep(0.5)
        agent_log = open(OUT_DIR / "agent.log", "a")
        self.agent_proc = subprocess.Popen(
            ["/home/xy-shiqi/.local/bin/MicroXRCEAgent", "udp4", "-p", "8888"],
            stdout=agent_log, stderr=subprocess.STDOUT, preexec_fn=os.setsid
        )

    def start_gateway(self, tag="run"):
        if self.gw_proc and self.gw_proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.gw_proc.pid), signal.SIGKILL)
            except Exception:
                pass
            time.sleep(0.5)
        self.gw_proc = subprocess.Popen(
            ["bash", "-c", f"{ROS_ENV_CMD} && exec ros2 run gateway gateway_cmd_whitelist"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
            preexec_fn=os.setsid
        )
        self.gw_log = LogCollector(self.gw_proc, OUT_DIR / f"gateway_{tag}.log")

    def start_pub(self, x=0.5, y=0.0, z=-2.3, rate=10):
        self.stop_pub()
        msg = f'{{header: "auto", pose: {{position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{w: 1.0}}}}}}'
        self.pub_proc = subprocess.Popen(
            ["bash", "-c", f"{ROS_ENV_CMD} && exec ros2 topic pub /gateway/cmd geometry_msgs/msg/PoseStamped '{msg}' --rate {rate}"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
        )

    def stop_pub(self):
        if self.pub_proc and self.pub_proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.pub_proc.pid), signal.SIGKILL)
            except Exception:
                pass
        self.pub_proc = None

    def wait_healthy_idle(self, timeout=60.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            _, sn = self.gw_log.latest_snapshot()
            if sn and sn.get("health") == "" and sn.get("armed") is False:
                if sn.get("state") == "IDLE":
                    return True
                if sn.get("state") in ("RELEASED", "FAULT"):
                    run_ros('ros2 service call /gateway/reset std_srvs/srv/Trigger "{}"')
            time.sleep(0.4)
        raise RuntimeError(f"Timeout waiting for healthy IDLE. Latest snapshot: {self.gw_log.latest_snapshot()}")

    def takeoff_to_hold(self):
        self.wait_healthy_idle()
        run_ros("ros2 param set /gateway mode Live")
        c = self.gw_log.cursor()
        r = run_ros('ros2 service call /gateway/request_takeoff std_srvs/srv/Trigger "{}"')
        if "success=True" not in r.stdout:
            raise RuntimeError(f"request_takeoff failed: {r.stdout} {r.stderr}")
        ts, line, _ = self.gw_log.wait_for(r"state TAKEOFF -> HOLD", start_idx=c, timeout=25.0)
        if not line:
            raise RuntimeError(f"Did not reach HOLD. Latest: {self.gw_log.latest_snapshot()}")
        return ts

    def enter_mission(self, x=0.5, y=0.0, z=-2.3):
        r = run_ros('ros2 service call /gateway/enable_mission std_srvs/srv/Trigger "{}"')
        if "success=True" not in r.stdout:
            raise RuntimeError(f"enable_mission failed: {r.stdout}")
        c = self.gw_log.cursor()
        self.start_pub(x=x, y=y, z=z, rate=10)
        ts, line, _ = self.gw_log.wait_for(r"state HOLD -> MISSION", start_idx=c, timeout=10.0)
        if not line:
            raise RuntimeError(f"Did not reach MISSION. Latest: {self.gw_log.latest_snapshot()}")
        return ts

    def land_and_wait_idle(self, use_pxh=False):
        self.stop_pub()
        if use_pxh:
            self.pxh_cmd("commander mode auto:land")
        else:
            run_ros('ros2 service call /gateway/request_land std_srvs/srv/Trigger "{}"')
        deadline = time.monotonic() + 35.0
        while time.monotonic() < deadline:
            _, sn = self.gw_log.latest_snapshot()
            if sn and sn.get("armed") is False:
                if sn.get("state") == "IDLE":
                    return True
                if sn.get("state") in ("RELEASED", "FAULT") and sn.get("health") == "":
                    r = run_ros('ros2 service call /gateway/reset std_srvs/srv/Trigger "{}"')
                    if "success=True" in r.stdout:
                        return True
            time.sleep(0.5)
        raise RuntimeError(f"Failed to land and return to IDLE. Latest: {self.gw_log.latest_snapshot()}")


def run_round(rig, round_num):
    print(f"\n================ ROUND {round_num} ================", flush=True)
    results = {}

    # --- Ensure flying in MISSION for F1, F2, F3 ---
    rig.takeoff_to_hold()
    rig.enter_mission(x=0.5, y=0.0, z=-2.3)

    # F2: Expired / Missing Stamp (R4)
    c = rig.gw_log.cursor()
    t_inj = time.monotonic()
    run_ros("ros2 topic pub --once /gateway/cmd geometry_msgs/msg/PoseStamped '{header: {stamp: {sec: 100, nanosec: 0}}, pose: {position: {x: 0.6, y: 0.0, z: -2.3}}}'")
    t_det, line_f2, _ = rig.gw_log.wait_for(r'"event":"reject".*"rule":"R4"', start_idx=c, timeout=5.0)
    results["F2_stale_stamp"] = {
        "passed": line_f2 is not None,
        "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
        "evidence": line_f2 or "MISSING"
    }
    print(f"[R{round_num} F2] {results['F2_stale_stamp']}", flush=True)

    # F3: Illegal values (R1 NaN, R2 Fence, R3 Jump)
    f3_hits = {}
    for label, rule, pose in [
        ("R1_NaN", "R1", "{x: .nan, y: 0.0, z: -2.3}"),
        ("R2_Fence", "R2", "{x: 50.0, y: 0.0, z: -2.3}"),
        ("R3_Jump", "R3", "{x: 8.0, y: 8.0, z: -2.3}"),
    ]:
        c = rig.gw_log.cursor()
        t_inj = time.monotonic()
        run_ros(f"ros2 topic pub --once /gateway/cmd geometry_msgs/msg/PoseStamped '{{header: \"auto\", pose: {{position: {pose}}}}}'")
        t_det, line, _ = rig.gw_log.wait_for(rf'"event":"reject".*"rule":"{rule}"', start_idx=c, timeout=5.0)
        f3_hits[label] = {
            "passed": line is not None,
            "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
            "evidence": line or "MISSING"
        }
    results["F3_illegal_values"] = {
        "passed": all(v["passed"] for v in f3_hits.values()),
        "details": f3_hits
    }
    print(f"[R{round_num} F3] passed={results['F3_illegal_values']['passed']}", flush=True)

    # F1: Kill upstream /gateway/cmd node (R5 Dead-man -> HOLD) + Recovery (re-enable -> MISSION)
    c = rig.gw_log.cursor()
    t_inj = time.monotonic()
    rig.stop_pub()
    t_det, line_f1, _ = rig.gw_log.wait_for(r"state MISSION -> HOLD: R5 upstream command timeout", start_idx=c, timeout=5.0)
    t_rec_start = time.monotonic()
    rig.enter_mission(x=0.6, y=0.0, z=-2.3)
    t_rec_end = time.monotonic()
    results["F1_upstream_kill"] = {
        "passed": line_f1 is not None,
        "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
        "recover_ms": round((t_rec_end - t_rec_start) * 1000, 1),
        "evidence": line_f1 or "MISSING"
    }
    print(f"[R{round_num} F1] {results['F1_upstream_kill']}", flush=True)

    # F7: Manual takeover / unexpected exit from Offboard (R8 -> RELEASED)
    rig.stop_pub()
    c = rig.gw_log.cursor()
    t_inj = time.monotonic()
    rig.pxh_cmd("commander mode auto:loiter")
    t_det, line_f7, _ = rig.gw_log.wait_for(r"state (HOLD|MISSION) -> RELEASED", start_idx=c, timeout=5.0)
    t_rec_start = time.monotonic()
    rig.land_and_wait_idle(use_pxh=True)
    t_rec_end = time.monotonic()
    results["F7_manual_takeover"] = {
        "passed": line_f7 is not None,
        "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
        "recover_s": round(t_rec_end - t_rec_start, 2),
        "evidence": line_f7 or "MISSING"
    }
    print(f"[R{round_num} F7] {results['F7_manual_takeover']}", flush=True)

    # F8: Low battery fault (R7 -> FAULT)
    rig.takeoff_to_hold()
    c = rig.gw_log.cursor()
    t_inj = time.monotonic()
    # In SITL battery drains slightly below 1.000 during takeoff; set battery_min=0.9999?
    # Note: battery_min must be < 1.0, and battery_remaining <= battery_min triggers R7 battery below minimum
    run_ros("ros2 param set /gateway battery_min 0.999")
    t_det, line_f8, _ = rig.gw_log.wait_for(r"state HOLD -> FAULT: R7 battery below minimum", start_idx=c, timeout=8.0)
    t_rec_start = time.monotonic()
    run_ros("ros2 param set /gateway battery_min 0.20")
    rig.land_and_wait_idle(use_pxh=True)
    t_rec_end = time.monotonic()
    results["F8_low_battery"] = {
        "passed": line_f8 is not None,
        "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
        "recover_s": round(t_rec_end - t_rec_start, 2),
        "evidence": line_f8 or "MISSING"
    }
    print(f"[R{round_num} F8] {results['F8_low_battery']}", flush=True)

    # F6: Communication blackout / degradation (SIGSTOP MicroXRCEAgent -> R6 FAULT -> SIGCONT recover)
    rig.takeoff_to_hold()
    c = rig.gw_log.cursor()
    t_inj = time.monotonic()
    os.killpg(os.getpgid(rig.agent_proc.pid), signal.SIGSTOP)
    t_det, line_f6, _ = rig.gw_log.wait_for(r"state HOLD -> FAULT: R6", start_idx=c, timeout=6.0)
    t_rec_start = time.monotonic()
    os.killpg(os.getpgid(rig.agent_proc.pid), signal.SIGCONT)
    rig.land_and_wait_idle(use_pxh=True)
    t_rec_end = time.monotonic()
    results["F6_comm_blackout"] = {
        "passed": line_f6 is not None,
        "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
        "recover_s": round(t_rec_end - t_rec_start, 2),
        "evidence": line_f6 or "MISSING"
    }
    print(f"[R{round_num} F6] {results['F6_comm_blackout']}", flush=True)

    # F4: Kill MicroXRCEAgent -> R6 FAULT -> Restart Agent & Recover
    rig.takeoff_to_hold()
    c = rig.gw_log.cursor()
    t_inj = time.monotonic()
    os.killpg(os.getpgid(rig.agent_proc.pid), signal.SIGKILL)
    t_det, line_f4, _ = rig.gw_log.wait_for(r"state HOLD -> FAULT: R6", start_idx=c, timeout=6.0)
    t_rec_start = time.monotonic()
    rig.start_agent()
    rig.land_and_wait_idle(use_pxh=True)
    t_rec_end = time.monotonic()
    results["F4_agent_kill"] = {
        "passed": line_f4 is not None,
        "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
        "recover_s": round(t_rec_end - t_rec_start, 2),
        "evidence": line_f4 or "MISSING"
    }
    print(f"[R{round_num} F4] {results['F4_agent_kill']}", flush=True)

    # F5: PX4 SITL Restart -> R6 FAULT -> Restart PX4 & Recover to IDLE
    rig.takeoff_to_hold()
    c = rig.gw_log.cursor()
    t_inj = time.monotonic()
    os.killpg(os.getpgid(rig.px4_proc.pid), signal.SIGKILL)
    t_det, line_f5, _ = rig.gw_log.wait_for(r"state HOLD -> FAULT: R6", start_idx=c, timeout=6.0)
    t_rec_start = time.monotonic()
    rig.start_px4(tag=f"r{round_num}_restart")
    rig.wait_healthy_idle(timeout=45.0)
    t_rec_end = time.monotonic()
    results["F5_px4_restart"] = {
        "passed": line_f5 is not None,
        "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
        "recover_s": round(t_rec_end - t_rec_start, 2),
        "evidence": line_f5 or "MISSING"
    }
    print(f"[R{round_num} F5] {results['F5_px4_restart']}", flush=True)

    return results


def main():
    rig = SitlRig()
    all_results = {}
    try:
        rig.kill_all()
        print("Starting headless Gazebo...", flush=True)
        rig.start_gazebo()
        print("Starting PX4 SITL...", flush=True)
        rig.start_px4(tag="r1_init")
        print("Starting MicroXRCEAgent...", flush=True)
        rig.start_agent()
        print("Starting gateway_cmd_whitelist...", flush=True)
        rig.start_gateway(tag="all")

        for r in (1, 2):
            all_results[f"round_{r}"] = run_round(rig, r)

        out_json = OUT_DIR / "results.json"
        with open(out_json, "w", encoding="utf-8") as f:
            json.dump(all_results, f, indent=2, ensure_ascii=False)
        print("\n=== ALL 2 ROUNDS COMPLETED ===", flush=True)
        print(json.dumps(all_results, indent=2, ensure_ascii=False), flush=True)
    finally:
        rig.kill_all()


if __name__ == "__main__":
    main()
