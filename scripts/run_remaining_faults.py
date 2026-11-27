#!/usr/bin/env python3
import json
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, "/home/xy-shiqi/ws_offboard_control/scripts")
from run_fault_injection_f1_f8 import OUT_DIR, ROS_ENV_CMD, SitlRig


def run_ros_clean(cmd, timeout=15):
    return subprocess.run(["bash", "-c", f"{ROS_ENV_CMD} && {cmd}"], capture_output=True, text=True, timeout=timeout)


def main():
    rig = SitlRig()
    res = {"F2_rounds": [], "F3_rounds": [], "R2_F6": None, "R2_F4": None, "R2_F5": None}
    try:
        rig.kill_all()
        print("Starting headless Gazebo + PX4 + Agent + Gateway...", flush=True)
        rig.start_gazebo()
        rig.start_px4(tag="rem_init")
        rig.start_agent()
        rig.start_gateway(tag="rem")

        rig.takeoff_to_hold()
        rig.enter_mission(x=0.5, y=0.0, z=-2.3)

        # Run 2 rounds of F2 (R4 stale/missing/future) and F3 (R1 NaN / R2 Fence / R3 Jump)
        for r in (1, 2):
            # F2
            c = rig.gw_log.cursor()
            t_inj = time.monotonic()
            run_ros_clean("ros2 topic pub --once /gateway/cmd geometry_msgs/msg/PoseStamped '{header: {stamp: {sec: 100, nanosec: 0}}, pose: {position: {x: 0.6, y: 0.0, z: -2.3}}}'")
            t_det, line_f2, _ = rig.gw_log.wait_for(r'"event":"reject".*"rule":"R4"', start_idx=c, timeout=8.0)
            f2_entry = {
                "round": r,
                "passed": line_f2 is not None,
                "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
                "evidence": line_f2 or "MISSING"
            }
            res["F2_rounds"].append(f2_entry)
            print(f"[F2 R{r}] {f2_entry}", flush=True)

            # F3
            f3_hits = {}
            for label, rule, pose in [
                ("R1_NaN", "R1", "{x: .nan, y: 0.0, z: -2.3}"),
                ("R2_Fence", "R2", "{x: 50.0, y: 0.0, z: -2.3}"),
                ("R3_Jump", "R3", "{x: 8.0, y: 8.0, z: -2.3}"),
            ]:
                c = rig.gw_log.cursor()
                t_inj = time.monotonic()
                run_ros_clean(f"ros2 topic pub --once /gateway/cmd geometry_msgs/msg/PoseStamped '{{header: \"auto\", pose: {{position: {pose}}}}}'")
                t_det, line, _ = rig.gw_log.wait_for(rf'"event":"reject".*"rule":"{rule}"', start_idx=c, timeout=8.0)
                f3_hits[label] = {
                    "passed": line is not None,
                    "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
                    "evidence": line or "MISSING"
                }
            f3_entry = {"round": r, "passed": all(v["passed"] for v in f3_hits.values()), "details": f3_hits}
            res["F3_rounds"].append(f3_entry)
            print(f"[F3 R{r}] passed={f3_entry['passed']} -> { {k: v['detect_ms'] for k, v in f3_hits.items()} }", flush=True)

        # Stop pub -> back to HOLD -> run Round 2 F6
        rig.stop_pub()
        time.sleep(1.5)
        c = rig.gw_log.cursor()
        t_inj = time.monotonic()
        os.killpg(os.getpgid(rig.agent_proc.pid), signal.SIGSTOP)
        t_det, line_f6, _ = rig.gw_log.wait_for(r"state HOLD -> FAULT: R6", start_idx=c, timeout=6.0)
        t_rec_start = time.monotonic()
        os.killpg(os.getpgid(rig.agent_proc.pid), signal.SIGCONT)
        rig.land_and_wait_idle(use_pxh=True)
        t_rec_end = time.monotonic()
        res["R2_F6"] = {
            "passed": line_f6 is not None,
            "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
            "recover_s": round(t_rec_end - t_rec_start, 2),
            "evidence": line_f6 or "MISSING"
        }
        print(f"[R2 F6] {res['R2_F6']}", flush=True)

        # Round 2 F4
        rig.takeoff_to_hold()
        c = rig.gw_log.cursor()
        t_inj = time.monotonic()
        os.killpg(os.getpgid(rig.agent_proc.pid), signal.SIGKILL)
        t_det, line_f4, _ = rig.gw_log.wait_for(r"state HOLD -> FAULT: R6", start_idx=c, timeout=6.0)
        t_rec_start = time.monotonic()
        rig.start_agent()
        rig.land_and_wait_idle(use_pxh=True)
        t_rec_end = time.monotonic()
        res["R2_F4"] = {
            "passed": line_f4 is not None,
            "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
            "recover_s": round(t_rec_end - t_rec_start, 2),
            "evidence": line_f4 or "MISSING"
        }
        print(f"[R2 F4] {res['R2_F4']}", flush=True)

        # Round 2 F5
        rig.takeoff_to_hold()
        c = rig.gw_log.cursor()
        t_inj = time.monotonic()
        os.killpg(os.getpgid(rig.px4_proc.pid), signal.SIGKILL)
        t_det, line_f5, _ = rig.gw_log.wait_for(r"state HOLD -> FAULT: R6", start_idx=c, timeout=6.0)
        t_rec_start = time.monotonic()
        rig.start_px4(tag="r2_restart")
        rig.wait_healthy_idle(timeout=45.0)
        t_rec_end = time.monotonic()
        res["R2_F5"] = {
            "passed": line_f5 is not None,
            "detect_ms": round((t_det - t_inj) * 1000, 1) if t_det else -1,
            "recover_s": round(t_rec_end - t_rec_start, 2),
            "evidence": line_f5 or "MISSING"
        }
        print(f"[R2 F5] {res['R2_F5']}", flush=True)

        with open(OUT_DIR / "results_remaining.json", "w", encoding="utf-8") as f:
            json.dump(res, f, indent=2, ensure_ascii=False)
        print("=== REMAINING COMPLETED ===", flush=True)
    finally:
        rig.kill_all()


if __name__ == "__main__":
    main()
