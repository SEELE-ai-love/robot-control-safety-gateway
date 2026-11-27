#!/usr/bin/env python3
"""Stage 2 end-to-end visual follow & fault injection test suite (T1, T2, T3-stream, T4).

Stack under test:
  Gazebo (headless) <-> PX4 SITL <-> MicroXRCEAgent <-> gateway_cmd_whitelist (FROZEN)
                                                              ^
                                                        /gateway/cmd
                                                              |
  synthetic MJPG -> perception_node (gf100_intrinsics.yaml) -> /perception/marker -> mission_follow_node
"""

import json
import os
import re
import shutil
import signal
import subprocess
import threading
import time
from pathlib import Path

WS = Path("/home/xy-shiqi/ws_offboard_control")
PX4_DIR = Path("/home/xy-shiqi/PX4-Autopilot")
OUT_DIR = WS / "results" / "mission_follow"
OUT_DIR.mkdir(parents=True, exist_ok=True)

INTRINSICS = WS / "src" / "perception" / "config" / "gf100_intrinsics.yaml"
ROS_ENV_CMD = (
    "source /opt/ros/humble/setup.bash && "
    "source /home/xy-shiqi/ws_offboard_control/install/setup.bash"
)


def run_ros(cmd: str, timeout: float = 15.0) -> subprocess.CompletedProcess:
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

    def find_all(self, pattern: str, start_idx: int = 0):
        rx = re.compile(pattern)
        with self.lock:
            return [(ts, ln) for ts, ln in self.lines[start_idx:] if rx.search(ln)]


def build_stage2_videos():
    cpp = Path("/tmp/gen_stage2_videos.cpp")
    cpp.write_text(
        r'''#include <cmath>
#include <iostream>
#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

static cv::Mat renderFrame(const cv::Mat & marker_bgr, int W, int H, int sz, int cx_off, int cy_off) {
  cv::Mat frame(H, W, CV_8UC3, cv::Scalar(235, 235, 235));
  cv::Mat resized;
  cv::resize(marker_bgr, resized, cv::Size(sz, sz), 0, 0, cv::INTER_AREA);
  int x0 = (W - sz) / 2 + cx_off;
  int y0 = (H - sz) / 2 + cy_off;
  if (x0 >= 0 && y0 >= 0 && x0 + sz <= W && y0 + sz <= H) {
    resized.copyTo(frame(cv::Rect(x0, y0, sz, sz)));
  }
  return frame;
}

int main() {
  const int W = 640, H = 480, FPS = 30;
  auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
  cv::Mat marker, marker_bgr;
  cv::aruco::drawMarker(dict, 0, 300, marker, 1);
  cv::cvtColor(marker, marker_bgr, cv::COLOR_GRAY2BGR);

  const int fourcc = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
  // 1) stage2_follow.avi (12s): 2s centered at ~1.0m (sz=114), then smooth shrink->74 (~1.55m) & shift right +80px
  {
    cv::VideoWriter w("/tmp/stage2_follow.avi", fourcc, FPS, cv::Size(W, H));
    for (int i = 0; i < FPS * 2; ++i) {
      w.write(renderFrame(marker_bgr, W, H, 114, 0, 0));
    }
    for (int i = 0; i < FPS * 4; ++i) {
      double t = static_cast<double>(i) / (FPS * 4);
      int sz = static_cast<int>(std::round(114.0 - 40.0 * t));
      int dx = static_cast<int>(std::round(80.0 * t));
      w.write(renderFrame(marker_bgr, W, H, sz, dx, 0));
    }
    for (int i = 0; i < FPS * 6; ++i) {
      w.write(renderFrame(marker_bgr, W, H, 74, 80, 0));
    }
  }
  // 2) stage2_occlude.avi (8s): 2.5s centered marker, then 5.5s solid gray (occluded)
  {
    cv::VideoWriter w("/tmp/stage2_occlude.avi", fourcc, FPS, cv::Size(W, H));
    cv::Mat vis = renderFrame(marker_bgr, W, H, 114, 0, 0);
    cv::Mat occ(H, W, CV_8UC3, cv::Scalar(120, 120, 120));
    for (int i = 0; i < static_cast<int>(FPS * 2.5); ++i) w.write(vis);
    for (int i = 0; i < static_cast<int>(FPS * 5.5); ++i) w.write(occ);
  }
  // 3) stage2_short.avi (2.5s): visible marker then EOF (simulates camera disconnect when file removed)
  {
    cv::VideoWriter w("/tmp/stage2_short.avi", fourcc, FPS, cv::Size(W, H));
    cv::Mat vis = renderFrame(marker_bgr, W, H, 114, 0, 0);
    for (int i = 0; i < static_cast<int>(FPS * 2.5); ++i) w.write(vis);
  }
  std::cout << "STAGE2_VIDEOS_READY\n";
  return 0;
}
''',
        encoding="utf-8",
    )
    subprocess.run(
        "g++ -O2 /tmp/gen_stage2_videos.cpp -o /tmp/gen_stage2_videos $(pkg-config --cflags --libs opencv4) && /tmp/gen_stage2_videos",
        shell=True,
        check=True,
    )


class Stage2Rig:
    def __init__(self):
        self.gz_proc = None
        self.px4_proc = None
        self.agent_proc = None
        self.gw_proc = None
        self.gw_log = None
        self.mf_proc = None
        self.mf_log = None
        self.perc_proc = None
        self.perc_log = None

    def _kill_proc(self, p):
        if p and p.poll() is None:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            except Exception:
                try:
                    p.kill()
                except Exception:
                    pass

    def stop_perception(self):
        self._kill_proc(self.perc_proc)
        self.perc_proc = None
        time.sleep(0.4)

    def kill_all(self):
        for p in [self.perc_proc, self.mf_proc, self.gw_proc, self.agent_proc, self.px4_proc, self.gz_proc]:
            self._kill_proc(p)
        subprocess.run(
            "pkill -9 -f 'gateway_cmd_whitelist|mission_follow_node|perception_node|MicroXRCEAgent|bin/px4|gz sim' 2>/dev/null || true",
            shell=True,
        )
        time.sleep(1.5)

    def start_gazebo(self):
        env = os.environ.copy()
        env["PX4_GZ_SIM_RENDER_ENGINE"] = "ogre"
        env["PX4_GZ_MODELS"] = str(PX4_DIR / "Tools/simulation/gz/models")
        env["PX4_GZ_WORLDS"] = str(PX4_DIR / "Tools/simulation/gz/worlds")
        env["GZ_SIM_RESOURCE_PATH"] = f"{env['PX4_GZ_MODELS']}:{env['PX4_GZ_WORLDS']}"
        gz_log = open(OUT_DIR / "gz_server.log", "w")
        self.gz_proc = subprocess.Popen(
            ["gz", "sim", "--render-engine", "ogre", "-r", "-s", str(PX4_DIR / "Tools/simulation/gz/worlds/default.sdf")],
            env=env, stdout=gz_log, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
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
        px4_log = open(OUT_DIR / "px4_sitl.log", "w")
        self.px4_proc = subprocess.Popen(
            [str(PX4_DIR / "build/px4_sitl_default/bin/px4")],
            cwd=str(PX4_DIR / "build/px4_sitl_default/src/modules/simulation/gz_bridge"),
            env=env, stdin=subprocess.PIPE, stdout=px4_log, stderr=subprocess.STDOUT,
            text=True, bufsize=1, preexec_fn=os.setsid,
        )

    def start_agent(self):
        agent_log = open(OUT_DIR / "agent.log", "w")
        self.agent_proc = subprocess.Popen(
            ["/home/xy-shiqi/.local/bin/MicroXRCEAgent", "udp4", "-p", "8888"],
            stdout=agent_log, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
        )

    def start_gateway(self):
        self.gw_proc = subprocess.Popen(
            ["bash", "-c", f"{ROS_ENV_CMD} && exec ros2 run gateway gateway_cmd_whitelist"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1, preexec_fn=os.setsid,
        )
        self.gw_log = LogCollector(self.gw_proc, OUT_DIR / "gateway.log")

    def start_mission_follow(self):
        params = WS / "src" / "mission_follow" / "config" / "mission_follow_params.yaml"
        self.mf_proc = subprocess.Popen(
            ["bash", "-c", f"{ROS_ENV_CMD} && exec ros2 run mission_follow mission_follow_node --ros-args --params-file {params}"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1, preexec_fn=os.setsid,
        )
        self.mf_log = LogCollector(self.mf_proc, OUT_DIR / "mission_follow.log")

    def start_perception(self, tag: str, video_path: str, loop: bool = True, artificial_delay_ms: float = 0.0):
        self.stop_perception()
        cmd = (
            f"{ROS_ENV_CMD} && exec ros2 run perception perception_node --ros-args "
            f"-p test_video_path:={video_path} "
            f"-p test_video_loop:={'true' if loop else 'false'} "
            f"-p calibration_file:={INTRINSICS} "
            f"-p marker_size_m:=0.1545 "
            f"-p fps:=30 "
            f"-p artificial_delay_ms:={artificial_delay_ms}"
        )
        self.perc_proc = subprocess.Popen(
            ["bash", "-c", cmd],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1, preexec_fn=os.setsid,
        )
        self.perc_log = LogCollector(self.perc_proc, OUT_DIR / f"perception_{tag}.log")

    def wait_healthy_idle(self, timeout=60.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            _, sn = self.gw_log.latest_snapshot()
            if sn and sn.get("health") == "" and sn.get("armed") is False and sn.get("state") == "IDLE":
                return
            time.sleep(0.4)
        raise RuntimeError(f"Timeout waiting for healthy IDLE: {self.gw_log.latest_snapshot()}")

    def takeoff_to_hold(self):
        self.wait_healthy_idle()
        run_ros("ros2 param set /gateway mode Live")
        c = self.gw_log.cursor()
        r = run_ros('ros2 service call /gateway/request_takeoff std_srvs/srv/Trigger "{}"')
        if "success=True" not in r.stdout:
            raise RuntimeError(f"request_takeoff failed: {r.stdout} {r.stderr}")
        ts, line, _ = self.gw_log.wait_for(r"state TAKEOFF -> HOLD", start_idx=c, timeout=25.0)
        if not line:
            raise RuntimeError(f"Did not reach HOLD: {self.gw_log.latest_snapshot()}")
        return ts


def main():
    build_stage2_videos()
    rig = Stage2Rig()
    summary = {}
    try:
        print("[1/5] Starting Gazebo + PX4 SITL + MicroXRCEAgent + gateway + mission_follow...", flush=True)
        rig.start_gazebo()
        rig.start_agent()
        rig.start_px4()
        time.sleep(4.0)
        rig.start_gateway()
        rig.start_mission_follow()
        time.sleep(2.0)

        # Boundary check: runtime node info on /mission_follow_node
        ni = run_ros("ros2 node info /mission_follow_node")
        (OUT_DIR / "mission_follow_node_info.log").write_text(ni.stdout, encoding="utf-8")
        has_fmu_in_pub = False
        in_pub_section = False
        for line in ni.stdout.splitlines():
            if "Publishers:" in line:
                in_pub_section = True
                continue
            if in_pub_section and line.strip().endswith(":") and not line.strip().startswith("/"):
                in_pub_section = False
            if in_pub_section and "/fmu/in/" in line:
                has_fmu_in_pub = True
        summary["boundary_zero_fmu_in_pub"] = (not has_fmu_in_pub)
        print(f"[BOUNDARY] mission_follow zero /fmu/in/* publishers = {not has_fmu_in_pub}", flush=True)

        print("[2/5] Taking off to HOLD...", flush=True)
        rig.takeoff_to_hold()
        time.sleep(1.5)
        _, sn_hold = rig.gw_log.latest_snapshot()
        print(f"[HOLD] snapshot = {sn_hold}", flush=True)

        # ================= T1: Visual Follow =================
        print("[3/5] Running T1: Visual Follow (calibrated GF100 K/D -> mission_follow -> gateway -> PX4)...", flush=True)
        c_gw = rig.gw_log.cursor()
        c_mf = rig.mf_log.cursor()
        r = run_ros('ros2 service call /gateway/enable_mission std_srvs/srv/Trigger "{}"')
        assert "success=True" in r.stdout, f"enable_mission failed: {r.stdout}"
        rig.start_perception("t1_follow", "/tmp/stage2_follow.avi", loop=False, artificial_delay_ms=0.0)

        _, cal_line, _ = rig.perc_log.wait_for(r"calibrated=true", timeout=5.0)
        ts_m, line_m, _ = rig.gw_log.wait_for(r"state HOLD -> MISSION", start_idx=c_gw, timeout=10.0)
        assert line_m, f"T1 failed to enter MISSION: {rig.gw_log.latest_snapshot()}"
        _, sn_t1_start = rig.gw_log.latest_snapshot()

        time.sleep(8.0)  # allow drone to follow moving marker
        _, sn_t1_end = rig.gw_log.latest_snapshot()
        t1_cmds = rig.mf_log.find_all(r'"event":"cmd_pub"', start_idx=c_mf)
        t1_rejects = rig.gw_log.find_all(r'"event":"reject"', start_idx=c_gw)
        rig.stop_perception()
        # Wait for natural R5 back to HOLD before T2
        rig.gw_log.wait_for(r"state MISSION -> HOLD", start_idx=c_gw, timeout=5.0)

        start_pos = sn_t1_start.get("pos", [0, 0, 0])
        end_pos = sn_t1_end.get("pos", [0, 0, 0])
        delta_xy = ((end_pos[0] - start_pos[0]) ** 2 + (end_pos[1] - start_pos[1]) ** 2) ** 0.5
        summary["T1_visual_follow"] = {
            "pass": bool(cal_line and line_m and len(t1_cmds) > 30 and delta_xy > 0.15 and len(t1_rejects) == 0),
            "calibrated_true": bool(cal_line),
            "cmd_pub_count": len(t1_cmds),
            "reject_count": len(t1_rejects),
            "start_pos_ned": start_pos,
            "end_pos_ned": end_pos,
            "horizontal_displacement_m": round(delta_xy, 3),
        }
        print(f"[T1] {summary['T1_visual_follow']}", flush=True)
        time.sleep(1.5)

        # ================= T2: Occlusion -> R5 HOLD =================
        print("[4/5] Running T2: Occlusion -> R5 MISSION -> HOLD...", flush=True)
        c_gw = rig.gw_log.cursor()
        c_mf = rig.mf_log.cursor()
        r = run_ros('ros2 service call /gateway/enable_mission std_srvs/srv/Trigger "{}"')
        assert "success=True" in r.stdout, f"T2 enable_mission failed: {r.stdout}"
        rig.start_perception("t2_occlude", "/tmp/stage2_occlude.avi", loop=False, artificial_delay_ms=0.0)
        ts_enter, line_enter, idx_enter = rig.gw_log.wait_for(r"state HOLD -> MISSION", start_idx=c_gw, timeout=10.0)
        assert line_enter, "T2 failed to enter MISSION"
        ts_hold, line_hold, _ = rig.gw_log.wait_for(r"state MISSION -> HOLD", start_idx=idx_enter, timeout=10.0)
        t2_cmds = rig.mf_log.find_all(r'"event":"cmd_pub"', start_idx=c_mf)
        last_cmd_ts = t2_cmds[-1][0] if t2_cmds else ts_enter
        r5_latency_ms = round((ts_hold - last_cmd_ts) * 1000.0, 1) if ts_hold else None
        rig.stop_perception()
        summary["T2_occlusion_r5_hold"] = {
            "pass": bool(line_enter and line_hold and r5_latency_ms is not None and 200 <= r5_latency_ms <= 1500),
            "r5_detect_ms_after_last_cmd": r5_latency_ms,
            "transition_line": line_hold,
        }
        print(f"[T2] {summary['T2_occlusion_r5_hold']}", flush=True)
        time.sleep(1.5)

        # ================= T3-stream: Camera Disconnect / grab() Failure -> R5 HOLD =================
        print("[4.5/5] Running T3-stream: Stream disconnect (grab fail) -> R5 HOLD + node alive...", flush=True)
        tmp_vid = Path("/tmp/stage2_t3_live.avi")
        shutil.copy("/tmp/stage2_short.avi", tmp_vid)
        c_gw = rig.gw_log.cursor()
        c_mf = rig.mf_log.cursor()
        r = run_ros('ros2 service call /gateway/enable_mission std_srvs/srv/Trigger "{}"')
        assert "success=True" in r.stdout, f"T3 enable_mission failed: {r.stdout}"
        rig.start_perception("t3_disconnect", str(tmp_vid), loop=False, artificial_delay_ms=0.0)
        _, line_enter3, idx_enter3 = rig.gw_log.wait_for(r"state HOLD -> MISSION", start_idx=c_gw, timeout=10.0)
        assert line_enter3, "T3 failed to enter MISSION"
        # Remove file while streaming so EOF -> grab() fail -> reopen fail (same path as USB unplug)
        tmp_vid.unlink(missing_ok=True)
        ts_grab_err, line_grab_err, _ = rig.perc_log.wait_for(r"Camera grab\(\) failed", timeout=8.0)
        ts_hold3, line_hold3, _ = rig.gw_log.wait_for(r"state MISSION -> HOLD", start_idx=idx_enter3, timeout=8.0)
        node_still_alive = (rig.perc_proc.poll() is None)
        t3_cmds = rig.mf_log.find_all(r'"event":"cmd_pub"', start_idx=c_mf)
        t3_latency_ms = round((ts_hold3 - t3_cmds[-1][0]) * 1000.0, 1) if (ts_hold3 and t3_cmds) else None
        rig.stop_perception()
        summary["T3_stream_loss_r5_hold"] = {
            "pass": bool(line_grab_err and line_hold3 and node_still_alive),
            "grab_error_logged": bool(line_grab_err),
            "perception_node_alive": node_still_alive,
            "r5_detect_ms_after_last_cmd": t3_latency_ms,
        }
        print(f"[T3] {summary['T3_stream_loss_r5_hold']}", flush=True)
        time.sleep(1.5)

        # ================= T4: Artificial 1000ms Delay -> R4 Stale Stamp =================
        print("[5/5] Running T4: artificial_delay_ms=1000 -> mission_follow preserves stamp -> gateway R4 reject...", flush=True)
        c_gw = rig.gw_log.cursor()
        c_mf = rig.mf_log.cursor()
        r = run_ros('ros2 service call /gateway/enable_mission std_srvs/srv/Trigger "{}"')
        assert "success=True" in r.stdout, f"T4 enable_mission failed: {r.stdout}"
        rig.start_perception("t4_delay", "/tmp/stage2_follow.avi", loop=True, artificial_delay_ms=1000.0)
        ts_r4, line_r4, _ = rig.gw_log.wait_for(r'"event":"reject".*"rule":"R4"', start_idx=c_gw, timeout=8.0)
        time.sleep(1.0)
        t4_r4_all = rig.gw_log.find_all(r'"event":"reject".*"rule":"R4"', start_idx=c_gw)
        t4_mf_cmds = rig.mf_log.find_all(r'"event":"cmd_pub"', start_idx=c_mf)
        sample_age_ms = None
        if t4_mf_cmds:
            m = re.search(r'"age_ms":([0-9.]+)', t4_mf_cmds[0][1])
            if m:
                sample_age_ms = float(m.group(1))
        _, sn_t4 = rig.gw_log.latest_snapshot()
        rig.stop_perception()
        summary["T4_delay_1000ms_r4_reject"] = {
            "pass": bool(line_r4 and len(t4_r4_all) >= 1 and sample_age_ms is not None and sample_age_ms >= 950.0 and sn_t4.get("state") == "HOLD"),
            "r4_reject_count": len(t4_r4_all),
            "sample_cmd_age_ms": sample_age_ms,
            "gateway_state_stayed": sn_t4.get("state") if sn_t4 else None,
            "sample_r4_line": line_r4,
        }
        print(f"[T4] {summary['T4_delay_1000ms_r4_reject']}", flush=True)

        # Land cleanly
        run_ros('ros2 service call /gateway/request_land std_srvs/srv/Trigger "{}"')
        time.sleep(3.0)

        out_json = OUT_DIR / "stage2_t1_t4_summary.json"
        out_json.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
        print("\n=== STAGE 2 SUMMARY ===", flush=True)
        print(json.dumps(summary, indent=2, ensure_ascii=False), flush=True)
    finally:
        rig.kill_all()


if __name__ == "__main__":
    main()
