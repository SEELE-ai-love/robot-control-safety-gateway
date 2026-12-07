#!/usr/bin/env python3
"""Stage 4 Test 3A: Real ROS 2 Fast-DDS QoS Benchmark on Raspberry Pi 4B ARM64.

Experiment Q1: Live Pixhawk 6C /fmu/out/vehicle_local_position (BEST_EFFORT @ ~98 Hz):
  - RELIABLE subscriber vs BEST_EFFORT subscriber (5.0s each) -> proves RxO QoS mismatch (0 msgs vs ~485 msgs).

Experiment Q2: 50 Hz Publisher + Slow Consumer (35 ms processing time per frame, 8.0s):
  - RELIABLE + KEEP_LAST(50): measures queue backlog & growing end-to-end message age (ms).
  - BEST_EFFORT + KEEP_LAST(1): measures latest-sample freshness (bounded age ~1 period).

Outputs raw CSVs and JSON summary under /home/xy-shiqi/ws_pi/results/stage4_pi4b/.
"""

import csv
import json
import math
import statistics
import threading
import time
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleLocalPosition

OUT_DIR = Path("/home/xy-shiqi/ws_pi/results/stage4_pi4b")
OUT_DIR.mkdir(parents=True, exist_ok=True)


def pct(vals, p):
    if not vals:
        return None
    s = sorted(vals)
    idx = (len(s) - 1) * (p / 100.0)
    lo, hi = int(math.floor(idx)), int(math.ceil(idx))
    return s[lo] if lo == hi else s[lo] + (s[hi] - s[lo]) * (idx - lo)


def summarize(vals):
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


def run_q1_px4_compatibility():
    print("\n=== Q1: Live PX4 /fmu/out/vehicle_local_position QoS Compatibility ===", flush=True)
    res = {}
    for label, rel in [
        ("reliable_mismatch", ReliabilityPolicy.RELIABLE),
        ("best_effort_match", ReliabilityPolicy.BEST_EFFORT),
    ]:
        node = Node(f"qos_q1_{label}")
        qos = QoSProfile(
            reliability=rel,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10 if rel == ReliabilityPolicy.RELIABLE else 1,
        )
        cnt = [0]
        node.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", lambda _m: cnt.__setitem__(0, cnt[0] + 1), qos)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        dur = time.monotonic() - t0
        res[label] = {
            "reliability": "RELIABLE" if rel == ReliabilityPolicy.RELIABLE else "BEST_EFFORT",
            "duration_s": round(dur, 3),
            "received_msgs": cnt[0],
            "hz": round(cnt[0] / dur, 2),
        }
        print(f"  {label}: {res[label]}", flush=True)
        node.destroy_node()
    return res


def run_q2_backlog_case(label: str, rel: ReliabilityPolicy, depth: int, duration_s: float = 8.0, pub_hz: float = 50.0, work_ms: float = 35.0):
    print(f"\n=== Q2 ({label}): pub={pub_hz}Hz, slow_consumer_work={work_ms}ms, dur={duration_s}s ===", flush=True)
    topic = f"/bench/qos_{label}"
    qos = QoSProfile(
        reliability=rel,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
    )
    pub_node = Node(f"qos_pub_{label}")
    sub_node = Node(f"qos_sub_{label}")
    pub = pub_node.create_publisher(PoseStamped, topic, qos)

    records = []
    t_start = [None]
    stop_evt = threading.Event()
    sent_count = [0]

    def on_msg(msg: PoseStamped):
        recv_ns = time.monotonic_ns()
        if t_start[0] is None:
            t_start[0] = recv_ns
        sent_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        seq = int(round(msg.pose.position.x))
        age_ms = (recv_ns - sent_ns) / 1e6
        t_s = (recv_ns - t_start[0]) / 1e9
        records.append((seq, round(t_s, 4), round(age_ms, 3)))
        # Simulate slow consumer (e.g. heavy vision/control work slower than 50 Hz)
        time.sleep(work_ms / 1000.0)

    sub_node.create_subscription(PoseStamped, topic, on_msg, qos)

    # Run subscriber on its own executor thread so slow callback queues inside DDS middleware
    sub_exec = SingleThreadedExecutor()
    sub_exec.add_node(sub_node)

    def sub_loop():
        while not stop_evt.is_set():
            sub_exec.spin_once(timeout_sec=0.05)

    sub_thr = threading.Thread(target=sub_loop, daemon=True)
    sub_thr.start()
    time.sleep(0.5)  # allow discovery

    period_s = 1.0 / pub_hz
    t0 = time.monotonic()
    seq = 0
    while True:
        now = time.monotonic()
        if now - t0 >= duration_s:
            break
        seq += 1
        ns = time.monotonic_ns()
        msg = PoseStamped()
        msg.header.stamp.sec = int(ns // 1_000_000_000)
        msg.header.stamp.nanosec = int(ns % 1_000_000_000)
        msg.pose.position.x = float(seq)
        pub.publish(msg)
        sent_count[0] = seq
        next_t = t0 + seq * period_s
        sleep_s = next_t - time.monotonic()
        if sleep_s > 0:
            time.sleep(sleep_s)

    # Let subscriber drain briefly (0.5s) then stop
    time.sleep(0.5)
    stop_evt.set()
    sub_thr.join(timeout=3.0)
    sub_exec.remove_node(sub_node)
    pub_node.destroy_node()
    sub_node.destroy_node()

    csv_path = OUT_DIR / f"qos_{label}.csv"
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["seq", "t_s", "age_ms"])
        w.writerows(records)

    ages = [r[2] for r in records]
    st = summarize(ages)
    st.update({
        "reliability": "RELIABLE" if rel == ReliabilityPolicy.RELIABLE else "BEST_EFFORT",
        "depth": depth,
        "sent_msgs": sent_count[0],
        "received_msgs": len(records),
        "dropped_or_skipped": sent_count[0] - len(records),
        "exceed_ttl_500ms_count": sum(1 for a in ages if a > 500.0),
        "csv": str(csv_path.name),
    })
    print(f"  {label}: {st}", flush=True)
    return st


def main():
    rclpy.init()
    try:
        q1 = run_q1_px4_compatibility()
        q2_rel = run_q2_backlog_case("reliable_k50", ReliabilityPolicy.RELIABLE, 50)
        q2_be = run_q2_backlog_case("besteffort_k1", ReliabilityPolicy.BEST_EFFORT, 1)
        summary = {
            "platform": "Raspberry Pi 4B ARM64 (ROS 2 Humble Fast-DDS)",
            "q1_px4_topic_compatibility": q1,
            "q2_slow_consumer_backlog": {
                "pub_hz": 50.0,
                "consumer_work_ms": 35.0,
                "duration_s": 8.0,
                "reliable_k50": q2_rel,
                "besteffort_k1": q2_be,
            },
        }
        (OUT_DIR / "qos_experiment_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print("\n=== QOS SUMMARY WRITTEN ===", flush=True)
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
