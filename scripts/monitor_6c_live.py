#!/usr/bin/env python3
"""Pure uXRCE-DDS (UART) live terminal dashboard for Pixhawk 6C / Raspberry Pi headless SSH.
Zero dependency on QGC or USB-C MAVLink."""

import collections
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import TimesyncStatus, VehicleLocalPosition, VehicleStatus

NAV_NAMES = {
    0: "MANUAL", 1: "ALTCTL", 2: "POSCTL/FS", 3: "MISSION", 4: "LOITER",
    5: "RTL", 14: "OFFBOARD", 17: "TAKEOFF", 18: "LAND",
}
ARM_NAMES = {1: "DISARMED(上锁)", 2: "ARMED(解锁)"}


class Monitor6C(Node):
    def __init__(self):
        super().__init__("monitor_6c_live")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.lpos = None
        self.lpos_t = 0.0
        self.lpos_ts = collections.deque(maxlen=100)
        self.status = None
        self.status_t = 0.0
        self.rtt_ms = None
        self.resid_ms = None
        self.ts_t = 0.0

        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self._on_pos, qos)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status", self._on_status, qos)
        self.create_subscription(TimesyncStatus, "/fmu/out/timesync_status", self._on_ts, qos)
        self.create_timer(0.2, self._render)  # 5 Hz crisp refresh

    def _on_pos(self, m: VehicleLocalPosition):
        now = time.monotonic()
        self.lpos = (float(m.x), float(m.y), float(m.z), float(m.vx), float(m.vy), float(m.vz))
        self.lpos_t = now
        self.lpos_ts.append(now)

    def _on_status(self, m: VehicleStatus):
        self.status = (int(m.nav_state), int(m.arming_state), bool(m.failsafe), bool(m.pre_flight_checks_pass))
        self.status_t = time.monotonic()

    def _on_ts(self, m: TimesyncStatus):
        self.rtt_ms = float(m.round_trip_time) / 1000.0
        self.resid_ms = abs(int(m.observed_offset) - int(m.estimated_offset)) / 1000.0
        self.ts_t = time.monotonic()

    def _render(self):
        now = time.monotonic()
        age_pos = (now - self.lpos_t) if self.lpos_t > 0 else 999.0
        link_ok = age_pos < 1.5
        hz = 0.0
        max_dt_ms = 0.0
        if len(self.lpos_ts) >= 2 and link_ok:
            span = self.lpos_ts[-1] - self.lpos_ts[0]
            if span > 0.05:
                hz = (len(self.lpos_ts) - 1) / span
            dts = [(self.lpos_ts[i] - self.lpos_ts[i - 1]) * 1000.0 for i in range(1, len(self.lpos_ts))]
            max_dt_ms = max(dts) if dts else 0.0

        link_str = "\033[1;32m● ONLINE (uXRCE-DDS 串口在线)\033[0m" if link_ok else f"\033[1;31m○ OFFLINE / TIMEOUT ({age_pos:.1f}s)\033[0m"
        if self.status:
            nav, arm, fs, pf = self.status
            nav_s = f"{nav} ({NAV_NAMES.get(nav, 'OTHER')})"
            arm_s = ARM_NAMES.get(arm, str(arm))
            fs_s = "\033[1;31mACTIVE!\033[0m" if fs else "\033[32mfalse\033[0m"
            pf_s = "\033[32mPASS\033[0m" if pf else "\033[33mWAIT\033[0m"
        else:
            nav_s = arm_s = fs_s = pf_s = "waiting..."

        if self.lpos:
            x, y, z, vx, vy, vz = self.lpos
            pos_s = f"N={x:+6.2f} m | E={y:+6.2f} m | Alt(-Z)={-z:+6.2f} m"
            vel_s = f"vN={vx:+5.2f} | vE={vy:+5.2f} | vD={vz:+5.2f} m/s"
        else:
            pos_s = vel_s = "waiting..."

        rtt_s = f"{self.rtt_ms:6.2f} ms (时钟残差 {self.resid_ms:5.2f} ms)" if self.rtt_ms is not None else "waiting..."

        print("\033[2J\033[H", end="")
        print("================================================================")
        print("   Pixhawk 6C 纯串口 uXRCE-DDS 实时监控面板 (无 QGC / 树莓派可用)")
        print("================================================================")
        print(f" 链路状态   : {link_str}")
        print(f" 飞行模式   : {nav_s:<18s} | 电机状态: {arm_s}")
        print(f" 飞控保护   : failsafe={fs_s}  | 飞前自检: {pf_s}")
        print("----------------------------------------------------------------")
        print(f" 位置 NED   : {pos_s}")
        print(f" 速度 NED   : {vel_s}")
        print("----------------------------------------------------------------")
        print(f" 位置帧率   : {hz:5.1f} Hz  | 近期最大帧间隔: {max_dt_ms:6.1f} ms")
        print(f" 时钟同步   : RTT = {rtt_s}")
        print("================================================================")
        print(" 按 Ctrl+C 退出监控（不影响任何控制节点）")


def main():
    rclpy.init()
    node = Monitor6C()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
