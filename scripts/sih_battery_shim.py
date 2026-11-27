#!/usr/bin/env python3
"""SIH-only bench battery_status shim (simulates PX4 SITL battery_simulator).

Why needed: In PX4 v1.15.4 ROMFS/init.d/rcS (SYS_HITL=2 SIH branch), neither
battery_status nor battery_simulator is started, so /fmu/out/battery_status is
absent on bench USB power. This non-invasive test helper publishes healthy
BatteryStatus at 2 Hz for SIH bench verification without modifying gateway/ or
PX4 firmware/params.
"""
import argparse
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import BatteryStatus


class SihBatteryShim(Node):
    def __init__(self, remaining: float, rate_hz: float):
        super().__init__("sih_battery_shim")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub = self.create_publisher(BatteryStatus, "/fmu/out/battery_status", qos)
        self.remaining = remaining
        self.timer = self.create_timer(1.0 / rate_hz, self.on_timer)
        self.get_logger().info(
            f"sih_battery_shim active: /fmu/out/battery_status remaining={remaining:.2f} @ {rate_hz:.1f} Hz"
        )

    def on_timer(self):
        msg = BatteryStatus()
        msg.timestamp = int(self.get_clock().now().nanoseconds // 1000)
        msg.connected = True
        msg.voltage_v = 16.0
        msg.voltage_filtered_v = 16.0
        msg.remaining = float(self.remaining)
        msg.cell_count = 4
        msg.id = 1
        self.pub.publish(msg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--remaining", type=float, default=0.95)
    ap.add_argument("--hz", type=float, default=2.0)
    args = ap.parse_args()
    rclpy.init()
    node = SihBatteryShim(args.remaining, args.hz)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
