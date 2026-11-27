#!/usr/bin/env python3
# mission_pub.py  用法: python3 mission_pub.py normal | stale | nan | fence | jump [--once]
import sys
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped


class MissionPub(Node):
    def __init__(self, mode: str, once: bool = False):
        super().__init__('mission_pub')
        self.mode = mode
        self.once = once
        self.pub = self.create_publisher(PoseStamped, '/gateway/cmd', 10)
        self.count = 0
        self.create_timer(0.1, self.tick)  # 10 Hz

    def tick(self):
        m = PoseStamped()
        m.header.frame_id = 'ned'
        t = self.get_clock().now()
        if self.mode == 'stale':
            t = t - Duration(seconds=2.0)  # 故意给旧时间戳 (触发 R4)
        m.header.stamp = t.to_msg()

        if self.mode == 'nan':
            m.pose.position.x = 3.0
            m.pose.position.y = 0.0
            m.pose.position.z = float('nan')  # 触发 R1
        elif self.mode == 'fence':
            m.pose.position.x = 50.0          # 超过 10m 围栏 (触发 R2)
            m.pose.position.y = 0.0
            m.pose.position.z = -2.5
        elif self.mode == 'jump':
            m.pose.position.x = 8.0           # 超过 5m 跳变 (触发 R3)
            m.pose.position.y = 8.0
            m.pose.position.z = -2.5
        else:
            m.pose.position.x = 1.5
            m.pose.position.y = 0.0
            m.pose.position.z = -2.3

        m.pose.orientation.w = 1.0
        self.pub.publish(m)
        self.count += 1
        if self.once and self.count >= 2:
            raise SystemExit(0)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'normal'
    once = '--once' in sys.argv[2:]
    rclpy.init()
    node = MissionPub(mode, once=once)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
