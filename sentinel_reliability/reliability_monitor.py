#!/usr/bin/env python3
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
"""
reliability_monitor.py
Computes LiDAR reliability score R in [0,1]
Published to /reliability/lidar (std_msgs/Float32)

Metrics:
  1. Timeout detection   → no scan = R=0
  2. Beam validity ratio → valid_beams / total_beams
  3. Range variance      → high variance = low R
"""
import rclpy
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class ReliabilityMonitor(Node):
    def __init__(self):
        super().__init__('reliability_monitor')

        self.declare_parameter('timeout_sec', 1.0)
        self.declare_parameter('publish_rate', 10.0)

        self._timeout     = self.get_parameter('timeout_sec').value
        self._last_scan_time = None
        self._last_score  = 0.0

        self._pub = self.create_publisher(Float32, '/reliability/lidar', 10)
        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self._sub = self.create_subscription(
            LaserScan, '/scan', self._scan_callback, scan_qos)
        rate = self.get_parameter('publish_rate').value
        self._timer = self.create_timer(1.0 / rate, self._publish_score)

        self.get_logger().info(
            "Reliability monitor started → /reliability/lidar")

    def _scan_callback(self, msg: LaserScan):
        self._last_scan_time = self.get_clock().now()
        ranges = np.array(msg.ranges)

        # Metric 1 — beam validity ratio
        valid = (np.isfinite(ranges) &
                 (ranges > msg.range_min) &
                 (ranges < msg.range_max))
        validity_ratio = float(np.sum(valid)) / max(len(ranges), 1)

        # Metric 2 — range variance (high variance = noisy = low score)
        if np.sum(valid) > 10:
            variance = float(np.var(ranges[valid]))
            variance_score = max(0.0, 1.0 - variance / 2.0)
        else:
            variance_score = 0.0

        # Combined weighted score
        self._last_score = (0.6 * validity_ratio + 0.4 * variance_score)

    def _publish_score(self):
        if self._last_scan_time is None:
            score = 0.0
        else:
            dt = (self.get_clock().now() -
                  self._last_scan_time).nanoseconds * 1e-9
            if dt > self._timeout:
                score = 0.0
                self.get_logger().warn(
                    f"LiDAR timeout {dt:.1f}s → R=0.0")
            else:
                score = self._last_score

        msg = Float32()
        msg.data = float(score)
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ReliabilityMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
