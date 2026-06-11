#!/usr/bin/env python3
"""
reliability_adapter.py
======================
Combines geometric + cross-modal reliability scores
and adapts LiDAR input to SLAM based on combined score.

Subscribes:
  /reliability/lidar        (Float32) - geometric score
  /reliability/cross_modal  (Float32) - cross-modal score
  /scan                     (LaserScan) - raw LiDAR

Publishes:
  /reliability/combined     (Float32) - final R score
  /scan_adapted             (LaserScan) - filtered scan for SLAM

Adaptation logic:
  R > 0.6:   pass scan unchanged     (SLAM trusts LiDAR fully)
  R > 0.3:   inflate range noise     (SLAM trusts LiDAR less)
  R < 0.3:   publish empty scan      (SLAM ignores LiDAR)

Hysteresis prevents rapid toggling:
  Switch TO degraded: R < 0.3 for 5 consecutive frames
  Switch BACK to normal: R > 0.6 for 10 consecutive frames

ROS2: Humble | Python | No GPU
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class ReliabilityAdapter(Node):

    def __init__(self):
        super().__init__('reliability_adapter')

        # ── Parameters ────────────────────────────────────────────
        self.declare_parameter('weight_geometric',   0.5)
        self.declare_parameter('weight_cross_modal', 0.5)
        self.declare_parameter('threshold_reject',   0.55)  # below → empty scan
        self.declare_parameter('threshold_normal',   0.90)  # above → full trust
        self.declare_parameter('hysteresis_reject',  5)    # frames before reject
        self.declare_parameter('hysteresis_recover', 10)   # frames before recover
        self.declare_parameter('noise_inflation',    2.0)  # covariance multiplier

        self._w_geo   = self.get_parameter('weight_geometric').value
        self._w_cross = self.get_parameter('weight_cross_modal').value
        self._t_rej   = self.get_parameter('threshold_reject').value
        self._t_norm  = self.get_parameter('threshold_normal').value
        self._h_rej   = self.get_parameter('hysteresis_reject').value
        self._h_rec   = self.get_parameter('hysteresis_recover').value

        # ── State ─────────────────────────────────────────────────
        self._r_geo   = None   # latest geometric score
        self._r_cross = None   # latest cross-modal score
        self._r_combined = 0.0

        # Hysteresis counters
        self._reject_count  = 0
        self._recover_count = 0
        self._scan_rejected = False  # current state

        # ── Publishers ────────────────────────────────────────────
        self._combined_pub = self.create_publisher(
            Float32, '/reliability/combined', 10)

        self._scan_pub = self.create_publisher(
            LaserScan, '/scan_adapted', 10)

        # ── Subscribers ───────────────────────────────────────────
        self._geo_sub = self.create_subscription(
            Float32, '/reliability/lidar',
            self._geo_callback, 10)

        self._cross_sub = self.create_subscription(
            Float32, '/reliability/cross_modal',
            self._cross_callback, 10)

        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self._scan_sub = self.create_subscription(
            LaserScan, '/scan',
            self._scan_callback, scan_qos)

        self.get_logger().info(
            f"Reliability adapter started\n"
            f"  Weights:    geo={self._w_geo} cross={self._w_cross}\n"
            f"  Thresholds: reject={self._t_rej} normal={self._t_norm}\n"
            f"  Hysteresis: reject={self._h_rej} recover={self._h_rec}\n"
            f"  Output:     /scan_adapted + /reliability/combined"
        )

    # ── Score Callbacks ───────────────────────────────────────────

    def _geo_callback(self, msg: Float32):
        self._r_geo = float(msg.data)

    def _cross_callback(self, msg: Float32):
        self._r_cross = float(msg.data)

    # ── Main Scan Callback ────────────────────────────────────────

    def _scan_callback(self, msg: LaserScan):
        # Compute combined score
        if self._r_geo is None and self._r_cross is None:
            # No scores yet — pass scan through unchanged
            self._scan_pub.publish(msg)
            return

        if self._r_geo is None:
            combined = self._r_cross
        elif self._r_cross is None:
            combined = self._r_geo
        else:
            combined = (self._w_geo   * self._r_geo +
                        self._w_cross * self._r_cross)

        self._r_combined = float(np.clip(combined, 0.0, 1.0))

        # Publish combined score
        score_msg = Float32()
        score_msg.data = self._r_combined
        self._combined_pub.publish(score_msg)

        # ── Hysteresis State Machine ──────────────────────────────
        if not self._scan_rejected:
            # Currently normal — check if should reject
            if self._r_combined < self._t_rej:
                self._reject_count += 1
                self._recover_count = 0
                if self._reject_count >= self._h_rej:
                    self._scan_rejected = True
                    self._reject_count  = 0
                    self.get_logger().warn(
                        f"⚠️  SCAN REJECTED — R={self._r_combined:.2f} "
                        f"< {self._t_rej} for {self._h_rej} frames. "
                        f"SLAM falling back to odometry."
                    )
            else:
                self._reject_count = 0
        else:
            # Currently rejected — check if should recover
            if self._r_combined > self._t_norm:
                self._recover_count += 1
                self._reject_count   = 0
                if self._recover_count >= self._h_rec:
                    self._scan_rejected  = False
                    self._recover_count  = 0
                    self.get_logger().info(
                        f"✅ SCAN RESTORED — R={self._r_combined:.2f} "
                        f"> {self._t_norm} for {self._h_rec} frames. "
                        f"SLAM resuming LiDAR updates."
                    )
            else:
                self._recover_count = 0

        # ── Adapt Scan Based On State ─────────────────────────────
        if self._scan_rejected:
            # Publish empty scan — SLAM ignores LiDAR
            empty = LaserScan()
            empty.header          = msg.header
            empty.angle_min       = msg.angle_min
            empty.angle_max       = msg.angle_max
            empty.angle_increment = msg.angle_increment
            empty.time_increment  = msg.time_increment
            empty.scan_time       = msg.scan_time
            empty.range_min       = msg.range_min
            empty.range_max       = msg.range_max
            empty.ranges          = [float('inf')] * len(msg.ranges)
            empty.intensities     = []
            self._scan_pub.publish(empty)

        elif self._r_combined < self._t_norm:
            # Degraded but not rejected — add noise to ranges
            # Signals SLAM to trust scan less
            ranges = list(msg.ranges)
            noise_scale = 1.0 - self._r_combined  # more noise when lower R
            noisy = LaserScan()
            noisy.header          = msg.header
            noisy.angle_min       = msg.angle_min
            noisy.angle_max       = msg.angle_max
            noisy.angle_increment = msg.angle_increment
            noisy.time_increment  = msg.time_increment
            noisy.scan_time       = msg.scan_time
            noisy.range_min       = msg.range_min
            noisy.range_max       = msg.range_max
            noise = np.random.normal(0, noise_scale * 0.05, len(ranges))
            noisy.ranges = [
                float(r + noise[i]) if r != float('inf') else float('inf')
                for i, r in enumerate(ranges)
            ]
            noisy.intensities = []
            self._scan_pub.publish(noisy)

        else:
            # Healthy — pass scan unchanged
            self._scan_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ReliabilityAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
