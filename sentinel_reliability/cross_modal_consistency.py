#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan, Image, CameraInfo
from std_msgs.msg import Float32


class CrossModalConsistency(Node):

    def __init__(self):
        super().__init__('cross_modal_consistency')

        self._threshold = 0.3
        self._depth_scale = 0.001
        self._timeout = 1.0
        self._min_beams = 3

        self._last_score = 0.0
        self._last_update = None
        self._fx = self._fy = self._cx = self._cy = None
        self._latest_depth = None

        self._pub = self.create_publisher(Float32, '/reliability/cross_modal', 10)

        # Camera info
        self.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self._info_cb, 10)

        # Depth — match publisher QoS exactly
        depth_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.create_subscription(Image, '/camera/camera/depth/image_rect_raw', self._depth_cb, depth_qos)

        # Scan — RELIABLE for RPLidar A2M12
        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.create_subscription(LaserScan, '/scan', self._scan_cb, scan_qos)

        # Publish timer
        self._timer = self.create_timer(0.1, self._publish)

        self.get_logger().info("Cross-modal node started (no-sync mode)")

    def _info_cb(self, msg):
        if self._fx is not None:
            return
        self._fx = msg.k[0]
        self._fy = msg.k[4]
        self._cx = msg.k[2]
        self._cy = msg.k[5]
        self._img_w = msg.width
        self._img_h = msg.height
        self.get_logger().info(f"Intrinsics: fx={self._fx:.1f} cx={self._cx:.1f}")

    def _depth_cb(self, msg):
        self._latest_depth = msg
        if not hasattr(self, '_depth_logged'):
            self.get_logger().info("Depth frames arriving")
            self._depth_logged = True
    def _scan_cb(self, scan_msg):
        if self._fx is None or self._latest_depth is None:
            return

        depth_msg = self._latest_depth
        depth_array = np.frombuffer(depth_msg.data, dtype=np.uint16).reshape(depth_msg.height, depth_msg.width)
        depth_m = depth_array.astype(np.float32) * self._depth_scale

        ranges = np.array(scan_msg.ranges, dtype=np.float32)
        angle_min = scan_msg.angle_min
        angle_inc = scan_msg.angle_increment

        agree = 0
        compare = 0

        for i in range(len(ranges)):
            r = ranges[i]
            if not np.isfinite(r) or r < scan_msg.range_min or r > scan_msg.range_max:
                continue

            angle = angle_min + i * angle_inc
            x_robot = r * math.cos(angle)
            y_robot = r * math.sin(angle)

            z_cam = x_robot
            x_cam = -y_robot

            if z_cam <= 0.1:
                continue

            u = int(self._fx * x_cam / z_cam + self._cx)
            v = int(self._cy)

            if u < 0 or u >= depth_msg.width or v < 0 or v >= depth_msg.height:
                continue

            window = 5
            u_min = max(0, u - window)
            u_max = min(depth_msg.width, u + window)
            v_min = max(0, v - window)
            v_max = min(depth_msg.height, v + window)
            patch = depth_m[v_min:v_max, u_min:u_max]
            valid_patch = patch[(patch > 0.0) & (patch < 10.0)]
            if len(valid_patch) == 0:
                continue
            r_cam = float(np.median(valid_patch))
            compare += 1
            if abs(r - r_cam) < self._threshold:
                agree += 1

        if compare < self._min_beams:
            score = 0.0
        else:
            score = float(agree) / float(compare)

        self._last_score = score
        self._last_update = self.get_clock().now()
        self.get_logger().info(f"R_cross={score:.3f} (agree={agree}/{compare})")

    def _publish(self):
        if self._last_update is None:
            score = 0.0
        else:
            dt = (self.get_clock().now() - self._last_update).nanoseconds * 1e-9
            if dt > self._timeout:
                score = 0.0
            else:
                score = self._last_score

        msg = Float32()
        msg.data = float(np.clip(score, 0.0, 1.0))
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CrossModalConsistency()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
if __name__ == '__main__':
    main()
