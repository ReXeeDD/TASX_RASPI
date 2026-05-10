#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ydlidar_node.py — YDLIDAR X2 → /scan bridge for ROS 2

Re-uses balancer.lidar_reader.LidarReader (your existing pure-pyserial driver)
and republishes the scans as sensor_msgs/LaserScan on /scan, which is what
slam_toolbox expects.

Frame: data is published in the `laser` frame.  The static transform
       base_link → laser is published by odom_bridge_node.py.

Run:
    pixi run -e ros lidar
    # or as part of the full stack:
    pixi run -e ros slam
"""

import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import LaserScan

# ── Make sure `balancer` package is importable ────────────────────────────────
# This file lives at:  TASX_APRIL_28/ros_slam/nodes/ydlidar_node.py
# We need:             TASX_APRIL_28  on sys.path so `from balancer...` resolves.
_HERE   = os.path.dirname(os.path.abspath(__file__))         # …/ros_slam/nodes
_ROOT   = os.path.dirname(os.path.dirname(_HERE))            # …/TASX_APRIL_28
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

from balancer.lidar_reader import LidarReader  # noqa: E402


# ── Tunables ──────────────────────────────────────────────────────────────────
LIDAR_PORT      = os.environ.get("TASX_LIDAR_PORT", "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.1:1.0-port0")
SCAN_RATE_HZ    = 8.0          # publish rate (YDLIDAR X2 spins ~7 Hz)
N_BINS          = 360          # 1° resolution → matches the X2's native bin width
RANGE_MIN       = 0.10         # m — drop returns closer than this
RANGE_MAX       = 8.0          # m — X2 effective range
FRAME_ID        = "laser"
TOPIC           = "/scan"

# YDLIDAR X2 spins clockwise when viewed from above, so its native angle
# increases in the −yaw (CW) direction. ROS LaserScan expects CCW-positive
# angles. If your map ends up mirrored, flip this sign.
ANGLE_FLIP_SIGN = -1.0


class YdlidarNode(Node):
    def __init__(self):
        super().__init__("ydlidar_node")

        # Best-effort QoS keeps slam_toolbox happy even when scans drop.
        qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self._pub = self.create_publisher(LaserScan, TOPIC, qos)

        self.get_logger().info(f"Opening YDLIDAR X2 on {LIDAR_PORT}…")
        self._lidar = LidarReader(LIDAR_PORT)
        if not self._lidar.start():
            self.get_logger().error(
                f"Failed to open {LIDAR_PORT}. "
                "Set TASX_LIDAR_PORT env var to override."
            )
            raise SystemExit(2)

        # Pre-compute static fields of the LaserScan message.
        self._angle_min       = -math.pi
        self._angle_max       =  math.pi
        self._angle_increment = (self._angle_max - self._angle_min) / N_BINS
        self._range_min       = RANGE_MIN
        self._range_max       = RANGE_MAX
        self._scan_time       = 1.0 / SCAN_RATE_HZ

        self._timer = self.create_timer(1.0 / SCAN_RATE_HZ, self._tick)
        self.get_logger().info(
            f"Publishing {N_BINS}-bin LaserScan on {TOPIC} at {SCAN_RATE_HZ:.1f} Hz"
        )

    def _tick(self):
        angles, dists = self._lidar.get_scan()
        if len(angles) < 30:
            # Not enough points yet — let the lidar keep spinning.
            return

        # Apply ROS sign convention and wrap to [-π, π].
        a = (ANGLE_FLIP_SIGN * angles).astype(np.float32)
        a = (a + math.pi) % (2.0 * math.pi) - math.pi

        # Bin: pick min-distance per angular bucket. inf for empty bins.
        bin_idx = np.floor((a - self._angle_min) / self._angle_increment).astype(np.int32)
        bin_idx = np.clip(bin_idx, 0, N_BINS - 1)

        ranges = np.full(N_BINS, float("inf"), dtype=np.float32)
        valid  = (dists >= RANGE_MIN) & (dists <= RANGE_MAX)
        for i, d in zip(bin_idx[valid], dists[valid]):
            if d < ranges[i]:
                ranges[i] = d

        msg = LaserScan()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = FRAME_ID
        msg.angle_min       = self._angle_min
        msg.angle_max       = self._angle_max
        msg.angle_increment = self._angle_increment
        msg.time_increment  = 0.0
        msg.scan_time       = self._scan_time
        msg.range_min       = self._range_min
        msg.range_max       = self._range_max
        msg.ranges          = ranges.tolist()
        msg.intensities     = []
        self._pub.publish(msg)

    def destroy_node(self):
        try:
            self._lidar.stop()
        except Exception:
            pass
        super().destroy_node()


def main(argv=None):
    rclpy.init(args=argv)
    node = YdlidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
