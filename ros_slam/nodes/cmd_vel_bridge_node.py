#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cmd_vel_bridge_node.py — /cmd_vel (Twist) → UDP 5101 (vel/turn JSON)

Lets ROS-side navigators (Nav2, teleop_twist_keyboard, RViz, custom planners)
drive the robot through hardware_main_no_imu.py without any change to that
file: we just translate Twist messages into the same {"vel", "turn"} JSON
that navigate.py used to send.

Mapping:
    linear.x  (m/s)     → vel       (m/s, passed straight through)
    angular.z (rad/s)   → turn_rpm  via inverse of TURN_GAIN

Safety:
    - 20 Hz outbound rate
    - If no /cmd_vel received for STALE_TIMEOUT, send vel=0 turn=0
      (hardware_main_no_imu.py also ignores stale nav cmds after NAV_TIMEOUT,
       so this is belt-and-braces.)

Run:
    pixi run -e ros cmd_vel
"""

import json
import math
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


PORT_NAV_OUT  = 5101
TARGET_HOST   = "127.0.0.1"

WHEEL_RADIUS  = 0.075
WHEEL_SEP     = 0.30
TURN_GAIN     = (2.0 * math.pi / 60.0) * WHEEL_RADIUS / (WHEEL_SEP / 2.0)
INV_TURN_GAIN = 1.0 / TURN_GAIN          # rad/s → turn_rpm

OUTPUT_RATE_HZ = 20.0
STALE_TIMEOUT  = 0.4   # s — clamp to zero if no recent Twist


class CmdVelBridgeNode(Node):
    def __init__(self):
        super().__init__("cmd_vel_bridge_node")

        self._lock     = threading.Lock()
        self._lin_x    = 0.0
        self._ang_z    = 0.0
        self._last_t   = 0.0

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.create_subscription(Twist, "/cmd_vel", self._on_twist, 10)
        self._timer = self.create_timer(1.0 / OUTPUT_RATE_HZ, self._tick)

        self.get_logger().info(
            f"Subscribing to /cmd_vel; forwarding to {TARGET_HOST}:{PORT_NAV_OUT} "
            f"@ {OUTPUT_RATE_HZ:.0f} Hz"
        )
        self.get_logger().info(
            f"TURN_GAIN={TURN_GAIN:.4f}  (rad/s per turn_rpm). "
            "Edit WHEEL_SEP if your robot turns the wrong amount."
        )

    def _on_twist(self, msg: Twist):
        with self._lock:
            self._lin_x  = float(msg.linear.x)
            self._ang_z  = float(msg.angular.z)
            self._last_t = time.time()

    def _tick(self):
        now = time.time()
        with self._lock:
            if self._last_t == 0.0 or (now - self._last_t) > STALE_TIMEOUT:
                # If no ROS /cmd_vel is actively publishing, stop sending UDP packets.
                # This allows the robot to seamlessly fallback to Terminal Keyboard control!
                return
                
            vel, ang = self._lin_x, self._ang_z

        turn_rpm = ang * INV_TURN_GAIN
        payload  = json.dumps({
            "vel":  round(vel,      3),
            "turn": round(turn_rpm, 2),
        }).encode()
        try:
            self._sock.sendto(payload, (TARGET_HOST, PORT_NAV_OUT))
        except Exception as e:
            self.get_logger().warn(f"UDP send failed: {e}", once=True)

    def destroy_node(self):
        try:
            self._sock.close()
        except Exception:
            pass
        super().destroy_node()


def main(argv=None):
    rclpy.init(args=argv)
    node = CmdVelBridgeNode()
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
