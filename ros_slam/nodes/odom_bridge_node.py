#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
odom_bridge_node.py — Dead-reckoning odometry from hardware_main_no_imu.py

Listens for {"vel": float, "turn": float, "dt": float} JSON messages on
UDP 5100 (broadcast by hardware_main_no_imu.py: see its pose_broadcast_loop).
Integrates the commanded velocity into a 2D pose, then publishes:

    /odom              nav_msgs/Odometry
    TF: odom → base_link
    TF: base_link → laser   (static, identity by default)

slam_toolbox subscribes to both /scan and the TF tree to build the map and
publish the missing TF: map → odom.

Integration math matches balancer/navigate.py exactly so existing tuning
carries over:

    omega       = turn_rpm * (2π/60) * WHEEL_RADIUS / (WHEEL_SEP / 2)
    delta_theta = omega * dt
    delta_x     = vel * cos(theta) * dt
    delta_y     = vel * sin(theta) * dt

Run:
    pixi run -e ros odom
"""

import json
import math
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


# ── Constants (must match hardware_main_no_imu.py / navigate.py) ─────────────
PORT_POSE_IN = 5100
WHEEL_RADIUS = 0.075      # m
WHEEL_SEP    = 0.30       # m  ← TUNE to match your robot
TURN_GAIN    = (2.0 * math.pi / 60.0) * WHEEL_RADIUS / (WHEEL_SEP / 2.0)

# Frames
ODOM_FRAME    = "odom"
BASE_FRAME    = "base_link"
LASER_FRAME   = "laser"

# Lidar mount offset (edit if your lidar isn't at the robot centre).
# x forward, y left, z up — metres.
LIDAR_OFFSET_XYZ = (0.0, 0.0, 0.20)

PUBLISH_RATE_HZ = 30.0     # /odom + TF publish rate
STALE_TIMEOUT   = 0.5      # s  — if no UDP for this long, hold pose still


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """ROS quaternion for a pure-yaw rotation."""
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class OdomBridgeNode(Node):
    def __init__(self):
        super().__init__("odom_bridge_node")

        self._pub_odom = self.create_publisher(Odometry, "/odom", 20)
        self._tf       = TransformBroadcaster(self)
        self._static_tf = StaticTransformBroadcaster(self)

        # Pose state, integrated from UDP commands.
        self._pose_lock = threading.Lock()
        self._x = 0.0
        self._y = 0.0
        self._theta = 0.0
        self._cmd_vel  = 0.0
        self._cmd_turn = 0.0
        self._yaw_from_imu = None
        self._last_cmd_t = 0.0
        self._last_int_t = time.time()

        # Publish the static base_link → laser TF once.
        self._publish_static_lidar_tf()

        # Background UDP listener.
        self._running = True
        self._thread = threading.Thread(
            target=self._udp_loop, daemon=True, name="udp-pose-rx"
        )
        self._thread.start()

        # Periodic /odom + TF publisher.
        self._timer = self.create_timer(1.0 / PUBLISH_RATE_HZ, self._tick)

        self.get_logger().info(
            f"Listening on UDP {PORT_POSE_IN} for vel/turn from hardware_main_no_imu.py"
        )
        self.get_logger().info(
            f"Publishing /odom @ {PUBLISH_RATE_HZ:.0f} Hz, "
            f"TF {ODOM_FRAME}→{BASE_FRAME}→{LASER_FRAME}"
        )

    # ── Static base_link → laser ─────────────────────────────────────────────
    def _publish_static_lidar_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = BASE_FRAME
        t.child_frame_id  = LASER_FRAME
        t.transform.translation.x = float(LIDAR_OFFSET_XYZ[0])
        t.transform.translation.y = float(LIDAR_OFFSET_XYZ[1])
        t.transform.translation.z = float(LIDAR_OFFSET_XYZ[2])
        t.transform.rotation.w = 1.0
        self._static_tf.sendTransform(t)

    # ── UDP receive loop ─────────────────────────────────────────────────────
    def _udp_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("0.0.0.0", PORT_POSE_IN))
        sock.settimeout(0.5)
        while self._running:
            try:
                data, _ = sock.recvfrom(512)
                msg = json.loads(data.decode())
                with self._pose_lock:
                    self._cmd_vel    = float(msg.get("vel",  0.0))
                    self._cmd_turn   = float(msg.get("turn", 0.0))
                    if "yaw" in msg:
                        self._yaw_from_imu = float(msg["yaw"])
                    self._last_cmd_t = time.time()
            except socket.timeout:
                continue
            except Exception as e:
                self.get_logger().warn(f"Bad UDP packet: {e}", once=True)
        sock.close()

    # ── Periodic publish ─────────────────────────────────────────────────────
    def _tick(self):
        now = time.time()
        with self._pose_lock:
            dt = now - self._last_int_t
            self._last_int_t = now

            # If we haven't heard anything from the controller in a while,
            # don't keep dead-reckoning forever — clamp velocity to 0.
            if (now - self._last_cmd_t) > STALE_TIMEOUT:
                vel, turn = 0.0, 0.0
            else:
                vel, turn = self._cmd_vel, self._cmd_turn

            omega        = turn * TURN_GAIN
            if self._yaw_from_imu is not None:
                self._theta = self._yaw_from_imu
            else:
                self._theta += omega * dt
                self._theta  = (self._theta + math.pi) % (2.0 * math.pi) - math.pi
                
            self._x     += vel * math.cos(self._theta) * dt
            self._y     += vel * math.sin(self._theta) * dt

            x, y, theta = self._x, self._y, self._theta
            v_lin       = vel
            v_ang       = omega

        stamp = self.get_clock().now().to_msg()
        q     = yaw_to_quaternion(theta)

        # ── TF: odom → base_link ────────────────────────────────────────────
        tf = TransformStamped()
        tf.header.stamp    = stamp
        tf.header.frame_id = ODOM_FRAME
        tf.child_frame_id  = BASE_FRAME
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.translation.z = 0.0
        tf.transform.rotation = q
        self._tf.sendTransform(tf)

        # ── /odom ────────────────────────────────────────────────────────────
        odom = Odometry()
        odom.header.stamp    = stamp
        odom.header.frame_id = ODOM_FRAME
        odom.child_frame_id  = BASE_FRAME
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x  = v_lin
        odom.twist.twist.angular.z = v_ang
        # Loose covariances — we have no real localisation feedback.
        odom.pose.covariance[0]  = 0.05    # x
        odom.pose.covariance[7]  = 0.05    # y
        odom.pose.covariance[35] = 0.10    # yaw
        odom.twist.covariance[0]  = 0.05
        odom.twist.covariance[35] = 0.10
        self._pub_odom.publish(odom)

    def destroy_node(self):
        self._running = False
        super().destroy_node()


def main(argv=None):
    rclpy.init(args=argv)
    node = OdomBridgeNode()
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
