#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
drive.py — Non-Balancing WASD Robot Driver
===========================================
Runs the TASX robot in a simple differential-drive (non-balancing) mode.
Legs are locked at a fixed stable height.  Keyboard WASD for manual control.

Exposes two UDP ports so navigate.py can work alongside this script:
  PORT_POSE_OUT  5100  → broadcasts pose telemetry  (yaw, enc_pos, enc_vel)
  PORT_NAV_IN    5101  ← receives velocity override  (vel_m_s, turn_rpm)

If no nav command is received in NAV_TIMEOUT seconds, keyboard velocity is used.

Usage:
  python -m balancer.drive          # normal use on Pi
  python -m balancer.drive --height 0.35   # custom leg lock height
"""

import argparse
import json
import socket
import sys
import termios
import threading
import time
import tty
import logging

import numpy as np
import serial

from .servo_control import FeetechDriver
from .lidar_reader  import LidarReader
from balancer.utils.kinematics import inverse_kinematics_2d

# ─── hardware ports ───────────────────────────────────────────────────────────
ESP_PORT   = "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.3:1.0-port0"
SERVO_PORT = "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.2:1.0-port0"
LIDAR_PORT = "/dev/ttyUSB0"

ESP_BAUD   = 921600
SERVO_BAUD = 1000000

# ─── nav IPC ──────────────────────────────────────────────────────────────────
PORT_POSE_OUT = 5100    # UDP: drive.py → navigate.py
PORT_NAV_IN   = 5101    # UDP: navigate.py → drive.py

NAV_TIMEOUT   = 0.5     # seconds: use keyboard if no nav cmd for this long

# ─── drive config ─────────────────────────────────────────────────────────────
DT             = 0.02
LOCK_HEIGHT    = 0.38   # m — leg height in non-balancing mode

# Obstacle avoidance (forward only)
SLOW_DIST = 0.80
STOP_DIST = 0.25

# ─── shared state ─────────────────────────────────────────────────────────────
state = {
    "running":      True,
    "kb_vel":       0.0,     # keyboard-commanded velocity m/s
    "kb_turn":      0.0,     # keyboard-commanded turn RPM
    "nav_vel":      0.0,     # nav-override velocity
    "nav_turn":     0.0,     # nav-override turn RPM
    "nav_last_t":   0.0,     # time of last nav command
    "yaw":          0.0,
    "enc_pos":      0.0,
    "enc_vel":      0.0,
    "lidar_closest": 99.0,
}

logging.basicConfig(level=logging.INFO)


# ─────────────────────────────────────────────────────────────────────────────
# Hardware Interface (IMU + wheels only, no MPC)
# ─────────────────────────────────────────────────────────────────────────────

class DriveHardware:
    COUNTS_PER_REV    = 560.0
    WHEEL_RADIUS      = 0.075
    WHEEL_CIRC        = 2 * np.pi * 0.075

    def __init__(self, lock_height: float):
        self.esp       = None
        self.v_current = 0.0
        self.lock_height = lock_height
        self.home_pos  = {1: 2175, 2: 2175, 3: 2007, 4: 2007}
        self.last_sent = {1: None, 2: None, 3: None, 4: None}

        # ESP32
        try:
            self.esp = serial.Serial(ESP_PORT, ESP_BAUD, timeout=0.05)
            time.sleep(0.5)
            self.esp.reset_input_buffer()
            time.sleep(2.5)
            drain = time.time() + 1.0
            while time.time() < drain:
                if self.esp.in_waiting:
                    line = self.esp.readline().decode("ascii", errors="ignore").strip()
                    if line: print(f"  ESP32: {line}")
                else:
                    time.sleep(0.01)
            self.esp.reset_input_buffer()
            print("✅ ESP32 connected")
        except Exception as e:
            print(f"❌ ESP32 missing: {e}")

        # Servos — lock legs immediately
        self.servos = FeetechDriver(SERVO_PORT, SERVO_BAUD)
        if self.servos.ser:
            time.sleep(0.5)
            self._lock_legs()

        # LiDAR
        self.lidar = LidarReader(LIDAR_PORT)
        self.lidar.start()

    def _lock_legs(self):
        """Compute IK at lock_height, command servos, enable torque."""
        print(f"⚡ Locking legs at {self.lock_height:.2f} m…")
        q_hip, q_knee = inverse_kinematics_2d(
            height=self.lock_height, l1=0.25, l2=0.27, reverse_crouch=True
        )
        T = 651.898
        targets = {
            1: self.home_pos[1] + int(q_hip * T),
            2: self.home_pos[2] + int(q_hip * T),
            3: self.home_pos[3] + int(q_knee * T),
            4: self.home_pos[4] + int(q_knee * T),
        }
        for _ in range(10):
            for sid, pos in targets.items():
                self.servos.set_torque(sid, True)
                self.servos.set_position(sid, pos)
                self.last_sent[sid] = pos
            time.sleep(0.02)
        print("✅ Legs locked")

    def read_imu_loop(self):
        """Reads IMU + encoder data from ESP32; updates state dict."""
        buf = ""
        while state["running"]:
            try:
                if self.esp and self.esp.in_waiting:
                    chunk = self.esp.read(self.esp.in_waiting).decode("ascii", errors="ignore")
                    buf  += chunk
                    while "\n" in buf:
                        line, buf = buf.split("\n", 1)
                        line = line.strip()
                        if line.startswith("I,"):
                            p = line.split(",")
                            if len(p) == 4:
                                state["yaw"] = float(p[3])
                        elif line.startswith("O,"):
                            p = line.split(",")
                            if len(p) == 5:
                                cL, cR = int(p[1]), int(p[2])
                                rL, rR = float(p[3]), float(p[4])
                                dL = (cL / self.COUNTS_PER_REV) * self.WHEEL_CIRC
                                dR = (cR / self.COUNTS_PER_REV) * self.WHEEL_CIRC
                                state["enc_pos"] = (dL - dR) / 2.0
                                vL = (rL / 60.0) * self.WHEEL_CIRC
                                vR = (rR / 60.0) * self.WHEEL_CIRC
                                state["enc_vel"] = (vL - vR) / 2.0
                    if len(buf) > 256:
                        buf = buf[-128:]
                else:
                    time.sleep(0.001)
            except Exception:
                time.sleep(0.005)

    def send_wheel_cmd(self, vel: float, turn_rpm: float = 0.0):
        self.v_current = vel
        if self.esp:
            base = (vel / self.WHEEL_RADIUS) * (60 / (2 * np.pi))
            cmd  = f"{base - turn_rpm:.1f},{-base - turn_rpm:.1f}\n"
            try:
                self.esp.write(cmd.encode())
            except Exception:
                pass

    def soft_stop(self):
        print("\n[SAFETY] Stopping wheels…")
        start = self.v_current
        for i in range(16):
            self.send_wheel_cmd(start * (1 - i / 15))
            time.sleep(0.02)

    def close(self):
        self.soft_stop()
        self.lidar.stop()
        if self.esp:
            self.esp.flush(); self.esp.close()
        if self.servos.ser:
            self.servos.ser.close()
        print("[CLEANUP] Hardware closed.")


# ─────────────────────────────────────────────────────────────────────────────
# UDP threads
# ─────────────────────────────────────────────────────────────────────────────

def pose_broadcast_loop():
    """Broadcasts robot pose at DT rate → navigate.py (port 5100)."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    while state["running"]:
        msg = json.dumps({
            "yaw":     state["yaw"],
            "enc_pos": state["enc_pos"],
            "enc_vel": state["enc_vel"],
            "ts":      time.time(),
        }).encode()
        try:
            sock.sendto(msg, ("127.0.0.1", PORT_POSE_OUT))
        except Exception:
            pass
        time.sleep(DT)
    sock.close()


def nav_listen_loop():
    """Receives velocity override commands from navigate.py (port 5101)."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", PORT_NAV_IN))
    sock.settimeout(0.5)
    while state["running"]:
        try:
            data, _ = sock.recvfrom(256)
            msg = json.loads(data.decode())
            state["nav_vel"]    = float(msg.get("vel",  0.0))
            state["nav_turn"]   = float(msg.get("turn", 0.0))
            state["nav_last_t"] = time.time()
        except socket.timeout:
            pass
        except Exception:
            pass
    sock.close()


# ─────────────────────────────────────────────────────────────────────────────
# Drive loop
# ─────────────────────────────────────────────────────────────────────────────

def drive_loop(hw: DriveHardware):
    """Main wheel command loop — runs at DT rate."""
    counter = 0
    while state["running"]:
        t0 = time.time()

        # Decide who is in control: nav or keyboard
        nav_age   = time.time() - state["nav_last_t"]
        nav_active = nav_age < NAV_TIMEOUT and state["nav_last_t"] > 0

        if nav_active:
            vel  = state["nav_vel"]
            turn = state["nav_turn"]
            src  = "NAV"
        else:
            vel  = state["kb_vel"]
            turn = state["kb_turn"]
            src  = "KBD"

        # Obstacle avoidance (forward only)
        dist = hw.lidar.closest_in_arc(60.0)
        state["lidar_closest"] = dist
        if vel > 0:
            if dist < STOP_DIST:
                vel = 0.0
            elif dist < SLOW_DIST:
                vel *= (dist - STOP_DIST) / (SLOW_DIST - STOP_DIST)

        hw.send_wheel_cmd(vel, turn)

        if counter % 25 == 0:
            obs = f"{dist:.2f}m" if dist < 90 else "clear"
            print(f"[{src}] vel={vel:+.2f} m/s | turn={turn:+.1f} RPM | "
                  f"enc={state['enc_vel']:+.2f} m/s | "
                  f"yaw={state['yaw']:.2f} rad | OBS={obs}")

        counter += 1
        elapsed = time.time() - t0
        if elapsed < DT:
            time.sleep(DT - elapsed)


# ─────────────────────────────────────────────────────────────────────────────
# Terminal keyboard
# ─────────────────────────────────────────────────────────────────────────────

def getch():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        return sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def keyboard_loop():
    print("""
    ─────────────────────────────────────────
    TASX DRIVE  (non-balancing mode)
    ─────────────────────────────────────────
    W / S  :  forward / backward  (±0.1 m/s)
    A / D  :  turn left / right   (±1 RPM)
    X      :  stop
    Q      :  quit
    ─────────────────────────────────────────
    navigate.py can be run in a second terminal to
    take over control via SLAM navigation.
    ─────────────────────────────────────────
    """)
    while state["running"]:
        try:
            c = getch().lower()
            if c in ("q", "\x03"):
                state["running"] = False
            elif c == "w":
                state["kb_vel"]  = min( 2.0, state["kb_vel"]  + 0.1)
            elif c == "s":
                state["kb_vel"]  = max(-2.0, state["kb_vel"]  - 0.1)
            elif c == "a":
                state["kb_turn"] = min( 30.0, state["kb_turn"] + 1.0)
            elif c == "d":
                state["kb_turn"] = max(-30.0, state["kb_turn"] - 1.0)
            elif c == "x":
                state["kb_vel"] = 0.0; state["kb_turn"] = 0.0
        except Exception as e:
            print(f"Input error: {e}")
            state["running"] = False


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--height", type=float, default=LOCK_HEIGHT,
                        help="Leg lock height in metres (default 0.38)")
    args = parser.parse_args()

    hw = DriveHardware(lock_height=args.height)

    threads = [
        threading.Thread(target=hw.read_imu_loop,    daemon=True),
        threading.Thread(target=pose_broadcast_loop,  daemon=True),
        threading.Thread(target=nav_listen_loop,      daemon=True),
        threading.Thread(target=drive_loop, args=(hw,), daemon=True),
    ]
    for t in threads:
        t.start()

    try:
        keyboard_loop()
    finally:
        state["running"] = False
        hw.close()
        print("TASX Drive stopped.")


if __name__ == "__main__":
    main()
