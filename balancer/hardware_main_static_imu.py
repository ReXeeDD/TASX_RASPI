#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import serial
import threading
import sys
import tty
import termios
import socket
import json
import numpy as np
import logging
import math

# --- PROJECT IMPORTS ---
from .servo_control import FeetechDriver
from balancer.utils.kinematics import inverse_kinematics_2d, calculate_pitch_offset

# --- CONFIGURATION & PORTS ---
ESP_PORT = "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.3:1.0-port0"
SERVO_PORT = "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.2:1.0-port0" 

ESP_BAUD = 921600   # Must match SERIAL_BAUD in TASX_ESP32_bridge.ino
SERVO_BAUD = 1000000
DT = 0.02  # 50Hz control loop

# --- NAV IPC (communicate with navigate.py and ROS) ---
PORT_POSE_OUT = 5100    # UDP: broadcast commanded vel & IMU yaw → ROS/navigate.py
PORT_NAV_IN   = 5101    # UDP: receive nav vel override ← ROS/navigate.py
NAV_TIMEOUT   = 0.5     # s: revert to keyboard if no nav command received
WHEEL_SEP     = 0.30   # m: wheel separation (tune for your robot)

# ==============================================================================
# 🎛️ ADJUSTABLE PARAMETERS (TUNE THESE)
# ==============================================================================
START_HEIGHT = 0.45      # Initial startup height (meters)
MIN_HEIGHT   = 0.25      # Maximum crouch depth (meters)
MAX_HEIGHT   = 0.52      # Maximum stand height (meters)
HEIGHT_STEP  = 0.01      # How much height changes per V/C keypress
SMOOTH_SPEED = 0.05      # Max speed for height transitions (meters/sec)
MANUAL_TILT_OFFSET_DEG = -10.0 # Fine-tune static torso pitch (degrees). Try -2.0 or +2.0 to level perfectly.

ACCEL_RATE   = 0.5       # Acceleration limit (m/s^2) - Lower this if it still falls when starting
VEL_STEP     = 0.05      # How much forward/backward speed changes per W/S keypress (m/s)
MAX_VEL      = 1.0       # Absolute maximum velocity limit (m/s)

TURN_STEP    = 3.0       # How much rotation changes per A/D keypress (RPM)
MAX_TURN     = 25.0      # Absolute maximum rotation limit (RPM)
# ==============================================================================

# --- SHARED STATE FOR TERMINAL & CONTROL THREAD ---
shared_state = {
    "target_vel": 0.0,
    "turn_rpm": 0.0,
    "target_height": START_HEIGHT,
    "running": True,
    # nav IPC override (written by nav_command_listen_loop)
    "nav_vel":        0.0,
    "nav_turn":       0.0,
    "nav_cmd_last_t": 0.0,
}

class HardwareInterface:
    def __init__(self):
        self.esp = None
        self.pos_current = 0.0
        self.v_current = 0.0
        
        # IMU & Encoder state
        self.pitch      = 0.0
        self.gyro_y     = 0.0
        self.yaw        = 0.0
        self.imu_active = False
        self.imu_last_update  = 0.0

        self.encoder_pos_m    = 0.0
        self.encoder_vel_mps  = 0.0
        self._enc_cnt_L       = 0
        self._enc_cnt_R       = 0
        self._enc_rpm_L       = 0.0
        self._enc_rpm_R       = 0.0
        
        # 52cm fully extended positions
        self.home_positions = {1: 2175, 2: 2175, 3: 2007, 4: 2007}
        

        try:
            self.esp = serial.Serial(ESP_PORT, ESP_BAUD, timeout=0.05)

            # ── Aggressively flush stale serial data ──────────────────
            print("🔄 Flushing stale serial buffer…")
            flush_end = time.time() + 1.5
            flushed = 0
            while time.time() < flush_end:
                waiting = self.esp.in_waiting
                if waiting:
                    self.esp.read(waiting)
                    flushed += waiting
                else:
                    time.sleep(0.01)
            self.esp.reset_input_buffer()
            if flushed:
                print(f"  Discarded {flushed} stale bytes")

            # ── Reset BNO086 IMU via ESP32 command ────────────────────
            print("🔄 Sending IMU reset command to ESP32…")
            self.esp.write(b"RST_IMU\n")
            self.esp.flush()
            imu_reset_ok = False
            reset_deadline = time.time() + 5.0
            while time.time() < reset_deadline:
                if self.esp.in_waiting:
                    line = self.esp.readline().decode("ascii", errors="ignore").strip()
                    if line.startswith("S,") or line.startswith("E,"):
                        print(f"  ESP32: {line}")
                    if "IMU_RESET_OK" in line or "BNO086_READY" in line:
                        imu_reset_ok = True
                        break
                    if "IMU_RESET_FAILED" in line:
                        print("  ⚠️  IMU reset failed — will try with existing data")
                        break
                else:
                    time.sleep(0.01)
            if not imu_reset_ok:
                print("  ⚠️  No IMU reset confirmation (ESP may need reflash)")

            # ── Final flush + show live data ──────────────────────────
            self.esp.reset_input_buffer()
            time.sleep(0.3)
            drain_end = time.time() + 0.5
            seen = 0
            while time.time() < drain_end:
                if self.esp.in_waiting:
                    line = self.esp.readline().decode("ascii", errors="ignore").strip()
                    if line.startswith(("S,", "E,", "I,")) and seen < 3:
                        print(f"  ESP32 live: {line}")
                        seen += 1
                else:
                    time.sleep(0.01)
            self.esp.reset_input_buffer()
            print("✅ ESP32 Connected")
        except Exception as e: print(f"❌ ESP32 Missing: {e}")
            
        self.servos = FeetechDriver(SERVO_PORT, SERVO_BAUD)

        if self.servos.ser:
            time.sleep(0.5) 
            self.smooth_home()

    # ── encoder conversion constants ──────────────────────────────────────────
    COUNTS_PER_REV    = 560.0
    WHEEL_RADIUS      = 0.075
    WHEEL_CIRCUMFERENCE = 2 * np.pi * 0.075

    def read_imu_loop(self):
        """
        Reads I,pitch,gyroY,yaw  and  O,cntL,cntR,rpmL,rpmR  lines from ESP32.
        """
        buf = ""
        while shared_state["running"]:
            try:
                if self.esp and self.esp.in_waiting:
                    chunk = self.esp.read(self.esp.in_waiting).decode("ascii", errors="ignore")
                    buf  += chunk
                    while "\n" in buf:
                        line, buf = buf.split("\n", 1)
                        line = line.strip()
                        if line.startswith("I,"):
                            parts = line.split(",")
                            if len(parts) == 4:
                                self.pitch      = float(parts[1])
                                self.gyro_y     = float(parts[2])
                                self.yaw        = float(parts[3])
                                self.imu_last_update = time.time()
                                if not self.imu_active:
                                    self.imu_active = True
                                    print("✅ IMU data streaming from BNO086")
                        elif line.startswith("O,"):
                            parts = line.split(",")
                            if len(parts) == 5:
                                cntL = int(parts[1]);  cntR = int(parts[2])
                                rpmL = float(parts[3]); rpmR = float(parts[4])
                                self._enc_cnt_L = cntL;  self._enc_cnt_R = cntR
                                self._enc_rpm_L = rpmL;  self._enc_rpm_R = rpmR
                                dist_L = (cntL / self.COUNTS_PER_REV) * self.WHEEL_CIRCUMFERENCE
                                dist_R = (cntR / self.COUNTS_PER_REV) * self.WHEEL_CIRCUMFERENCE
                                self.encoder_pos_m   = (dist_L - dist_R) / 2.0
                                vel_L = (rpmL / 60.0) * self.WHEEL_CIRCUMFERENCE
                                vel_R = (rpmR / 60.0) * self.WHEEL_CIRCUMFERENCE
                                self.encoder_vel_mps = (vel_L - vel_R) / 2.0
                        elif line.startswith("E,"):
                            print(f"⚠️  ESP32 Error: {line[2:]}")
                        elif line.startswith("S,"):
                            print(f"ℹ️  ESP32: {line[2:]}")
                    if len(buf) > 256:
                        buf = buf[-128:]
                else:
                    time.sleep(0.0005)
            except ValueError:
                pass
            except Exception as e:
                if shared_state["running"]:
                    logging.debug(f"IMU read error: {e}")
                time.sleep(0.005)


    HOMING_DURATION_S = 3.0        # seconds to ramp from current → home
    HOMING_STEP_DT    = 0.02       # control tick for the ramp

    def smooth_home(self):
        """Read current servo positions and slowly interpolate to START_HEIGHT."""
        print(f"🏠 Reading current servo positions…")

        # --- enable torque first so servos hold while we read ---
        for s_id in self.home_positions.keys():
            self.servos.set_torque(s_id, True)
            time.sleep(0.005)

        # --- compute the desired home tick positions ---
        self.update_leg_height(START_HEIGHT)
        # update_leg_height sets positions directly; read them back as goals
        q_hip, q_knee = inverse_kinematics_2d(
            height=START_HEIGHT, l1=0.25, l2=0.27, reverse_crouch=True
        )
        pitch_offset = calculate_pitch_offset(START_HEIGHT, 0.25, 0.27)
        initial_pitch_offset = calculate_pitch_offset(0.52, 0.25, 0.27)
        rel_offset = pitch_offset - initial_pitch_offset
        q_hip -= (rel_offset + math.radians(MANUAL_TILT_OFFSET_DEG))

        TICKS_PER_RAD = 651.898
        hip_ticks  = int(q_hip  * TICKS_PER_RAD)
        knee_ticks = int(q_knee * TICKS_PER_RAD)
        goal_positions = {
            1: self.home_positions[1] + hip_ticks,
            2: self.home_positions[2] + hip_ticks,
            3: self.home_positions[3] + knee_ticks,
            4: self.home_positions[4] + knee_ticks,
        }

        # --- read where the servos actually are right now ---
        current_positions = {}
        for s_id in self.home_positions.keys():
            status = self.servos.read_status(s_id)
            if status and "pos" in status:
                current_positions[s_id] = status["pos"]
                print(f"  Servo {s_id}: current={status['pos']}  → goal={goal_positions[s_id]}")
            else:
                current_positions[s_id] = goal_positions[s_id]
                print(f"  Servo {s_id}: read FAILED → assuming at goal {goal_positions[s_id]}")
            time.sleep(0.01)

        # --- linear ramp from current to goal ---
        steps = max(int(self.HOMING_DURATION_S / self.HOMING_STEP_DT), 1)
        print(f"🐢 Slowly homing over {self.HOMING_DURATION_S:.1f}s  ({steps} steps)…")
        for i in range(1, steps + 1):
            alpha = i / steps
            for s_id in self.home_positions.keys():
                pos = int(current_positions[s_id]
                          + alpha * (goal_positions[s_id] - current_positions[s_id]))
                self.servos.set_position(s_id, pos)
            time.sleep(self.HOMING_STEP_DT)

        # final snap to exact goal
        for s_id in self.home_positions.keys():
            self.servos.set_position(s_id, goal_positions[s_id])
        print(f"✅ Homing complete — servos at {START_HEIGHT} m")

    def update_leg_height(self, target_height):
        """Calculates IK and sends joint angles to Feetech servos."""
        q_hip, q_knee = inverse_kinematics_2d(
            height=target_height, 
            l1=0.25, 
            l2=0.27, 
            reverse_crouch=True 
        )
        
        # Compensate for CoG shift to keep torso vertically balanced statically
        pitch_offset = calculate_pitch_offset(target_height, 0.25, 0.27)
        initial_pitch_offset = calculate_pitch_offset(0.52, 0.25, 0.27)
        rel_offset = pitch_offset - initial_pitch_offset
        q_hip -= (rel_offset + math.radians(MANUAL_TILT_OFFSET_DEG))
        
        TICKS_PER_RAD = 651.898
        hip_ticks = int(q_hip * TICKS_PER_RAD)
        knee_ticks = int(q_knee * TICKS_PER_RAD)
        
        if self.servos.ser:
            self.servos.set_position(1, self.home_positions[1] + hip_ticks)
            self.servos.set_position(2, self.home_positions[2] + hip_ticks) 
            self.servos.set_position(3, self.home_positions[3] + knee_ticks)
            self.servos.set_position(4, self.home_positions[4] + knee_ticks)

    def send_wheel_cmd(self, velocity, turn_rpm=0.0):
        self.v_current = velocity
        self.pos_current += velocity * DT
        if self.esp:
            base_rpm = (velocity / 0.075) * (60 / (2 * np.pi))
            rpm_l = base_rpm - turn_rpm
            rpm_r = -base_rpm - turn_rpm
            
            cmd = f"{rpm_l:.1f},{rpm_r:.1f}\n"
            try:
                self.esp.write(cmd.encode())
                return base_rpm
            except: pass
        return 0.0

    def soft_stop_wheels(self):
        if self.v_current == 0:
            return
        print(f"\n[SAFETY] Ramping down from v={self.v_current:.2f}...")
        steps = 15
        ramp_dt = 0.02
        start_vel = self.v_current
        for i in range(steps + 1):
            interp_vel = start_vel * (1 - (i / steps))
            self.send_wheel_cmd(interp_vel, 0.0)
            time.sleep(ramp_dt)
        print("[SAFETY] Wheels stopped safely.")

    def close_all(self):
        print("\n[CLEANUP] Closing Hardware Ports...")
        self.soft_stop_wheels()
        if self.esp:
            self.esp.flush()
            self.esp.close()
            print("  - ESP32 Disconnected")
        if self.servos.ser:
            self.servos.ser.close()
            print("  - Servos Disconnected")


# --- ACTUATION BACKGROUND THREAD ---
def actuation_loop(robot):
    counter = 0
    print("\nActuation Thread Started. Ready for terminal commands...")
    
    current_smoothed_height = shared_state["target_height"]
    max_height_step = SMOOTH_SPEED * DT
    
    current_smoothed_vel = 0.0
    max_vel_step = ACCEL_RATE * DT
    
    while shared_state["running"]:
        start = time.time()

        target_height = shared_state["target_height"]

        # --- Nav IPC override: use navigate.py's vel if recent ---
        nav_age    = time.time() - shared_state["nav_cmd_last_t"]
        nav_active = nav_age < NAV_TIMEOUT and shared_state["nav_cmd_last_t"] > 0

        if nav_active:
            target_vel = shared_state["nav_vel"]
            turn_rpm   = shared_state["nav_turn"]
        else:
            target_vel = shared_state["target_vel"]
            turn_rpm   = shared_state["turn_rpm"]

        # Smooth height transitions
        if current_smoothed_height < target_height:
            current_smoothed_height = min(current_smoothed_height + max_height_step, target_height)
        elif current_smoothed_height > target_height:
            current_smoothed_height = max(current_smoothed_height - max_height_step, target_height)

        # Smooth velocity transitions (acceleration limit)
        if current_smoothed_vel < target_vel:
            current_smoothed_vel = min(current_smoothed_vel + max_vel_step, target_vel)
        elif current_smoothed_vel > target_vel:
            current_smoothed_vel = max(current_smoothed_vel - max_vel_step, target_vel)

        robot.update_leg_height(current_smoothed_height)
        robot.send_wheel_cmd(current_smoothed_vel, turn_rpm)

        if counter % 10 == 0:
            src = "NAV" if nav_active else "KBD"
            yaw_deg = np.rad2deg(robot.yaw) if robot.imu_active else 0.0
            print(f"[{src}] VEL: {current_smoothed_vel:>5.2f} m/s | TURN: {turn_rpm:>5.1f} RPM | HEIGHT: {current_smoothed_height:.3f} m | YAW: {yaw_deg:.1f}°")
        
        counter += 1
        elapsed = time.time() - start
        if elapsed < DT:
            time.sleep(DT - elapsed)


# --- UDP: Broadcast commanded vel/turn/yaw → navigate.py & ROS ---
def pose_broadcast_loop(robot):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    while shared_state["running"]:
        nav_age    = time.time() - shared_state["nav_cmd_last_t"]
        nav_active = nav_age < NAV_TIMEOUT and shared_state["nav_cmd_last_t"] > 0
        turn = shared_state["nav_turn"]   if nav_active else shared_state["turn_rpm"]
        msg  = json.dumps({
            "vel": robot.encoder_vel_mps, 
            "turn": turn, 
            "yaw": robot.yaw,
            "dt": DT
        }).encode()
        try:
            sock.sendto(msg, ("127.0.0.1", PORT_POSE_OUT))
        except Exception:
            pass
        time.sleep(DT)
    sock.close()


# --- UDP: Listen for nav vel override ← navigate.py ---
def nav_command_listen_loop():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", PORT_NAV_IN))
    sock.settimeout(0.5)
    print(f"[IPC] Nav listener ready on UDP {PORT_NAV_IN} (navigate.py/ROS can now override)")
    while shared_state["running"]:
        try:
            data, _ = sock.recvfrom(256)
            msg = json.loads(data.decode())
            shared_state["nav_vel"]        = float(msg.get("vel",  0.0))
            shared_state["nav_turn"]       = float(msg.get("turn", 0.0))
            shared_state["nav_cmd_last_t"] = time.time()
        except socket.timeout:
            pass
        except Exception:
            pass
    sock.close()


# --- TERMINAL INPUT HELPER ---
import select
def getch_timeout(timeout=0.1):
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(sys.stdin.fileno())
        r, _, _ = select.select([sys.stdin], [], [], timeout)
        if r:
            return sys.stdin.read(1)
        return None
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

# --- MAIN EXECUTION ---
def main():
    robot = HardwareInterface()
    
    # Start IMU thread first
    t_imu = threading.Thread(target=robot.read_imu_loop, daemon=True)
    t_imu.start()
    
    # Wait for BNO086 to boot up and stream
    print("⏳ Waiting for BNO086 IMU data…")
    deadline = time.time() + 5.0
    while not robot.imu_active and time.time() < deadline:
        time.sleep(0.1)
    if not robot.imu_active:
        print("⚠️ Warning: No IMU data after 5s. SLAM will lack yaw!")
        
    robot.smooth_home()
    
    # Start control & network threads
    t_actuation  = threading.Thread(target=actuation_loop,        args=(robot,), daemon=False)
    t_pose_bcast = threading.Thread(target=pose_broadcast_loop,   args=(robot,), daemon=True)
    t_nav_listen = threading.Thread(target=nav_command_listen_loop, daemon=True)

    t_actuation.start()
    t_pose_bcast.start()
    t_nav_listen.start()

    print(f"""
    =========================================
    TASX MANUAL OVERRIDE + IMU (STATIC BALANCING)
    -----------------------------------------
    [W] : Forward      (+{VEL_STEP} m/s)
    [S] : Backward     (-{VEL_STEP} m/s)
    [A] : Turn Left    (+{TURN_STEP} RPM)
    [D] : Turn Right   (-{TURN_STEP} RPM)
    [V] : Stand Up     (+{HEIGHT_STEP} m)
    [C] : Crouch Down  (-{HEIGHT_STEP} m)
    
    [X] : E-STOP (Zero out wheels instantly)
    [Q] : QUIT & SAFE SHUTDOWN
    =========================================
    """)

    last_key_t = time.time()
    while shared_state["running"]:
        try:
            char = getch_timeout(0.1)
            
            if char:
                char = char.lower()
                if char == 'q' or char == '\x03': 
                    print("\nInitiating Safe Shutdown...")
                    shared_state["running"] = False
                    break
                elif char == 'w':
                    shared_state["target_vel"] = 0.4
                    last_key_t = time.time()
                elif char == 's':
                    shared_state["target_vel"] = -0.4
                    last_key_t = time.time()
                elif char == 'a':
                    shared_state["turn_rpm"] = 15.0
                    last_key_t = time.time()
                elif char == 'd':
                    shared_state["turn_rpm"] = -15.0
                    last_key_t = time.time()
                elif char == 'v':
                    shared_state["target_height"] = min(MAX_HEIGHT, shared_state["target_height"] + HEIGHT_STEP)
                elif char == 'c':
                    shared_state["target_height"] = max(MIN_HEIGHT, shared_state["target_height"] - HEIGHT_STEP)
                elif char == 'x':
                    shared_state["target_vel"] = 0.0
                    shared_state["turn_rpm"] = 0.0
                    shared_state["nav_vel"]        = 0.0
                    shared_state["nav_turn"]       = 0.0
                    shared_state["nav_cmd_last_t"] = 0.0
                    print("\n[X] E-STOP — nav cancelled, keyboard active")
                    
            if time.time() - last_key_t > 0.2:
                shared_state["target_vel"] = 0.0
                shared_state["turn_rpm"]   = 0.0
                
        except Exception as e:
            print(f"Input Error: {e}")
            shared_state["running"] = False
            break

    t_actuation.join()
    robot.close_all()
    print("System Disarmed.")

if __name__ == "__main__":
    main()
