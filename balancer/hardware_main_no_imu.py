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

# --- PROJECT IMPORTS ---
from .servo_control import FeetechDriver
from balancer.utils.kinematics import inverse_kinematics_2d, calculate_pitch_offset

# --- CONFIGURATION & PORTS ---
ESP_PORT = "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.3:1.0-port0"
SERVO_PORT = "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.2:1.0-port0" 

ESP_BAUD = 921600   # Must match SERIAL_BAUD in TASX_ESP32_bridge.ino
SERVO_BAUD = 1000000
DT = 0.02  # 50Hz control loop

# --- NAV IPC (communicate with navigate.py) ---
PORT_POSE_OUT = 5100    # UDP: broadcast commanded vel → navigate.py (for dead-reckoning)
PORT_NAV_IN   = 5101    # UDP: receive nav vel override ← navigate.py
NAV_TIMEOUT   = 0.5     # s: revert to keyboard if no nav command received
WHEEL_SEP     = 0.30   # m: wheel separation (tune for your robot)

# ==============================================================================
# 🎛️ ADJUSTABLE PARAMETERS (TUNE THESE)
# ==============================================================================
START_HEIGHT = 0.51      # Initial startup height (meters)
MIN_HEIGHT   = 0.25      # Maximum crouch depth (meters)
MAX_HEIGHT   = 0.52      # Maximum stand height (meters)
HEIGHT_STEP  = 0.01      # How much height changes per V/C keypress
SMOOTH_SPEED = 0.05      # Max speed for height transitions (meters/sec)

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
        
        # 52cm fully extended positions
        self.home_positions = {1: 2175, 2: 2175, 3: 2007, 4: 2007}
        
        try:
            self.esp = serial.Serial(ESP_PORT, ESP_BAUD, timeout=0.05)
            print("✅ ESP32 Connected")
        except Exception as e: print(f"❌ ESP32 Missing: {e}")
            
        self.servos = FeetechDriver(SERVO_PORT, SERVO_BAUD)

        if self.servos.ser:
            time.sleep(0.5) 
            self.force_home_and_torque()

    def force_home_and_torque(self):
        print(f"⚡ FORCING TORQUE & HOMING TO {START_HEIGHT}m...")
        for _ in range(10):
            for s_id in self.home_positions.keys():
                self.servos.set_torque(s_id, True)
            time.sleep(0.01)
        self.update_leg_height(START_HEIGHT)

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
        q_hip -= rel_offset
        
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

        robot.update_leg_height(current_smoothed_height)
        robot.send_wheel_cmd(target_vel, turn_rpm)

        if counter % 10 == 0:
            src = "NAV" if nav_active else "KBD"
            print(f"[{src}] VEL: {target_vel:>5.2f} m/s | TURN: {turn_rpm:>5.1f} RPM | HEIGHT: {current_smoothed_height:.3f} m")
        
        counter += 1
        elapsed = time.time() - start
        if elapsed < DT:
            time.sleep(DT - elapsed)


# --- UDP: Broadcast commanded vel/turn → navigate.py (for dead-reckoning) ---
def pose_broadcast_loop():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    while shared_state["running"]:
        nav_age    = time.time() - shared_state["nav_cmd_last_t"]
        nav_active = nav_age < NAV_TIMEOUT and shared_state["nav_cmd_last_t"] > 0
        vel  = shared_state["nav_vel"]    if nav_active else shared_state["target_vel"]
        turn = shared_state["nav_turn"]   if nav_active else shared_state["turn_rpm"]
        msg  = json.dumps({"vel": vel, "turn": turn, "dt": DT}).encode()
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
    print(f"[IPC] Nav listener ready on UDP {PORT_NAV_IN} (navigate.py can now override)")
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
    robot.force_home_and_torque()
    time.sleep(1.0)
    
    # Start threads
    t_actuation  = threading.Thread(target=actuation_loop,        args=(robot,), daemon=False)
    t_pose_bcast = threading.Thread(target=pose_broadcast_loop,   daemon=True)
    t_nav_listen = threading.Thread(target=nav_command_listen_loop, daemon=True)

    t_actuation.start()
    t_pose_bcast.start()
    t_nav_listen.start()

    print(f"""
    =========================================
    TASX MANUAL OVERRIDE (PASSIVE WHEEL MODE)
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