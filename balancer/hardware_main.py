#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# TASX Hardware Main — MPC Balancer
# ============================================================

import json
import math
import socket
import sys
import termios
import threading
import time
import tty
import logging
import numpy as np
import serial

from .servo_control    import FeetechDriver
from balancer.controllers.mpc_balancer import MPCBalancer
from balancer.utils.kinematics import calculate_pitch_offset, inverse_kinematics_2d
from balancer.utils import low_pass_filter

ESP_PORT   = "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.3:1.0-port0"
SERVO_PORT = "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.2:1.0-port0"

ESP_BAUD   = 921600
SERVO_BAUD = 1000000
DT         = 0.02

FIXED_IMU_TARE_DEG    =  1.65  # Tare persisted in BNO086 flash (via calibration sketch)
FIXED_IMU_TARE_RAD=np.deg2rad(FIXED_IMU_TARE_DEG)
MECHANICAL_PITCH_OFFSET_RAD = 0.0

PORT_POSE_OUT = 5100
PORT_NAV_IN   = 5101
NAV_TIMEOUT   = 0.5

# ─── HYBRID STATIC↔DYNAMIC BALANCE THRESHOLDS ─────────────────────────────────
# The robot is bimodal:
#   • height ≤ STATIC_CEILING  → statically stable on caster wheels (MPC off the wheels)
#   • height ≥ DYNAMIC_FLOOR   → inverted-pendulum dynamics, MPC commanding wheels
# Below DYNAMIC_FLOOR the WIP model is invalid, so we must NOT feed MPC output
# to the wheels there. But we DO keep MPC computing every tick (warm-start) so
# its QP workspace, previous-solution cache, and `commanded_velocity` integrator
# are all current the moment we cross into the dynamic regime.
REST_HEIGHT     = 0.25   # body crouched, sitting on caster wheels
STATIC_CEILING  = 0.36   # last height where casters still carry weight
DYNAMIC_FLOOR   = 0.37   # first height where inverted-pendulum model is valid
HOME_HEIGHT     = 0.52   # dynamics reference height (MPC model, pitch offset anchor)
OPERATING_HEIGHT = 0.50  # actual max height the robot rises to on startup

# Physical torso tilt-back in static mode (on casters).  At REST_HEIGHT the
# hip servos get this many degrees of extra backward tilt to stop the torso
# from falling forward.  Ramps linearly to 0 at DYNAMIC_FLOOR.
STATIC_TILTBACK_DEG = -45.0  # degrees — tune this if robot still tips forward/back

# Linear rise/fall rates when not crossing the static↔dynamic boundary.
RISE_RAMP_RATE = 0.05  # m / s (fast pop-up)
FALL_RAMP_RATE = 0.03  # m / s (slower, smoother descent to rest)

# Velocity kick applied directly to the wheels while crossing 0.36 - 0.37m.
# Up kick is negative (wheels roll backward = torso pitches forward to fight backward drift).
# Down kick is positive (wheels roll forward = torso pitches backward to fall onto casters).
TRANSITION_KICK_VEL_UP   = -0.15  # m / s
TRANSITION_KICK_VEL_DOWN =  0.15  # m / s

# How long we dwell on each side of the boundary before crossing. Lets the
# IMU low-pass filters and the MPC warm-start fully converge with the new
# dynamics before we hand off authority.
BOUNDARY_SETTLE_S = 1.0

logging.basicConfig(level=logging.INFO)

shared_state = {
    "target_vel":           0.0,
    "turn_rpm":             0.0,
    "target_height":        REST_HEIGHT,   # start asleep; main() raises it
    "current_height":       REST_HEIGHT,   # control_loop publishes this back
    "mpc_engaged":          False,         # True once dynamic regime is active
    "transition_phase":     "REST",        # REST/STATIC_RISE/SETTLE_UP/CROSS_UP/DYNAMIC/SETTLE_DOWN/CROSS_DOWN/STATIC_FALL
    "running":              True,
    "imu_tare":             0.0,
    "initial_pitch_offset": 0.0,
    "nav_vel":              0.0,
    "nav_turn":             0.0,
    "nav_cmd_last_t":       0.0,
}

class HardwareInterface:
    def __init__(self):
        self.esp        = None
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
        self.pos_current = 0.0
        self.v_current   = 0.0
        self.home_positions = {1: 2175, 2: 2175, 3: 2007, 4: 2007}
        self.servo_ids      = list(self.home_positions.keys())
        self.last_sent_pos  = {1: None, 2: None, 3: None, 4: None}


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
            print("✅ ESP32 Connected (IMU + Wheels)")
        except Exception as e:
            print(f"❌ ESP32 Missing: {e}")

        self.servos = FeetechDriver(SERVO_PORT, SERVO_BAUD)
        if self.servos.ser:
            time.sleep(0.5)
            self.smooth_home()

    HOMING_DURATION_S = 3.0        # seconds to ramp from current → home
    HOMING_STEP_DT    = 0.02       # control tick for the ramp

    def smooth_home(self, target_home_height: float = REST_HEIGHT):
        """Read current servo positions and slowly interpolate to ``target_home_height``.

        Default is REST_HEIGHT (0.25 m): the robot wakes crouched on its caster
        wheels, statically stable, and only later rises through the transition
        zone into inverted-pendulum mode under MPC.

        Two important details that used to cause violent startup behaviour:

        1) READ BEFORE TORQUE-ENABLE. Feetech encoders report position fine
           with torque off, so we read first. If we enabled torque first, the
           servo's PID would snap each joint from its physical resting pose
           to whatever stale goal was sitting in register 0x2A from the last
           run — that's the ~0.1 s violent buzz at startup.

        2) PRE-SEED THE GOAL REGISTER WITH THE CURRENT POSITION. Then when
           torque-enable does fire, the servo has nowhere to snap to (goal
           already matches measured pos), so it engages silently.

        Only after that do we run the slow linear ramp to the home stance.
        Also note: we must NOT call self.update_leg_height(...) here — that
        function sends positions as a side-effect and would defeat the ramp.
        """
        print("🏠 Reading current servo positions (torque still OFF)…")

        # ── 1) Read current physical positions BEFORE enabling torque ──
        current_positions = {}
        for s_id in self.servo_ids:
            status = None
            for _ in range(3):                  # retry: serial reads can drop
                status = self.servos.read_status(s_id)
                if status and "pos" in status:
                    break
                time.sleep(0.01)
            if status and "pos" in status:
                current_positions[s_id] = status["pos"]
                print(f"  Servo {s_id}: current={status['pos']}")
            else:
                # Read failed — fall back to known home tick. This is the
                # safest assumption: if we don't know where the servo is, we
                # at least won't pre-seed the goal with something arbitrary.
                current_positions[s_id] = self.home_positions[s_id]
                print(f"  Servo {s_id}: read FAILED → assuming {self.home_positions[s_id]}")
            time.sleep(0.01)

        # ── 2) Pre-seed goal register with current pos so torque-enable
        #       has nothing to snap to.
        print("📍 Pre-seeding goal=current to suppress torque-enable snap…")
        for s_id in self.servo_ids:
            self.servos.set_position(s_id, current_positions[s_id])
            self.last_sent_pos[s_id] = current_positions[s_id]
            time.sleep(0.005)

        # ── 3) NOW enable torque. Goal == measured pos, so no jerk.
        print("⚡ Enabling torque…")
        for s_id in self.servo_ids:
            self.servos.set_torque(s_id, True)
            time.sleep(0.005)

        # ── 4) Compute the final home-stance goal positions (NO send) ──
        q_hip, q_knee = inverse_kinematics_2d(
            height=target_home_height, l1=0.25, l2=0.27, reverse_crouch=True
        )
        # Apply the same tilt-back offset used by the control loop at rest
        if target_home_height < DYNAMIC_FLOOR:
            t = (target_home_height - REST_HEIGHT) / (DYNAMIC_FLOOR - REST_HEIGHT)
            t = max(0.0, min(1.0, t))
            # Use t**2 to bow the curve outward: gives ~17.5% tilt at 0.35m
            q_hip += np.deg2rad(STATIC_TILTBACK_DEG) * (1.0 - (t ** 2))
        TICKS_PER_RAD = 651.898
        hip_ticks  = int(q_hip  * TICKS_PER_RAD)
        knee_ticks = int(q_knee * TICKS_PER_RAD)
        goal_positions = {
            1: self.home_positions[1] + hip_ticks,
            2: self.home_positions[2] + hip_ticks,
            3: self.home_positions[3] + knee_ticks,
            4: self.home_positions[4] + knee_ticks,
        }
        for s_id in self.servo_ids:
            print(f"  Servo {s_id}: {current_positions[s_id]} → goal {goal_positions[s_id]}")

        # ── 5) Linear ramp from current to goal ──
        steps = max(int(self.HOMING_DURATION_S / self.HOMING_STEP_DT), 1)
        print(f"🐢 Slowly homing over {self.HOMING_DURATION_S:.1f}s  ({steps} steps)…")
        for i in range(1, steps + 1):
            alpha = i / steps          # 0 → 1
            for s_id in self.servo_ids:
                pos = int(current_positions[s_id]
                          + alpha * (goal_positions[s_id] - current_positions[s_id]))
                self.servos.set_position(s_id, pos)
                self.last_sent_pos[s_id] = pos      # keep tracker in sync
            time.sleep(self.HOMING_STEP_DT)

        # ── 6) Verify servos actually reached home — retry if stuck ──
        POSITION_TOLERANCE = 30   # ticks — anything within this is "arrived"
        MAX_RETRIES = 5
        for attempt in range(MAX_RETRIES):
            all_ok = True
            for s_id in self.servo_ids:
                self.servos.set_position(s_id, goal_positions[s_id])
                time.sleep(0.005)
            time.sleep(0.3)   # give servos time to settle

            for s_id in self.servo_ids:
                status = self.servos.read_status(s_id)
                if status and "pos" in status:
                    error = abs(status["pos"] - goal_positions[s_id])
                    if error > POSITION_TOLERANCE:
                        all_ok = False
                        print(f"  ⚠️  Servo {s_id}: at {status['pos']}, "
                              f"goal {goal_positions[s_id]}, error {error} ticks")
                time.sleep(0.01)

            if all_ok:
                print(f"✅ Homing complete — servos verified at {target_home_height:.2f} m")
                break
            else:
                print(f"  🔄 Retrying homing (attempt {attempt+2}/{MAX_RETRIES+1})…")
        else:
            print("⚠️  Homing: some servos may not have reached target — continuing anyway")

    _resend_counter = 0
    RESEND_EVERY_N  = 25   # re-send every 25th call (~0.5s) to fix dropped packets

    def update_leg_height(self, target_height, hip_offset_rad=0.0):
        q_hip, q_knee = inverse_kinematics_2d(
            height=target_height, l1=0.25, l2=0.27, reverse_crouch=True
        )
        q_hip += hip_offset_rad              # optional torso tilt offset
        TICKS_PER_RAD = 651.898
        hip_ticks  = int(q_hip  * TICKS_PER_RAD)
        knee_ticks = int(q_knee * TICKS_PER_RAD)
        targets = {
            1: self.home_positions[1] + hip_ticks,
            2: self.home_positions[2] + hip_ticks,
            3: self.home_positions[3] + knee_ticks,
            4: self.home_positions[4] + knee_ticks,
        }
        self._resend_counter += 1
        force_resend = (self._resend_counter % self.RESEND_EVERY_N == 0)

        if self.servos.ser:
            for s_id, pos in targets.items():
                if pos != self.last_sent_pos[s_id] or force_resend:
                    self.servos.set_position(s_id, pos)
                    self.last_sent_pos[s_id] = pos
                    time.sleep(0.001)

    COUNTS_PER_REV    = 560.0
    WHEEL_RADIUS      = 0.075
    WHEEL_CIRCUMFERENCE = 2 * np.pi * 0.075

    def read_imu_loop(self):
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

    def send_wheel_cmd(self, velocity, turn_rpm=0.0):
        self.v_current    = velocity
        self.pos_current += velocity * DT
        if self.esp:
            base_rpm = (velocity / self.WHEEL_RADIUS) * (60 / (2 * np.pi))
            rpm_l    = base_rpm - turn_rpm
            rpm_r    = -base_rpm - turn_rpm
            try:
                self.esp.write(f"{rpm_l:.1f},{rpm_r:.1f}\n".encode())
                return base_rpm
            except:
                pass
        return 0.0

    def soft_stop_wheels(self):
        if self.v_current == 0:
            return
        print(f"\n[SAFETY] Ramping down from v={self.v_current:.2f}…")
        start_vel = self.v_current
        for i in range(16):
            self.send_wheel_cmd(start_vel * (1 - i / 15), 0.0)
            time.sleep(0.02)
        print("[SAFETY] Wheels stopped.")

    def close_all(self):
        print("\n[CLEANUP] Closing hardware ports…")
        self.soft_stop_wheels()
        if self.esp:
            self.esp.flush(); self.esp.close()
            print("  - ESP32 disconnected")
            time.sleep(0.1)
        if self.servos.ser:
            self.servos.ser.close()
            print("  - Servos disconnected")


def pose_broadcast_loop(robot: HardwareInterface):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    while shared_state["running"]:
        turn = shared_state["nav_turn"] if shared_state["nav_cmd_last_t"] > 0 and (time.time() - shared_state["nav_cmd_last_t"] < NAV_TIMEOUT) else shared_state["turn_rpm"]
        
        msg = json.dumps({
            "yaw":     robot.yaw,
            "vel":     robot.encoder_vel_mps,
            "turn":    turn,
            "dt":      DT
        }).encode()
        try:
            sock.sendto(msg, ("127.0.0.1", PORT_POSE_OUT))
        except Exception:
            pass
        time.sleep(DT)
    sock.close()

def nav_command_listen_loop():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", PORT_NAV_IN))
    sock.settimeout(0.5)
    print(f"[IPC] Listening for ROS cmd_vel on UDP {PORT_NAV_IN}")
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

IMU_STALE_TIMEOUT = 0.15

def control_loop(robot: HardwareInterface, balancer: MPCBalancer):
    counter              = 0
    imu_stale_warned     = False
    smoothed_height      = shared_state["target_height"]
    MAX_H_STEP_UP        = RISE_RAMP_RATE * DT     # max metres per control tick (up)
    MAX_H_STEP_DOWN      = FALL_RAMP_RATE * DT     # max metres per control tick (down)
    smoothed_vel         = 0.0             # For smooth W/S acceleration
    VEL_ALPHA            = 0.1             # 10% new velocity per tick (smooth ramp)

    # ─── Hybrid balance state machine ─────────────────────────────────────────
    # Phases:
    #   REST          — sitting at 0.25 m on casters, wheels stopped
    #   STATIC_RISE   — rising 0.25 → 0.30, casters still load-bearing, MPC hibernating
    #   SETTLE_UP     — held at 0.30 for BOUNDARY_SETTLE_S, MPC warming up on real IMU
    #   CROSS_UP      — rapid hand-off 0.30 → 0.31, wheels engage at 0.31
    #   DYNAMIC       — 0.31 → 0.52 (and operating), full MPC authority
    #   SETTLE_DOWN   — held at 0.31 on the way down, prepares to disengage
    #   CROSS_DOWN    — rapid 0.31 → 0.30, wheels released
    #   STATIC_FALL   — 0.30 → 0.25, casters take weight back
    #
    # mpc_engaged tracks whether MPC output reaches the wheels. MPC itself
    # runs every tick regardless — the QP is warm-started from real IMU /
    # encoder data continuously, so when we cross into the dynamic regime
    # the solver is already converged.
    phase            = "REST" if smoothed_height < DYNAMIC_FLOOR else "DYNAMIC"
    settle_timer     = 0.0
    mpc_engaged      = (smoothed_height >= DYNAMIC_FLOOR)
    shared_state["mpc_engaged"]      = mpc_engaged
    shared_state["transition_phase"] = phase
    
    # ===================== TWO-STAGE AUTO-TARE SYSTEM ========================
    # Stage 1: Fast integrator — quickly finds the balance correction
    drift_comp_pitch     = 0.0
    DRIFT_I_GAIN         = 0.1           # 10x faster — fixes drift in ~2s
    DRIFT_COMP_CLAMP     = 0.06            # ~3.438° max integrator swing (radians)

    # ─── Boosted tare correction for stand-up transition ───────────────────
    # The static→dynamic hand-off (0.30→0.35 m) dumps caster weight onto the
    # wheels suddenly, causing a large backward drift before the normal
    # integrator can catch up.  We temporarily boost gain and clamp width
    # during this window — ONLY when rising.  Once past 0.35 m the normal
    # values take over seamlessly.
    BOOST_CEILING         = 0.38           # boosted correction active below this height
    BOOST_I_GAIN          = 0.01            # 5× normal — kills transient in ~0.4 s
    BOOST_COMP_CLAMP      = 0.15           # ~8.6° — wider swing to absorb the lurch
    rising_through_boost  = False          # set True on CROSS_UP, cleared at 0.35 m or descent

    # Stage 2: Permanent tare adjustment — when the integrator consistently
    # holds a correction for TARE_ABSORB_TIME seconds, we know the drift is
    # real (not a bump). We permanently shift imu_tare and reset the integrator.
    TARE_ABSORB_THRESHOLD = 0.003          # ~0.17° — if integrator holds above this...
    TARE_ABSORB_TIME      = 2.0            # ...for this many seconds...
    TARE_ABSORB_FRACTION  = 0.7            # ...absorb 70% into permanent tare
    tare_absorb_timer     = 0.0

    # Stage 3: Position drift watchdog — if the robot has rolled continuously
    # in one direction, immediately apply a strong correction.
    pos_ref               = 0.0            # reference encoder position (reset on direction change)
    pos_ref_set           = False
    POS_DRIFT_LIMIT       = 0.15           # metres — if robot rolls this far, it's clearly drifting
    POS_DRIFT_CORRECTION  = 0.005         # radians (~0.29°) immediate tare correction per trigger

    # IMU low-pass filter state — quiet down twitchy wheel commands without
    # adding meaningful phase lag in the balancing band (~1 Hz).
    pitch_filt           = 0.0
    gyro_filt            = 0.0
    PITCH_FILT_TAU       = 0.04            # ~4 Hz cutoff
    GYRO_FILT_TAU        = 0.02            # ~8 Hz cutoff

    print("\nControl thread started.")

    while shared_state["running"]:
        t0          = time.time()
        
        # Smooth the target velocity to prevent movement oscillation
        raw_target_vel = shared_state["target_vel"]
        smoothed_vel   = (VEL_ALPHA * raw_target_vel) + ((1.0 - VEL_ALPHA) * smoothed_vel)
        target_vel     = smoothed_vel
        
        turn_rpm    = shared_state["turn_rpm"]

        imu_age   = time.time() - robot.imu_last_update if robot.imu_last_update > 0 else 999.0
        imu_stale = imu_age > IMU_STALE_TIMEOUT

        if imu_stale and not imu_stale_warned:
            print(f"\n⚠️  [IMU STALE] {imu_age:.2f}s — zeroing output for safety")
            imu_stale_warned = True
        elif not imu_stale and imu_stale_warned:
            print("\n✅ [IMU RECOVERED]")
            imu_stale_warned = False

        # ─── Height transition state machine ──────────────────────────────────
        # Drives smoothed_height toward target_height while pausing at the
        # static↔dynamic boundary so the IMU filters and MPC have time to
        # converge before we switch authority over to / away from the wheels.
        target_h = shared_state["target_height"]
        going_up   = target_h > smoothed_height + 1e-4
        going_down = target_h < smoothed_height - 1e-4
        eff_h_step = MAX_H_STEP_UP if going_up else MAX_H_STEP_DOWN

        if phase == "REST":
            if going_up:
                phase = "STATIC_RISE"

        elif phase == "STATIC_RISE":
            # Rise on casters until we hit STATIC_CEILING (or the user target).
            cap = min(target_h, STATIC_CEILING)
            smoothed_height = min(smoothed_height + eff_h_step, cap)
            if going_down:
                phase = "STATIC_FALL"
            elif smoothed_height >= STATIC_CEILING - 1e-4 and target_h > STATIC_CEILING:
                smoothed_height = STATIC_CEILING
                settle_timer = 0.0
                phase = "SETTLE_UP"
                print(f"⏸️  [TRANSITION] At {STATIC_CEILING:.2f} m — settling "
                      f"{BOUNDARY_SETTLE_S:.1f}s before engaging MPC…")
            elif not going_up:
                phase = "REST"

        elif phase == "SETTLE_UP":
            # Pin at STATIC_CEILING. MPC keeps warm-starting on real IMU data.
            smoothed_height = STATIC_CEILING
            settle_timer += DT
            if going_down and target_h < STATIC_CEILING:
                phase = "STATIC_FALL"
            elif settle_timer >= BOUNDARY_SETTLE_S:
                phase = "CROSS_UP"
                rising_through_boost = True
                print(f"⚡ [TRANSITION] Engaging MPC (boost ON) — crossing "
                      f"{STATIC_CEILING:.2f} → {DYNAMIC_FLOOR:.2f}")

        elif phase == "CROSS_UP":
            # Fast crossing into the dynamic regime. The MPC's commanded
            # velocity has been held at 0 throughout hibernation; we let it
            # take over the wheels the instant smoothed_height ≥ DYNAMIC_FLOOR.
            smoothed_height = min(smoothed_height + eff_h_step, DYNAMIC_FLOOR)
            if smoothed_height >= DYNAMIC_FLOOR - 1e-4:
                smoothed_height = DYNAMIC_FLOOR
                phase = "DYNAMIC"

        elif phase == "DYNAMIC":
            # Normal inverted-pendulum operation. Smooth toward target.
            if rising_through_boost and smoothed_height >= BOOST_CEILING:
                rising_through_boost = False
                print(f"✅ [TRANSITION] Past {BOOST_CEILING:.2f} m — boost OFF")
            if going_up:
                smoothed_height = min(smoothed_height + eff_h_step, target_h)
            elif going_down:
                # Going down: stop at DYNAMIC_FLOOR if target is below it,
                # then settle before crossing into static mode.
                cap = max(target_h, DYNAMIC_FLOOR)
                smoothed_height = max(smoothed_height - eff_h_step, cap)
                if smoothed_height <= DYNAMIC_FLOOR + 1e-4 and target_h < DYNAMIC_FLOOR:
                    smoothed_height = DYNAMIC_FLOOR
                    settle_timer = 0.0
                    phase = "SETTLE_DOWN"
                    print(f"⏸️  [TRANSITION] At {DYNAMIC_FLOOR:.2f} m — settling "
                          f"{BOUNDARY_SETTLE_S:.1f}s before releasing wheels…")

        elif phase == "SETTLE_DOWN":
            # Pin at DYNAMIC_FLOOR. MPC still in command of the wheels; we're
            # letting the robot stabilise at the lowest valid balancing height
            # before handing weight over to the casters.
            rising_through_boost = False    # descending — no boost needed
            smoothed_height = DYNAMIC_FLOOR
            settle_timer += DT
            if going_up and target_h > DYNAMIC_FLOOR:
                phase = "DYNAMIC"
            elif settle_timer >= BOUNDARY_SETTLE_S:
                phase = "CROSS_DOWN"
                print(f"⚡ [TRANSITION] Releasing wheels — crossing "
                      f"{DYNAMIC_FLOOR:.2f} → {STATIC_CEILING:.2f}")

        elif phase == "CROSS_DOWN":
            # Fast crossing back to static. Wheels disengage at STATIC_CEILING.
            smoothed_height = max(smoothed_height - eff_h_step, STATIC_CEILING)
            if smoothed_height <= STATIC_CEILING + 1e-4:
                smoothed_height = STATIC_CEILING
                phase = "STATIC_FALL"

        elif phase == "STATIC_FALL":
            # Lower on casters down to REST_HEIGHT (or the user target).
            floor = max(target_h, REST_HEIGHT)
            smoothed_height = max(smoothed_height - eff_h_step, floor)
            if smoothed_height <= REST_HEIGHT + 1e-4 and target_h <= REST_HEIGHT + 1e-4:
                phase = "REST"
            elif going_up and target_h > STATIC_CEILING:
                phase = "STATIC_RISE"

        # MPC engagement follows the smoothed_height with hysteresis baked
        # into the state machine — wheels are commanded only in the dynamic
        # phases. Note the strict ≥ DYNAMIC_FLOOR test.
        mpc_engaged = (smoothed_height >= DYNAMIC_FLOOR) and phase in (
            "DYNAMIC", "SETTLE_DOWN", "CROSS_DOWN"
        )
        # CROSS_UP completes the instant smoothed_height reaches DYNAMIC_FLOOR,
        # at which point the line above already enables MPC for the next tick
        # via the DYNAMIC phase. Avoids a one-tick gap where wheels are silent
        # at exactly the engagement height.

        shared_state["current_height"]   = smoothed_height
        shared_state["mpc_engaged"]      = mpc_engaged
        shared_state["transition_phase"] = phase

        # ─── Static-mode torso tilt-back ───────────────────────────────────
        # Below DYNAMIC_FLOOR the robot sits on caster wheels.  The IK hip
        # angle tilts the torso forward, which topples the robot.  We add a
        # physical backward hip offset: full at REST_HEIGHT, zero at
        # DYNAMIC_FLOOR (0.36m).
        # This gives ~10% tilt at 0.35m, ~55% at 0.30m, and 100% at 0.25m.
        if smoothed_height < DYNAMIC_FLOOR:
            t = (smoothed_height - REST_HEIGHT) / (DYNAMIC_FLOOR - REST_HEIGHT)
            t = max(0.0, min(1.0, t))
            # Use t**2 to bow the curve outward: gives ~17.5% tilt at 0.35m
            static_hip_offset = np.deg2rad(STATIC_TILTBACK_DEG) * (1.0 - (t ** 2))
        else:
            static_hip_offset = 0.0

        robot.update_leg_height(smoothed_height, hip_offset_rad=static_hip_offset)
        balancer.update_leg_length(smoothed_height)

        current_pitch_offset    = calculate_pitch_offset(smoothed_height, 0.25, 0.27)
        relative_pitch_offset   = current_pitch_offset - shared_state["initial_pitch_offset"]
        
        # ---- Drift compensation runs only in DYNAMIC mode ----
        # In static / transition phases the casters carry the robot, so
        # encoder-velocity error and position drift are meaningless signals.
        if mpc_engaged:
            # ---- STAGE 1: Fast Drift Integrator ----
            # Watches encoder velocity error and builds a correction.
            # If robot drifts backward (negative vel), integrator goes positive (lean forward).
            # If robot drifts forward (positive vel), integrator goes negative (lean backward).
            vel_error = robot.encoder_vel_mps - target_vel
            # Select boosted or normal gains depending on transition state
            eff_i_gain = BOOST_I_GAIN  if rising_through_boost else DRIFT_I_GAIN
            eff_clamp  = BOOST_COMP_CLAMP if rising_through_boost else DRIFT_COMP_CLAMP
            if abs(target_vel) < 0.1:
                drift_comp_pitch -= vel_error * DT * eff_i_gain
                drift_comp_pitch = max(-eff_clamp,
                                       min(eff_clamp, drift_comp_pitch))

            # ---- STAGE 2: Permanent Tare Absorption ----
            # When the integrator consistently holds a significant correction,
            # the drift is proven real. Absorb it permanently into imu_tare
            # so the integrator resets and never winds up.
            if abs(drift_comp_pitch) > TARE_ABSORB_THRESHOLD and abs(target_vel) < 0.1:
                tare_absorb_timer += DT
                if tare_absorb_timer >= TARE_ABSORB_TIME:
                    absorb_amount = drift_comp_pitch * TARE_ABSORB_FRACTION
                    shared_state["imu_tare"] += absorb_amount
                    drift_comp_pitch -= absorb_amount
                    tare_absorb_timer = 0.0
                    pos_ref = robot.encoder_pos_m   # reset position reference after tare shift
                    print(f"🎯 [AUTO-TARE] Absorbed {np.rad2deg(absorb_amount):+.3f}° → "
                          f"new tare = {np.rad2deg(shared_state['imu_tare']):.3f}°")
            else:
                tare_absorb_timer = 0.0

            # ---- STAGE 3: Position Drift Watchdog ----
            # If the robot has rolled far in one direction while trying to stand still,
            # it is obviously drifting. Immediately correct the tare.
            if abs(target_vel) < 0.1:
                if not pos_ref_set:
                    pos_ref = robot.encoder_pos_m
                    pos_ref_set = True

                pos_drift = robot.encoder_pos_m - pos_ref
                if abs(pos_drift) > POS_DRIFT_LIMIT:
                    # Robot rolled too far — correct tare in the direction that stops it
                    # Positive pos_drift = rolled forward = tare needs to decrease (lean back)
                    # Negative pos_drift = rolled backward = tare needs to increase (lean forward)
                    correction = np.sign(pos_drift) * POS_DRIFT_CORRECTION
                    shared_state["imu_tare"] += correction
                    pos_ref = robot.encoder_pos_m   # reset reference
                    print(f"⚡ [POS-WATCHDOG] Rolled {pos_drift:+.3f}m → "
                          f"tare correction {np.rad2deg(correction):+.3f}° → "
                          f"new tare = {np.rad2deg(shared_state['imu_tare']):.3f}°")
            else:
                pos_ref = robot.encoder_pos_m       # reset reference while moving
                pos_ref_set = True
        else:
            # Hibernation: decay the fast integrator gently so it doesn't snap
            # a stored bias into the controller the moment we engage. Keep the
            # position reference glued to current so the watchdog starts fresh
            # the first DYNAMIC tick.
            drift_comp_pitch *= 0.98
            tare_absorb_timer = 0.0
            pos_ref           = robot.encoder_pos_m
            pos_ref_set       = True

        corrected_pitch_raw     = (robot.pitch - shared_state["imu_tare"]) \
                                    + MECHANICAL_PITCH_OFFSET_RAD - relative_pitch_offset \
                                    - drift_comp_pitch

        # Low-pass filter pitch and gyro before they hit the MPC. Single noisy
        # samples no longer push the wheel command around, but we keep enough
        # bandwidth (~4–8 Hz) that real lean dynamics still pass through.
        pitch_filt = low_pass_filter(pitch_filt, PITCH_FILT_TAU,
                                     corrected_pitch_raw, DT)
        gyro_filt  = low_pass_filter(gyro_filt, GYRO_FILT_TAU,
                                     robot.gyro_y, DT)
        corrected_pitch  = pitch_filt
        gyro_y_for_mpc   = gyro_filt

        if smoothed_height >= 0.36 and abs(corrected_pitch) > np.deg2rad(30):
            print(f"\n[CRITICAL] Pitch {np.rad2deg(corrected_pitch):.1f}° exceeded limit!")
            shared_state["running"] = False
            break

        obs = {
            "floor_contact":    {"contact": True},
            "base_orientation": {
                "pitch":            corrected_pitch,
                "angular_velocity": np.array([0.0, gyro_y_for_mpc, 0.0]),
            },
            "wheel_odometry": {
                "position": robot.encoder_pos_m,
                "velocity": robot.encoder_vel_mps,
            },
        }

        nav_age = time.time() - shared_state["nav_cmd_last_t"]
        nav_active = nav_age < NAV_TIMEOUT and shared_state["nav_cmd_last_t"] > 0

        if nav_active:
            mpc_target_vel = shared_state["nav_vel"]
            turn_rpm       = shared_state["nav_turn"]
        else:
            mpc_target_vel = target_vel
            turn_rpm       = shared_state["turn_rpm"]

        # ─── MPC: always solve, but only the dynamic regime forwards it to wheels ──
        # While hibernating (casters supporting the robot) we still run the QP
        # so its workspace, previous-solution cache, and pendulum model stay
        # current with live IMU + encoder data. The solution is discarded;
        # wheels get 0. The instant we enter DYNAMIC the solver is already
        # warm and converged — no cold-start spike at the boundary.
        mpc_solve_failed = False
        if imu_stale:
            mpc_vel_cmd = robot.v_current * 0.9
            if abs(mpc_vel_cmd) < 0.01:
                mpc_vel_cmd = 0.0
        else:
            try:
                # Zero the velocity target while hibernating so the MPC plans
                # toward a stationary state (its integrator wouldn't act on the
                # output anyway, but this keeps `commanded_velocity` near 0).
                effective_target_vel = mpc_target_vel if mpc_engaged else 0.0
                mpc_vel_cmd = balancer.compute_ground_velocity(
                    effective_target_vel, obs, DT
                )
            except Exception as e:
                print(f"\n[MPC ERROR] {e}")
                mpc_solve_failed = True
                mpc_vel_cmd = 0.0

        if mpc_engaged:
            # If the QP truly blew up, bail — that's a real fault.
            if mpc_solve_failed:
                break
            vel_cmd       = mpc_vel_cmd
            wheel_turn    = turn_rpm
        else:
            # Hibernation: wheels stopped, no turning. Force the MPC's internal
            # commanded_velocity back to zero each tick so its integrator can't
            # silently drift away from what the wheels are actually doing.
            balancer.commanded_velocity = 0.0
            vel_cmd       = 0.0
            wheel_turn    = 0.0

        # ─── Open-loop wheel kick during transitions ───────────────────────
        # Forces the wheels to drive the pitch transfer even if MPC is off.
        # Uses a smooth sine-wave profile to prevent jerking.
        if going_up and 0.37 <= smoothed_height <= 0.39:
            # Upward kick window (0.37 -> 0.39), peaks smoothly at 0.38m
            t_kick = (smoothed_height - 0.37) / 0.02
            kick_multiplier = np.sin(t_kick * np.pi)
            vel_cmd += TRANSITION_KICK_VEL_UP * kick_multiplier
            
        elif going_down and 0.35 <= smoothed_height <= 0.37:
            # Downward kick window (0.35 -> 0.37), peaks smoothly at 0.36m
            t_kick = (smoothed_height - 0.35) / 0.02
            kick_multiplier = np.sin(t_kick * np.pi)
            vel_cmd += TRANSITION_KICK_VEL_DOWN * kick_multiplier

        robot.send_wheel_cmd(vel_cmd, wheel_turn)

        if counter % 10 == 0:
            imu_tag  = "✅" if (robot.imu_active and not imu_stale) else "⏳"
            src_tag  = "ROS" if nav_active else "KBD"
            mpc_tag  = "DYN" if mpc_engaged else "HIB"   # hibernating vs dynamic
            print(f"{imu_tag} {src_tag} {mpc_tag}[{phase}] | "
                    f"PITCH: {np.rad2deg(corrected_pitch):^6.1f}° | "
                    f"VEL: {vel_cmd:^5.2f} m/s | "
                    f"ENC: {robot.encoder_vel_mps:+.2f} m/s | "
                    f"TURN: {wheel_turn:^5.1f} | H: {smoothed_height:.3f}m")

        counter += 1
        elapsed  = time.time() - t0
        if elapsed < DT:
            time.sleep(DT - elapsed)

import select
def getch_timeout(timeout=0.1):
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        r, _, _ = select.select([sys.stdin], [], [], timeout)
        if r:
            return sys.stdin.read(1)
        return None
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)

def main():
    robot    = HardwareInterface()

    t_imu = threading.Thread(target=robot.read_imu_loop, daemon=True)
    t_imu.start()

    print("⏳ Waiting for BNO086 IMU data…")
    deadline = time.time() + 5.0
    while not robot.imu_active and time.time() < deadline:
        time.sleep(0.1)
    if not robot.imu_active:
        print("❌ FATAL: No IMU data after 5s. Check BNO086 wiring.")
        robot.close_all()
        sys.exit(1)

    if FIXED_IMU_TARE_RAD is not None:
        imu_tare = FIXED_IMU_TARE_RAD
        print(f"📐 Fixed IMU tare: {np.rad2deg(imu_tare):.2f}°")
    else:
        print("⏳ Auto-tare (hold still for 2 s)…")
        time.sleep(1.0)
        samples  = []
        deadline = time.time() + 2.0
        while time.time() < deadline:
            if robot.pitch != 0.0:
                samples.append(robot.pitch)
            time.sleep(0.01)
        if not samples:
            print("❌ Auto-tare failed — set FIXED_IMU_TARE_RAD manually.")
            robot.close_all(); sys.exit(1)
        imu_tare = sum(samples) / len(samples)
        print(f"✅ Auto-tare: {np.rad2deg(imu_tare):.2f}° ({len(samples)} samples)")

    shared_state["imu_tare"] = imu_tare
    # The pitch-offset reference is anchored at the upright operating height,
    # so relative_pitch_offset compensates symmetrically as the robot crouches
    # and rises. (Same convention as before; just stated explicitly now that
    # target_height no longer starts at HOME_HEIGHT.)
    shared_state["initial_pitch_offset"] = calculate_pitch_offset(
        height=HOME_HEIGHT, l1=0.25, l2=0.27
    )

    print("Initializing MPC…")
    balancer = MPCBalancer(
        leg_length=HOME_HEIGHT,
        warm_start=True,
        stage_input_cost_weight=0.2,    # was 0.1 — penalize twitchy velocity commands more
        stage_state_cost_weight=0.05,   # was 0.02 — care more about state-tracking error
    )
    try:
        dummy = {"floor_contact": {"contact": True},
                 "base_orientation": {"pitch": 0.0, "angular_velocity": [0,0,0]},
                 "wheel_odometry":   {"position": 0.0, "velocity": 0.0}}
        balancer.compute_ground_velocity(0.0, dummy, DT)
    except:
        pass

    # Wake up crouched on the caster wheels. Static balance, wheels stopped.
    robot.smooth_home(target_home_height=REST_HEIGHT)
    shared_state["target_height"]  = REST_HEIGHT
    shared_state["current_height"] = REST_HEIGHT

    t_pose = threading.Thread(target=pose_broadcast_loop, args=(robot,), daemon=True)
    t_pose.start()

    t_nav_listen = threading.Thread(target=nav_command_listen_loop, daemon=True)
    t_nav_listen.start()

    t_ctrl = threading.Thread(target=control_loop, args=(robot, balancer))
    t_ctrl.start()

    # ─── Wake-up: rise from REST_HEIGHT → HOME_HEIGHT ─────────────────────────
    # The control_loop state machine will:
    #   • slowly rise on casters to STATIC_CEILING (0.30)
    #   • dwell BOUNDARY_SETTLE_S so MPC fully warm-starts on real IMU
    #   • cross to DYNAMIC_FLOOR (0.31), MPC takes the wheels
    #   • continue rising to HOME_HEIGHT (0.52)
    print(f"\n🚀 Waking up — rising from {REST_HEIGHT:.2f} → {OPERATING_HEIGHT:.2f} m")
    shared_state["target_height"] = OPERATING_HEIGHT

    print("""
    ================================================
    TASX TERMINAL CONTROL (ROS SLAM COMPATIBLE)
    ------------------------------------------------
    [W]  Forward velocity +0.1    [S] Backward -0.1
    [A]  Turn left +1 RPM         [D] Turn right -1
    [V]  Raise height +0.01m      [C] Lower height
    [X]  Emergency stop
    [Q]  Quit & safe shutdown (lowers to rest first)
    ================================================
    """)

    def graceful_descent_then_stop():
        """Lower the robot to REST_HEIGHT, let the control_loop walk through
        the dynamic→static transition with its built-in settle dwell, then
        shut everything down once the body is crouched on the casters."""
        print("\n🌙 Lowering to rest before shutdown…")
        shared_state["target_vel"]       = 0.0
        shared_state["turn_rpm"]         = 0.0
        shared_state["nav_vel"]          = 0.0
        shared_state["nav_turn"]         = 0.0
        shared_state["nav_cmd_last_t"]   = 0.0
        shared_state["target_height"]    = REST_HEIGHT

        # Wait for the control_loop to walk through SETTLE_DOWN / CROSS_DOWN
        # / STATIC_FALL and finally land at REST. Hard ceiling so we always
        # exit eventually even if something jams.
        descent_deadline = time.time() + 30.0
        while time.time() < descent_deadline:
            h     = shared_state.get("current_height", REST_HEIGHT)
            phase = shared_state.get("transition_phase", "REST")
            if phase == "REST" and h <= REST_HEIGHT + 0.005:
                break
            time.sleep(0.1)
        shared_state["running"] = False

    last_key_t = time.time()
    while shared_state["running"]:
        try:
            char = getch_timeout(0.1)

            if char:
                char = char.lower()
                if char in ("q", "\x03"):
                    graceful_descent_then_stop()
                    break
                elif char == "w":
                    shared_state["target_vel"] = 0.8
                    last_key_t = time.time()
                elif char == "s":
                    shared_state["target_vel"] = -0.8
                    last_key_t = time.time()
                elif char == "a":
                    shared_state["turn_rpm"]   = 15.0
                    last_key_t = time.time()
                elif char == "d":
                    shared_state["turn_rpm"]   = -15.0
                    last_key_t = time.time()
                elif char == "v":
                    shared_state["target_height"] = min(OPERATING_HEIGHT, shared_state["target_height"] + 0.01)
                elif char == "c":
                    shared_state["target_height"] = max(REST_HEIGHT, shared_state["target_height"] - 0.01)
                elif char == "x":
                    shared_state["target_vel"] = 0.0
                    shared_state["turn_rpm"]   = 0.0
                    shared_state["nav_vel"]        = 0.0
                    shared_state["nav_turn"]       = 0.0
                    shared_state["nav_cmd_last_t"] = 0.0
                    print("\n[X] Emergency stop — nav control cancelled")

            if time.time() - last_key_t > 0.2:
                shared_state["target_vel"] = 0.0
                shared_state["turn_rpm"]   = 0.0

        except Exception as e:
            print(f"Input error: {e}")
            shared_state["running"] = False
            break

    t_ctrl.join()
    robot.close_all()
    print("TASX System Disarmed. Done.")

if __name__ == "__main__":
    main()