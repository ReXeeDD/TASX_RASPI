#!/usr/bin/env python3
"""
YDLIDAR X2 — Background Reader Module
======================================
Pure-pyserial implementation of the YDLIDAR serial protocol.
No C++ SDK or ydlidar-sdk PyPI package required.

Designed to run as a daemon thread inside hardware_main.py.
Thread-safe; all public methods can be called from any thread.
"""

import struct
import threading
import time

import numpy as np
import serial

# ─── YDLIDAR X2 protocol constants ───────────────────────────────────────────
_CMD_SCAN  = bytes([0xA5, 0x60])
_CMD_STOP  = bytes([0xA5, 0x65])
_BAUD      = 115200
_RESP_HDR  = 7   # bytes in the scan-start response header


class LidarReader:
    """
    Reads YDLIDAR X2 scans in a background daemon thread.

    Usage:
        lidar = LidarReader("/dev/ttyUSB0")
        if lidar.start():
            angles, dists = lidar.get_scan()    # radians, metres
            close          = lidar.closest_in_arc(60)  # metres in ±60° cone
        lidar.stop()
    """

    def __init__(self, port: str):
        self.port      = port
        self.connected = False

        self._ser      = None
        self._lock     = threading.Lock()
        self._angles   = np.array([], dtype=np.float32)
        self._dists    = np.array([], dtype=np.float32)
        self._running  = False
        self._thread   = None

    # ── public API ────────────────────────────────────────────────────────────

    def start(self) -> bool:
        """Open serial port, start the background reader thread."""
        try:
            self._ser = serial.Serial(self.port, _BAUD, timeout=0.1)
            self._ser.write(_CMD_STOP)
            time.sleep(0.1)
            self._ser.reset_input_buffer()
            self._ser.write(_CMD_SCAN)
            self._ser.read(_RESP_HDR)          # consume response header

            self._running = True
            self._thread  = threading.Thread(target=self._loop, daemon=True)
            self._thread.start()
            self.connected = True
            print(f"✅ YDLIDAR X2 connected on {self.port}")
            return True

        except Exception as e:
            print(f"⚠️  LiDAR not connected ({self.port}): {e}")
            print("    Obstacle avoidance disabled — robot will still run.")
            self.connected = False
            return False

    def stop(self):
        """Stop the reader thread and close the serial port."""
        self._running = False
        if self._ser:
            try:
                self._ser.write(_CMD_STOP)
                time.sleep(0.05)
                self._ser.close()
            except Exception:
                pass
        print("🛑 YDLIDAR stopped.")

    def get_scan(self):
        """
        Returns a thread-safe snapshot of the latest full scan.
        Returns:
            angles_rad  : np.ndarray (N,) — scan angles in radians [0, 2π)
            distances_m : np.ndarray (N,) — distances in metres
        """
        with self._lock:
            return self._angles.copy(), self._dists.copy()

    def closest_in_arc(self, half_angle_deg: float = 60.0) -> float:
        """
        Returns the minimum distance within ±half_angle_deg of the front (0°).
        Returns 99.0 if no valid readings in that arc.
        """
        with self._lock:
            if len(self._dists) == 0:
                return 99.0
            deg = np.rad2deg(self._angles) % 360.0
            in_front = (deg < half_angle_deg) | (deg > 360.0 - half_angle_deg)
            if not np.any(in_front):
                return 99.0
            return float(np.min(self._dists[in_front]))

    # ── internal helpers ──────────────────────────────────────────────────────

    def _parse_packet(self):
        """
        Read and decode one YDLIDAR X2 scan packet.

        Packet layout after [0xAA 0x55]:
          CT   1B  package type
          LC   1B  number of samples
          FSA  2B  first sample angle (little-endian, raw)
          LSA  2B  last  sample angle (little-endian, raw)
          CS   2B  checksum (not validated for speed)
          Si   2B each × LC  distance samples

        Angle decode : angle_deg = (raw >> 1) / 64.0
        Dist  decode : dist_mm   = Si_raw >> 2   (top 14 bits)
        """
        ser = self._ser

        # Sync to 0xAA 0x55 header
        for _ in range(512):
            b = ser.read(1)
            if b == b'\xAA' and ser.read(1) == b'\x55':
                break
        else:
            return None, None

        # Fixed 8-byte header: CT(1) LC(1) FSA(2) LSA(2) CS(2)
        hdr = ser.read(8)
        if len(hdr) < 8:
            return None, None

        lc  = hdr[1]
        fsa = struct.unpack_from('<H', hdr, 2)[0]
        lsa = struct.unpack_from('<H', hdr, 4)[0]

        if lc == 0:
            return None, None

        # Distance data
        raw = ser.read(lc * 2)
        if len(raw) < lc * 2:
            return None, None

        # Decode distances (mm → m)
        dists_m = np.array(
            [struct.unpack_from('<H', raw, i * 2)[0] >> 2 for i in range(lc)],
            dtype=np.float32
        ) / 1000.0

        # Decode angles (linear interpolation FSA → LSA)
        fsa_deg = (fsa >> 1) / 64.0
        lsa_deg = (lsa >> 1) / 64.0
        if lsa_deg < fsa_deg:
            lsa_deg += 360.0
        angles_rad = np.deg2rad(
            np.linspace(fsa_deg, lsa_deg, lc, dtype=np.float32)
        )

        # Filter invalid readings
        valid = (dists_m > 0.05) & (dists_m < 10.0)
        return angles_rad[valid], dists_m[valid]

    def _loop(self):
        """
        Accumulate packets until we have enough for a full 360° frame,
        then atomically publish the result to _angles / _dists.
        """
        acc_a, acc_d = [], []

        while self._running:
            try:
                a, d = self._parse_packet()
                if a is None:
                    continue

                acc_a.append(a)
                acc_d.append(d)

                # ~8 packets ≈ one full rotation for YDLIDAR X2 at 7 Hz / 3K sps
                if len(acc_a) >= 8:
                    all_a = np.concatenate(acc_a)
                    all_d = np.concatenate(acc_d)
                    with self._lock:
                        self._angles = all_a
                        self._dists  = all_d
                    acc_a.clear()
                    acc_d.clear()

            except Exception:
                time.sleep(0.01)
