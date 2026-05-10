#!/usr/bin/env python3
"""
IMU Tare Measurement — Hold robot at its natural balance angle, this script
averages the raw pitch and tells you what FIXED_IMU_TARE_DEG should be.

Run on Pi: python3 balancer/measure_tare.py
"""
import serial
import time

ESP_PORT = "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.3:1.0-port0"
ESP_BAUD = 921600

print("=" * 50)
print("  IMU TARE MEASUREMENT")
print("=" * 50)
print("\nOpening ESP32 serial...")
ser = serial.Serial(ESP_PORT, ESP_BAUD, timeout=0.1)

# Phase 1: Discard bootloader garbage (ROM outputs at 115200, we're at 921600)
time.sleep(0.5)
ser.reset_input_buffer()

# Phase 2: Wait for ESP32 firmware + BNO086 hardware reset + init
print("Waiting for BNO086 boot...")
time.sleep(2.5)

# Phase 3: Actively drain boot messages so stale data doesn't pollute tare samples
drain_end = time.time() + 1.0
while time.time() < drain_end:
    if ser.in_waiting:
        line = ser.readline().decode('ascii', errors='ignore').strip()
        if line and line.startswith(('S,', 'E,', 'I,')):
            print(f"  ESP32 boot: {line}")
    else:
        time.sleep(0.01)

# Phase 4: Final flush — tare sampling starts with only fresh data
ser.reset_input_buffer()
print("✅ ESP32 connected — stale data flushed")

print("\n>>> Hold the robot PERFECTLY STRAIGHT <<<")
print(">>> Measuring for 5 seconds...\n")

buf = ""
samples = []
start = time.time()
duration = 5.0

while time.time() - start < duration:
    if ser.in_waiting:
        chunk = ser.read(ser.in_waiting).decode('ascii', errors='ignore')
        buf += chunk
        while '\n' in buf:
            line, buf = buf.split('\n', 1)
            line = line.strip()
            if line.startswith('I,'):
                parts = line.split(',')
                if len(parts) == 4:
                    pitch = float(parts[1])
                    samples.append(pitch)
    else:
        time.sleep(0.0005)

    elapsed = time.time() - start
    if len(samples) > 0 and len(samples) % 50 == 0:
        print(f"  {elapsed:.1f}s — {len(samples)} samples, current: {samples[-1]*57.2958:.2f}°")

ser.close()

if not samples:
    print("\nERROR: No IMU data received!")
else:
    avg_rad = sum(samples) / len(samples)
    avg_deg = avg_rad * 57.2958
    print(f"\n{'=' * 50}")
    print(f"  Samples collected: {len(samples)}")
    print(f"  Average raw pitch: {avg_rad:.6f} rad ({avg_deg:.2f}°)")
    print(f"  Min: {min(samples)*57.2958:.2f}°  Max: {max(samples)*57.2958:.2f}°")
    print(f"  Std dev: {(sum((s-avg_rad)**2 for s in samples)/len(samples))**0.5 * 57.2958:.3f}°")
    print(f"{'=' * 50}")
    print(f"\n  FIXED_IMU_TARE_DEG = {avg_deg:.2f}")
    print(f"\n  Paste this into hardware_main.py")
    print(f"{'=' * 50}")
