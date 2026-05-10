#!/usr/bin/env python3
"""
IMU & Odometry diagnostic — reads raw serial from ESP32, calculates tare,
and prints pitch/gyro/yaw + wheel odometry.
Run on Pi: python3 imu_diagnostic.py
"""
import serial
import time

ESP_PORT = "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.3:1.0-port0"
ESP_BAUD = 921600

print("Opening ESP32 serial...")
try:
    ser = serial.Serial(ESP_PORT, ESP_BAUD, timeout=0.1)
except Exception as e:
    print(f"Failed to open {ESP_PORT}: {e}")
    exit(1)

# Phase 1: Discard bootloader garbage
time.sleep(0.5)
ser.reset_input_buffer()

# Phase 2: Wait for ESP32 firmware + BNO086 hardware reset + init
print("Waiting for ESP32 + BNO086 to boot...")
time.sleep(2.5)

# Phase 3: Actively drain boot messages
drain_end = time.time() + 1.0
while time.time() < drain_end:
    if ser.in_waiting:
        line = ser.readline().decode('ascii', errors='ignore').strip()
        if line and line.startswith(('S:', 'E:', 'S,', 'E,', 'I,')):
            print(f"  ESP32 boot: {line}")
    else:
        time.sleep(0.01)

ser.reset_input_buffer()
print("✅ ESP32 connected — stale data flushed\n")

print("=====================================================")
print("⏳ Auto-Tare Calibration")
print("Hold the robot PERFECTLY VERTICAL (balance point).")
print("Calibrating in 2 seconds...")
print("=====================================================")
time.sleep(2.0)
print("Measuring...")

buf = ""
samples = []
deadline = time.time() + 2.0

while time.time() < deadline:
    if ser.in_waiting:
        chunk = ser.read(ser.in_waiting).decode('ascii', errors='ignore')
        buf += chunk
        while '\n' in buf:
            line, buf = buf.split('\n', 1)
            line = line.strip()
            if line.startswith('I,'):
                parts = line.split(',')
                if len(parts) == 4:
                    samples.append(float(parts[1]))

if not samples:
    print("❌ Auto-tare failed! No IMU data received.")
    ser.close()
    exit(1)

tare_rad = sum(samples) / len(samples)
print(f"✅ Calibration complete! ({len(samples)} samples)")
print(f"👉 YOUR FIXED_IMU_TARE_RAD IS: {tare_rad:.4f} rad ({tare_rad*57.2958:.2f}°)")
print("You can copy/paste this into your hardware_main.py scripts!\n")
time.sleep(2.0)

print("Starting live stream... Press Ctrl+C to stop.")
print(f"{'Time':>6s} | {'Raw Pitch':>9s} | {'Corrected':>9s} | {'Yaw°':>7s} | {'Enc L (ticks)':>13s} | {'Enc R (ticks)':>13s}")
print("-" * 77)

buf = ""
start_time = time.time()
count = 0

last_enc_l = 0
last_enc_r = 0

try:
    while True:
        if ser.in_waiting:
            chunk = ser.read(ser.in_waiting).decode('ascii', errors='ignore')
            buf += chunk
            
            while '\n' in buf:
                line, buf = buf.split('\n', 1)
                line = line.strip()
                
                if line.startswith('O,'):
                    # O,cntL,cntR,rpmL,rpmR
                    parts = line.split(',')
                    if len(parts) == 5:
                        last_enc_l = int(parts[1])
                        last_enc_r = int(parts[2])

                elif line.startswith('I,'):
                    parts = line.split(',')
                    if len(parts) == 4:
                        pitch = float(parts[1])
                        yaw = float(parts[3])
                        
                        count += 1
                        elapsed = time.time() - start_time
                        
                        corrected = pitch - tare_rad
                        # Print every 10th reading (~10Hz display)
                        if count % 10 == 0:
                            print(f"{elapsed:5.1f}s | {pitch*57.2958:>8.2f}° | {corrected*57.2958:>8.2f}° | {yaw*57.2958:>6.2f}° | {last_enc_l:>13d} | {last_enc_r:>13d}")
                
        else:
            time.sleep(0.001)

except KeyboardInterrupt:
    print(f"\n\nReceived {count} IMU readings in {time.time()-start_time:.1f}s")
    print(f"Rate: {count/(time.time()-start_time):.1f} Hz")
    ser.close()
    print("Done.")
