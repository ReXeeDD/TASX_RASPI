#!/usr/bin/env python3
import serial
import time
import csv

ESP_PORT = "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.3:1.0-port0"
ESP_BAUD = 115200
LOG_FILE = "balancer/thermal_calibration/thermal_log.csv"
DURATION_MINUTES = 10
DURATION_SECONDS = DURATION_MINUTES * 60

print("==================================================")
print("  WITMOTION-STYLE THERMAL CALIBRATION LOGGER")
print("==================================================")
print(f"Opening {ESP_PORT} at {ESP_BAUD} baud...")
print("Please DO NOT TOUCH the robot for 10 minutes!")

try:
    ser = serial.Serial(ESP_PORT, ESP_BAUD, timeout=1.0)
except Exception as e:
    print(f"Failed to open serial port: {e}")
    exit(1)

# Flush old data
time.sleep(1)
ser.reset_input_buffer()

print(f"\nStarting log to {LOG_FILE}...")
print(f"Will run for {DURATION_MINUTES} minutes.")

with open(LOG_FILE, mode='w', newline='') as file:
    writer = csv.writer(file)
    writer.writerow(["Time_s", "Pitch_deg", "Yaw_deg", "IMU_RawTemp", "ESP_Temp"])

    start_time = time.time()
    
    while True:
        elapsed = time.time() - start_time
        if elapsed > DURATION_SECONDS:
            break
            
        if ser.in_waiting:
            line = ser.readline().decode('ascii', errors='ignore').strip()
            
            # The Arduino prints: 129.4  -3.6355  1.2894  28  58.9
            # separated by tabs
            parts = line.split('\t')
            # Filter out empty strings from the split
            parts = [p.strip() for p in parts if p.strip() != '']
            
            if len(parts) == 5:
                try:
                    time_s = float(parts[0])
                    pitch = float(parts[1])
                    yaw = float(parts[2])
                    imu_temp = int(parts[3])
                    esp_temp = float(parts[4])
                    
                    writer.writerow([time_s, pitch, yaw, imu_temp, esp_temp])
                    
                    if int(elapsed) % 10 == 0:
                        print(f"Logged: {int(elapsed)}s / {DURATION_SECONDS}s -> Pitch: {pitch:.3f}°  Temp: {esp_temp:.1f}°C")
                        
                except ValueError:
                    pass

print("\n✅ THERMAL CALIBRATION LOG COMPLETE!")
print(f"Data saved to: {LOG_FILE}")
print("We can now use this data to build a custom thermal compensation curve!")
ser.close()
