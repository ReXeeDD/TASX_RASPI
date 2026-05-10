# BNO086 IMU Calibration Guide — TASX Balancer

## The Problem

The BNO086 IMU performs **dynamic calibration** on every startup. This means:
- Each boot, the accelerometer and gyroscope recalibrate from scratch
- The first seconds of data drift as calibration converges
- The converged values are **slightly different every time**
- This causes the MPC balancer to see a different "zero" pitch on each boot → **drift**

## The Fix (Overview)

| Step | What | File | When |
|------|------|------|------|
| **Stage 1** | Calibrate IMU & save to flash | `BNO086_calibrate_and_save.ino` | **Once** (or after remounting IMU) |
| **Stage 2** | Flash production firmware | `PID_control_wheel_2.ino` | After Stage 1 completes |
| **Stage 3** | Update Pi-side tare value | `hardware_main.py` | After first boot with new firmware |

---

## Stage 1 — Calibrate & Save (One-Time)

### What this does
Flashes a utility sketch to the ESP32 that:
1. Enables dynamic calibration for the accelerometer and gyroscope
2. Monitors calibration quality in real-time (0 = bad, 3 = excellent)
3. Once quality reaches 3/3 and holds for 3 seconds, saves the calibration data (DCD) to the BNO086's internal flash memory
4. Disables dynamic calibration
5. Prints the average pitch reading — you'll need this for Stage 3

### Prerequisites
- Arduino IDE with ESP32 board support installed
- `Adafruit_BNO08x` library installed (Library Manager → search "BNO08x")
- USB cable connected to ESP32
- Robot assembled with BNO086 wired (SDA=GPIO21, SCL=GPIO22, I2C addr 0x4B)

### Steps

1. **Open** `balancer/BNO086_calibrate_and_save.ino` in Arduino IDE

2. **Select board**: ESP32 Dev Module (or your specific ESP32 board)

3. **Select port**: Your ESP32's COM/serial port

4. **Flash** the sketch (Upload button)

5. **Open Serial Monitor** at **115200 baud**

6. **Follow the on-screen calibration procedure:**

   ```
   Step 1: Hold the robot PERFECTLY STILL in its normal upright
           standing pose for 10 seconds
           → This calibrates the gyroscope

   Step 2: Slowly tilt the robot FORWARD ~30°, then bring it
           back to upright
           → Accel calibration: forward axis

   Step 3: Slowly tilt the robot BACKWARD ~30°, then bring it
           back to upright
           → Accel calibration: backward axis

   Step 4: Slowly tilt LEFT ~30°, then back to upright
           → Accel calibration: left axis

   Step 5: Slowly tilt RIGHT ~30°, then back to upright
           → Accel calibration: right axis

   Step 6: Slowly rotate the robot 360° around the vertical axis
           (like it's spinning in place)
           → Helps accel see all orientations

   Step 7: Return to the upright standing pose and HOLD STILL
           → Wait for accuracy to reach 3/3
   ```

7. **Watch the serial output** — you'll see lines like:
   ```
   GameRV accuracy: 1/3 | Gyro accuracy: 2/3 | Accel accuracy: 1/3 | Pitch: -0.0512 rad
   GameRV accuracy: 2/3 | Gyro accuracy: 3/3 | Accel accuracy: 2/3 | Pitch: -0.0498 rad
   GameRV accuracy: 3/3 | Gyro accuracy: 3/3 | Accel accuracy: 3/3 | Pitch: -0.0501 rad
   >>> Accuracy reached 3! Hold still for 3 seconds...
   ```

8. **Wait for the save confirmation:**
   ```
   ✅ DCD SAVED TO FLASH SUCCESSFULLY!
   ```

9. **Note down the average pitch value** printed at the end:
   ```
   Average pitch: -0.0503 rad (-2.88°)
   → Use this as FIXED_IMU_TARE_RAD = -0.0503 in hardware_main.py
   ```

### Important Notes
- **Do NOT power off** the ESP32 until you see "DCD SAVED TO FLASH SUCCESSFULLY!"
- The whole process takes **2-5 minutes** depending on how smoothly you perform the movements
- **Slow, steady movements** work better than fast jerky ones
- If accuracy keeps dropping, try holding still longer between movements
- The calibration is saved to the **BNO086 chip itself** (not the ESP32), so it persists even if you reflash the ESP32

### When to Re-Calibrate
You need to run this again **only if**:
- You physically remove and remount the BNO086 sensor
- You move the BNO086 to a different position on the robot
- You replace the BNO086 with a new unit
- Something hits/drops the robot hard enough to shift the sensor mount

---

## Stage 2 — Flash Production Firmware

### What changed
The production firmware `PID_control_wheel_2.ino` has been modified to **disable dynamic calibration** on startup. This means the BNO086 will:
- Load the saved DCD from its internal flash (saved in Stage 1)
- Use that calibration as-is without modifying it
- Give you identical, drift-free readings on every boot

### The Code Change
After the BNO086 initializes, this was added:

```cpp
// Disable dynamic calibration — use saved DCD from flash
int calStatus = sh2_setCalConfig(0);  // 0 = disable all dynamic calibration
```

### Steps

1. **Open** `balancer/PID_control_wheel_2.ino` in Arduino IDE

2. **Verify** the change is present — look for `sh2_setCalConfig(0)` in the `imuTask` function (around line 130)

3. **Flash** to ESP32 (same board/port settings as Stage 1)

4. **Open Serial Monitor** at **921600 baud** (production baud rate)

5. **Verify boot messages** — you should see:
   ```
   S,DCD_LOADED_CAL_DISABLED
   S,BNO086_READY
   S,TASX_ESP32_READY
   ```
   If you see `E,CAL_DISABLE_FAILED`, the DCD may not have been saved properly — go back to Stage 1

### Verification Test
To confirm calibration is stable:
1. Boot the ESP32, note the first pitch value from the `I,` lines
2. Power cycle the ESP32
3. Note the first pitch value again
4. Repeat 3-5 times
5. **Expected**: All first-pitch readings should be within **±0.002 rad** of each other
6. **Before this fix**: Readings would vary by ±0.01 rad or more

---

## Stage 3 — Update Pi-Side Tare Value

### What to change
In `balancer/hardware_main.py`, update the `FIXED_IMU_TARE_RAD` constant with the average pitch value from Stage 1.

### Steps

1. **Open** `balancer/hardware_main.py`

2. **Find line** (around line 40):
   ```python
   FIXED_IMU_TARE_RAD = -0.05  # rad — update after running calibration utility
   ```

3. **Replace** with the value from the calibration sketch output:
   ```python
   FIXED_IMU_TARE_RAD = -0.0503  # rad — from BNO086_calibrate_and_save output
   ```
   (Use YOUR actual value — the example `-0.0503` is just an illustration)

4. **Save** the file

5. **Run** the balancer as normal:
   ```bash
   python -m balancer.hardware_main
   ```

### Why This Matters
The `FIXED_IMU_TARE_RAD` compensates for the physical mounting angle of the BNO086 on the robot. With the calibration fix:
- This value is now **stable across all boots** (previously it would shift each time)
- You set it once and never touch it again (unless you remount the IMU)
- The MPC balancer will see `0° pitch` when the robot is perfectly upright

---

## File Summary

| File | Purpose | Modified? |
|------|---------|-----------|
| `BNO086_calibrate_and_save.ino` | One-time calibration utility | **NEW** |
| `PID_control_wheel_2.ino` | Production ESP32 firmware | **MODIFIED** — added `sh2_setCalConfig(0)` |
| `hardware_main.py` | Pi-side MPC controller | **MODIFIED** — updated comments for tare value |

---

## Troubleshooting

### "Accuracy never reaches 3/3"
- Make sure the robot is **away from strong magnets** (motors, speakers)
- Try the calibration with motors powered OFF
- Hold the robot very still for 15+ seconds between movements
- Ensure the BNO086 has good I2C connections (check for loose Qwiic cable)

### "E,CAL_DISABLE_FAILED" on production boot
- Stage 1 may not have completed properly — re-run the calibration sketch
- Check that `sh2_saveDcdNow()` returned success in Stage 1 output
- Try power cycling the BNO086 (disconnect VIN for 5 seconds)

### "Pitch still drifts after fix"
- Verify you see `S,DCD_LOADED_CAL_DISABLED` in the boot messages
- If you see `S,BNO086_READY` but NOT `S,DCD_LOADED_CAL_DISABLED`, the `sh2_setCalConfig(0)` call is not running — check the firmware was flashed correctly
- Double-check `FIXED_IMU_TARE_RAD` matches the calibration sketch output

### "Need to re-calibrate"
- Flash `BNO086_calibrate_and_save.ino` again (Stage 1)
- The new calibration overwrites the old DCD in flash
- Then flash production firmware back (Stage 2)
- Update the tare value if it changed (Stage 3)

---

## Technical Details

### How BNO086 Calibration Works Internally

```
Power On → Load DCD from flash → [Dynamic Cal enabled?]
                                      │
                              YES ─────┤───── NO
                              │               │
                      Continuously        Use saved DCD
                      re-calibrate         as-is (stable)
                      (causes drift)          ✓
```

- **DCD (Dynamic Calibration Data)**: Sensor offset/gain parameters stored in the BNO086's internal flash
- **`sh2_setCalConfig(flags)`**: Controls which sensors do background calibration
  - `SH2_CAL_ACCEL | SH2_CAL_GYRO` = calibrate accel + gyro (used in Stage 1)
  - `0` = disable all dynamic calibration (used in production)
- **`sh2_saveDcdNow()`**: Commits current calibration from RAM to flash (used in Stage 1)
- **Game Rotation Vector**: Fuses accel + gyro (no magnetometer) — ideal for balancing near motors
