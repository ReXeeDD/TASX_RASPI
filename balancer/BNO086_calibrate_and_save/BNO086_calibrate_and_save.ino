// ============================================================================
// TASX ESP32 Bridge Firmware
// ============================================================================
// Single ESP32 handles:
//   Core 0 (FreeRTOS): BNO086 IMU reading via I2C (Qwiic)
//   Core 1 (Arduino) : Wheel PID control + Serial I/O with Raspberry Pi
//
// Serial Protocol (921600 baud):
//   ESP → Pi:  "I,<pitch_rad>,<gyroY_rad>,<yaw_rad>\n"  at 100Hz
//              "O,<cntL>,<cntR>,<rpmL>,<rpmR>\n"        at 100Hz
//   Pi → ESP:  "<rpmL>,<rpmR>\n"                         on demand
//
// BNO086 wiring (Qwiic / I2C):
//   VIN → 3.3V,  GND → GND,  SDA → GPIO21,  SCL → GPIO22
//   I2C Address: 0x4B
// ============================================================================

#include <Arduino.h>
#include <ESP32Encoder.h>
#include <Adafruit_BNO08x.h>
#include <Wire.h>

// ========================= PIN DEFINITIONS ==================================
// Motor driver
#define L_DIR_PIN 26
#define L_PWM_PIN 25
#define R_DIR_PIN 33
#define R_PWM_PIN 32

// Encoders
#define ENC_L_A 34
#define ENC_L_B 35
#define ENC_R_A 36
#define ENC_R_B 39

// BNO086 I2C (Qwiic default pins on ESP32)
#define BNO_SDA 21
#define BNO_SCL 22
#define BNO_I2C_ADDR 0x4B
#define BNO_RESET_PIN 5   // D5 / GPIO5 — BNO086 RST pin

// ========================= CONSTANTS ========================================
#define SERIAL_BAUD         921600
#define PID_INTERVAL_MS     5       // 200Hz PID loop
#define IMU_STREAM_MS       10      // 100Hz IMU streaming to Pi
#define IMU_REPORT_US       10000   // 100Hz reports from BNO086 chip
#define COMMAND_TIMEOUT_MS  300     // Safety stop if Pi goes silent

const double COUNTS_PER_REV = 560.0;

// PID gains (same as original tuning)
float Kp = 2.2;
float Ki = 3.3;
float Kd = 0.001;

// Low-pass filter for encoder RPM
const float LPF_ALPHA = 1.0;

// Deadband compensation per motor
const int L_DEADBAND = 30;
const int R_DEADBAND = 25;

// Maximum RPM ramp rate (prevents back-EMF spikes)
const float MAX_RPM_CHANGE_PER_SEC = 300.0;

// PWM hardware config
const int PWM_FREQ = 20000;
const int PWM_RES  = 8;

// ========================= IMU SHARED STATE =================================
// Written by Core 0, read by Core 1 — volatile for cross-core visibility
volatile float imu_pitch   = 0.0f;   // radians, Y-axis rotation
volatile float imu_gyro_y  = 0.0f;   // rad/s,   Y-axis angular velocity
volatile float imu_yaw     = 0.0f;   // radians, Z-axis rotation
volatile bool  imu_online  = false;   // true once first valid reading arrives

// ========================= WHEEL PID STATE (Core 1 only) ====================
ESP32Encoder encoderL;
ESP32Encoder encoderR;

double desiredRPM_L = 0, desiredRPM_R = 0;   // After ramp
double targetRPM_L  = 0, targetRPM_R  = 0;   // From Pi commands

double filteredRPM_L = 0, filteredRPM_R = 0;
double integralL = 0, lastErrorL = 0;
double integralR = 0, lastErrorR = 0;

long lastCountL = 0, lastCountR = 0;

unsigned long lastPIDTime     = 0;
unsigned long lastStreamTime  = 0;
unsigned long lastCommandTime = 0;

// ========================= IMU TASK (Core 0) ================================
void imuTask(void *param) {
  // --- Manually reset BNO086 for clean startup ---
  pinMode(BNO_RESET_PIN, OUTPUT);
  digitalWrite(BNO_RESET_PIN, HIGH);
  delay(100);
  digitalWrite(BNO_RESET_PIN, LOW);   // Hold in reset
  delay(50);
  digitalWrite(BNO_RESET_PIN, HIGH);  // Release reset
  delay(2000);                         // BNO086 needs ~2s to boot after reset

  // --- Init I2C & BNO086 ---
  Wire.begin(BNO_SDA, BNO_SCL);
  Wire.setClock(400000);  // 400kHz fast-mode I2C
  delay(200);             // Let bus settle after power-on

  Adafruit_BNO08x bno;

  int retries = 3;
  bool bno_ok = false;
  while (retries-- > 0 && !bno_ok) {
    bno_ok = bno.begin_I2C(BNO_I2C_ADDR, &Wire);
    if (!bno_ok) {
      Serial.println("E,BNO086_RETRY");
      delay(500);
    }
  }

  if (!bno_ok) {
    Serial.println("E,BNO086_INIT_FAILED");
    vTaskDelete(NULL);
    return;
  }

  // =====================================================================
  // DISABLE DYNAMIC CALIBRATION — use saved DCD from flash as-is
  // =====================================================================
  // CRITICAL: Must be called BEFORE enabling sensor reports!
  // If dynamic cal stays active, the BNO086 auto-saves new (drifted)
  // calibration to flash every ~5s, destroying the good DCD from
  // BNO086_calibrate_and_save.ino.
  // =====================================================================
  delay(100);  // Let BNO086 settle after init

  int calStatus = sh2_setCalConfig(0);  // 0 = disable all dynamic calibration
  if (calStatus == SH2_OK) {
    Serial.println("S,DCD_LOADED_CAL_DISABLED");
  } else {
    Serial.printf("E,CAL_DISABLE_FAILED_%d\n", calStatus);
  }
  delay(100);  // Let BNO086 process the config change before enabling reports

  // Enable Game Rotation Vector (accel + gyro, no magnetometer)
  // Best for balancing: immune to motor magnetic interference
  if (!bno.enableReport(SH2_GAME_ROTATION_VECTOR, IMU_REPORT_US)) {
    Serial.println("E,GAME_RV_ENABLE_FAILED");
  }

  // Enable calibrated gyroscope for angular velocity
  if (!bno.enableReport(SH2_GYROSCOPE_CALIBRATED, IMU_REPORT_US)) {
    Serial.println("E,GYRO_ENABLE_FAILED");
  }

  Serial.println("S,BNO086_READY");
  imu_online = true;

  // --- Sensor read loop (runs forever on Core 0) ---
  sh2_SensorValue_t sensorValue;

  while (true) {
    if (bno.getSensorEvent(&sensorValue)) {
      switch (sensorValue.sensorId) {

        case SH2_GAME_ROTATION_VECTOR: {
          float qi = sensorValue.un.gameRotationVector.i;
          float qj = sensorValue.un.gameRotationVector.j;
          float qk = sensorValue.un.gameRotationVector.k;
          float qr = sensorValue.un.gameRotationVector.real;

          // Quaternion → Euler (ZYX intrinsic convention)
          // Pitch (Y-axis tilt, forward/backward lean of robot)
          float sinp = 2.0f * (qr * qj - qk * qi);
          sinp = constrain(sinp, -1.0f, 1.0f);   // Protect asin domain
          imu_pitch = asinf(sinp);

          // Yaw (Z-axis heading, for future use)
          imu_yaw = atan2f(2.0f * (qr * qk + qi * qj),
                           1.0f - 2.0f * (qj * qj + qk * qk));
          break;
        }

        case SH2_GYROSCOPE_CALIBRATED: {
          // BNO086 outputs calibrated gyro directly in rad/s
          imu_gyro_y = sensorValue.un.gyroscope.y;
          break;
        }
      }
    }

    vTaskDelay(1);  // ~1ms yield, Core 0 runs this at ~1kHz sensor poll rate
  }
}

// ========================= PID FUNCTIONS ====================================

double computePID(double target, double current,
                  double &integral, double &lastError, double dt) {
  double error = target - current;

  integral += error * dt;
  integral = constrain(integral, -200.0, 200.0);

  double derivative = (error - lastError) / dt;
  lastError = error;

  return (Kp * error) + (Ki * integral) + (Kd * derivative);
}

// Smooth RPM transitions (prevents sudden motor reversals)
double rampRPM(double current, double target, double dt) {
  double maxStep = MAX_RPM_CHANGE_PER_SEC * dt;

  if (target > current)
    return min(current + maxStep, target);
  else
    return max(current - maxStep, target);
}

void setMotor(int pwmPin, int dirPin, double pidOutput, double desiredRPM) {
  int deadband = (pwmPin == L_PWM_PIN) ? L_DEADBAND : R_DEADBAND;

  // Full stop when target and output are near zero
  if (abs(desiredRPM) < 1.0 && abs(pidOutput) < 1.0) {
    ledcWrite(pwmPin, 0);
    return;
  }

  if (pidOutput > 0) {
    digitalWrite(dirPin, HIGH);
    pidOutput += deadband;
  } else {
    digitalWrite(dirPin, LOW);
    pidOutput = abs(pidOutput) + deadband;
  }

  ledcWrite(pwmPin, constrain((int)pidOutput, 0, 255));
}

// ========================= SETUP (Core 1) ===================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.setRxBufferSize(256);  // Extra buffer for incoming RPM commands

  // Encoders
  encoderL.attachFullQuad(ENC_L_A, ENC_L_B);
  encoderR.attachFullQuad(ENC_R_A, ENC_R_B);

  // Motor direction pins
  pinMode(L_DIR_PIN, OUTPUT);
  pinMode(R_DIR_PIN, OUTPUT);

  // PWM channels for motor speed
  ledcAttach(L_PWM_PIN, PWM_FREQ, PWM_RES);
  ledcAttach(R_PWM_PIN, PWM_FREQ, PWM_RES);

  lastPIDTime     = millis();
  lastStreamTime  = millis();
  lastCommandTime = millis();

  // Launch IMU reading task on Core 0 (PID stays on Core 1)
  xTaskCreatePinnedToCore(
    imuTask,        // Function
    "IMU_Core0",    // Name
    8192,           // Stack size (BNO08x lib needs ~4-6KB)
    NULL,           // Parameters
    1,              // Priority (above idle)
    NULL,           // Task handle (not needed)
    0               // Pin to Core 0
  );

  Serial.println("S,TASX_ESP32_READY");
}

// ========================= LOOP (Core 1) ====================================
// Handles: PID motor control, IMU data streaming, serial command parsing
void loop() {
  unsigned long now = millis();

  // ---- PID CONTROL (every 5ms = 200Hz) ----
  if (now - lastPIDTime >= PID_INTERVAL_MS) {
    double dt = (now - lastPIDTime) / 1000.0;
    lastPIDTime = now;

    // Safety: zero target if Pi stops sending commands
    if (now - lastCommandTime > COMMAND_TIMEOUT_MS) {
      targetRPM_L = 0;
      targetRPM_R = 0;
    }

    // Smooth ramp towards target RPM
    desiredRPM_L = rampRPM(desiredRPM_L, targetRPM_L, dt);
    desiredRPM_R = rampRPM(desiredRPM_R, targetRPM_R, dt);

    // Read encoder counts
    long countL = encoderL.getCount();
    long countR = encoderR.getCount();

    double rawRPM_L = ((countL - lastCountL) / COUNTS_PER_REV) * 60.0 / dt;
    double rawRPM_R = ((countR - lastCountR) / COUNTS_PER_REV) * 60.0 / dt;

    lastCountL = countL;
    lastCountR = countR;

    // Low-pass filter on measured RPM
    filteredRPM_L = (LPF_ALPHA * rawRPM_L) + ((1.0 - LPF_ALPHA) * filteredRPM_L);
    filteredRPM_R = (LPF_ALPHA * rawRPM_R) + ((1.0 - LPF_ALPHA) * filteredRPM_R);

    // Compute PID output
    double pwmL = computePID(desiredRPM_L, filteredRPM_L, integralL, lastErrorL, dt);
    double pwmR = computePID(desiredRPM_R, filteredRPM_R, integralR, lastErrorR, dt);

    // Drive motors
    setMotor(L_PWM_PIN, L_DIR_PIN, pwmL, desiredRPM_L);
    setMotor(R_PWM_PIN, R_DIR_PIN, pwmR, desiredRPM_R);
  }

  // ---- IMU DATA STREAMING (every 10ms = 100Hz) ----
  if (now - lastStreamTime >= IMU_STREAM_MS) {
    lastStreamTime = now;
    if (imu_online) {
      // Snapshot volatile values (single read each — atomic on 32-bit ESP32)
      float p = imu_pitch;
      float g = imu_gyro_y;
      float y = imu_yaw;
      // 4 decimal places ≈ 0.006° resolution, plenty for MPC
      Serial.printf("I,%.4f,%.4f,%.4f\n", p, g, y);
    }
    
    // Always send wheel odometry
    Serial.printf("O,%ld,%ld,%.2f,%.2f\n", lastCountL, lastCountR, filteredRPM_L, filteredRPM_R);
  }

  // ---- SERIAL COMMAND PARSING (Pi → ESP) ----
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');

    int commaIndex = input.indexOf(',');
    if (commaIndex > 0) {
      targetRPM_L = input.substring(0, commaIndex).toFloat();
      targetRPM_R = input.substring(commaIndex + 1).toFloat();
      lastCommandTime = millis();  // Reset timeout watchdog
    }
  }
}