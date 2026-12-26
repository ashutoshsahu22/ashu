/*
 * ============================================================================
 *  SentinelDrone (#SD-01) — ESP32-S3 Reference Flight Controller Firmware
 * ============================================================================
 *  Matches the SentinelDrone 2D Simulator architecture:
 *    - GPS-Denied Stabilization (MPU6050 IMU + VL53L1X ToF + PMW3901 Flow hook)
 *    - 2D LiDAR Obstacle Clearance (UART1 parser hook)
 *    - Camera Motion Detection Alert + Pulsed Piezo Buzzer (UART2)
 *    - Autonomous Battery Monitoring (<20% -> RTH -> LAND -> CHARGE -> PATROL)
 *    - Built-in Wi-Fi AP + HTTP/JSON IoT Control API (Auto / Manual / RTH)
 *
 *  SAFETY WARNING:
 *    REMOVE ALL PROPELLERS during bench testing, wiring checks, and PID tuning!
 *    Verify motor numbering, spin direction, gyro signs, and failsafes first.
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// ------------------------- 1. PIN DEFINITIONS -------------------------------
// Safe ESP32-S3 DevKitC-1 pins (no USB, flash/PSRAM, or strapping conflicts)
#define PIN_BAT_ADC     1   // ADC1_CH0: 100k / 22k divider from 3S LiPo
#define PIN_DOCK_ADC    2   // ADC1_CH1: 100k / 22k divider from dock pogo pins

#define PIN_MOTOR_1     4   // Front-Right (CCW)
#define PIN_MOTOR_2     5   // Rear-Right  (CW)
#define PIN_MOTOR_3     6   // Rear-Left   (CCW)
#define PIN_MOTOR_4     7   // Front-Left  (CW)

#define PIN_I2C_SDA     8   // MPU6050 (0x68) + VL53L1X ToF (0x29)
#define PIN_I2C_SCL     9

#define PIN_FLOW_CS     10  // PMW3901 Optical Flow (SPI)
#define PIN_FLOW_MOSI   11
#define PIN_FLOW_SCK    12
#define PIN_FLOW_MISO   13

#define PIN_BUZZER      14  // NPN 2N2222 driver -> 5V active piezo buzzer
#define PIN_CAM_TX      15  // UART2 TX -> ESP32-CAM RX
#define PIN_CAM_RX      16  // UART2 RX <- ESP32-CAM TX
#define PIN_LIDAR_TX    17  // UART1 TX -> RPLIDAR RX
#define PIN_LIDAR_RX    18  // UART1 RX <- RPLIDAR TX
#define PIN_STATUS_LED  21  // Onboard / external status LED

// ------------------------- 2. CONFIG & CONSTANTS ----------------------------
const char* AP_SSID = "SentinelDrone-SD01";
const char* AP_PASS = "sentinel1234";

// Control loop timing
constexpr uint32_t LOOP_PERIOD_US = 4000;   // 250 Hz flight control loop
constexpr uint32_t SLOW_TASK_MS   = 50;     // 20 Hz telemetry, battery, FSM

// PWM config for standard Brushless ESCs (1000-2000 us at 400 Hz)
constexpr uint32_t ESC_PWM_FREQ   = 400;
constexpr uint8_t  ESC_PWM_BITS   = 14;     // 16384 steps -> ~0.15 us resolution
constexpr int      ESC_MIN_US     = 1000;   // Disarmed / idle
constexpr int      ESC_IDLE_US    = 1080;   // Armed minimum spin
constexpr int      ESC_MAX_US     = 2000;   // Full throttle

// Battery 3S LiPo scaling (R1 = 100k, R2 = 22k -> ratio = 122/22 = 5.5455)
constexpr float VDIV_RATIO        = (100.0f + 22.0f) / 22.0f;
constexpr float BAT_EMPTY_V       = 9.9f;   // 3.3 V/cell (0%)
constexpr float BAT_FULL_V        = 12.6f;  // 4.2 V/cell (100%)
constexpr float BAT_LOW_PCT       = 20.0f;  // Auto-RTH threshold (<20%)
constexpr float DOCK_DETECT_V     = 10.2f;  // Voltage threshold on dock pins

// Target flight parameters (start VERY gentle for indoor testing!)
constexpr float TARGET_HOVER_ALT_M = 0.80f;
constexpr float MAX_TILT_DEG       = 18.0f;
constexpr float MIN_CLEARANCE_M    = 0.85f;

// MPU6050 I2C address & registers
constexpr uint8_t MPU6050_ADDR     = 0x68;
constexpr uint8_t MPU_PWR_MGMT_1   = 0x6B;
constexpr uint8_t MPU_CONFIG       = 0x1A;
constexpr uint8_t MPU_GYRO_CONFIG  = 0x1B;
constexpr uint8_t MPU_ACCEL_CONFIG = 0x1C;
constexpr uint8_t MPU_ACCEL_XOUT_H = 0x3B;

// ------------------------- 3. PID GAINS (TUNE CAREFULLY!) -------------------
struct PID {
  float kp, ki, kd;
  float integral = 0.0f;
  float prevErr  = 0.0f;
  float iLimit   = 150.0f;

  void reset() {
    integral = 0.0f;
    prevErr = 0.0f;
  }

  float update(float target, float actual, float dt) {
    float err = target - actual;
    integral = constrain(integral + err * dt, -iLimit, iLimit);
    float deriv = (err - prevErr) / dt;
    prevErr = err;
    return kp * err + ki * integral + kd * deriv;
  }
};

// Conservative starter gains (in PWM microseconds) — tune on a tethered rig!
PID pidRoll  = { 2.4f, 0.05f, 0.9f, 0, 0, 120.0f };
PID pidPitch = { 2.4f, 0.05f, 0.9f, 0, 0, 120.0f };
PID pidYaw   = { 2.0f, 0.03f, 0.1f, 0, 0, 100.0f };
PID pidAlt   = { 180.0f, 25.0f, 75.0f, 0, 0, 180.0f };

// ------------------------- 4. STATE MACHINE & TELEMETRY ---------------------
enum FlightState {
  STATE_DISARMED = 0,
  STATE_PATROL,
  STATE_MANUAL,
  STATE_RETURNING,
  STATE_LANDING,
  STATE_CHARGING,
  STATE_TAKEOFF
};

const char* stateToString(FlightState s) {
  switch (s) {
    case STATE_DISARMED:  return "DISARMED";
    case STATE_PATROL:    return "PATROL";
    case STATE_MANUAL:    return "MANUAL";
    case STATE_RETURNING: return "RETURNING";
    case STATE_LANDING:   return "LANDING";
    case STATE_CHARGING:  return "CHARGING";
    case STATE_TAKEOFF:   return "TAKEOFF";
    default:              return "UNKNOWN";
  }
}

struct Telemetry {
  FlightState state   = STATE_DISARMED;
  bool armed          = false;
  bool imuOk          = false;
  bool lowBatLatched  = false;
  bool motionAlert    = false;
  bool docked         = false;
  uint32_t alertUntil = 0;
  char alertZone[20]  = "NONE";

  // Attitude (degrees, deg/s)
  float roll          = 0.0f;
  float pitch         = 0.0f;
  float gyroX         = 0.0f;
  float gyroY         = 0.0f;
  float gyroZ         = 0.0f;

  // Sensors
  float altM          = 0.0f;   // From downward VL53L1X ToF
  float lidarMinM     = 5.0f;   // From UART1 2D LiDAR parser
  float flowVx        = 0.0f;   // From PMW3901 Optical Flow
  float flowVy        = 0.0f;

  // Power
  float batVoltage    = 12.2f;
  float batPercent    = 90.0f;
  float dockVoltage   = 0.0f;

  // Manual stick commands (updated via Wi-Fi /manual endpoint)
  float cmdRollDeg    = 0.0f;
  float cmdPitchDeg   = 0.0f;
  float cmdYawRate    = 0.0f;
  float cmdThrottle   = 0.0f;   // 0.0 to 1.0
  uint32_t lastCmdMs  = 0;

  // Motor outputs (us)
  int m1 = ESC_MIN_US, m2 = ESC_MIN_US, m3 = ESC_MIN_US, m4 = ESC_MIN_US;
} tel;

float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;
WebServer server(80);
HardwareSerial LidarSerial(1);
HardwareSerial CamSerial(2);

uint32_t lastLoopUs  = 0;
uint32_t lastSlowMs  = 0;
uint32_t lastBuzzMs  = 0;
bool buzzerOn        = false;

// ------------------------- 5. ESC PWM HELPERS -------------------------------
void writeEscUs(uint8_t pin, int us) {
  us = constrain(us, ESC_MIN_US, ESC_MAX_US);
  const float periodUs = 1000000.0f / ESC_PWM_FREQ;
  uint32_t duty = (uint32_t)((us / periodUs) * ((1UL << ESC_PWM_BITS) - 1));
  ledcWrite(pin, duty);
}

void writeAllMotors(int m1, int m2, int m3, int m4) {
  tel.m1 = m1; tel.m2 = m2; tel.m3 = m3; tel.m4 = m4;
  writeEscUs(PIN_MOTOR_1, m1);
  writeEscUs(PIN_MOTOR_2, m2);
  writeEscUs(PIN_MOTOR_3, m3);
  writeEscUs(PIN_MOTOR_4, m4);
}

void stopAllMotors() {
  pidRoll.reset();
  pidPitch.reset();
  pidYaw.reset();
  pidAlt.reset();
  writeAllMotors(ESC_MIN_US, ESC_MIN_US, ESC_MIN_US, ESC_MIN_US);
}

void initESCs() {
  const uint8_t pins[4] = { PIN_MOTOR_1, PIN_MOTOR_2, PIN_MOTOR_3, PIN_MOTOR_4 };
  for (uint8_t p : pins) {
    // ESP32 Arduino Core 3.x API (for 2.x use ledcSetup + ledcAttachPin)
    ledcAttach(p, ESC_PWM_FREQ, ESC_PWM_BITS);
  }
  stopAllMotors();
}

// ------------------------- 6. MPU6050 IMU DRIVER ----------------------------
bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool initMPU6050() {
  if (!writeReg(MPU6050_ADDR, MPU_PWR_MGMT_1, 0x00)) return false; // Wake up
  delay(50);
  writeReg(MPU6050_ADDR, MPU_CONFIG, 0x03);       // ~44 Hz DLPF (reduces motor noise)
  writeReg(MPU6050_ADDR, MPU_GYRO_CONFIG, 0x08);  // ±500 deg/s (65.5 LSB/deg/s)
  writeReg(MPU6050_ADDR, MPU_ACCEL_CONFIG, 0x08); // ±4 g       (8192 LSB/g)
  return true;
}

bool readRawIMU(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU6050_ADDR, (uint8_t)14) != 14) return false;

  int16_t rawAx = (Wire.read() << 8) | Wire.read();
  int16_t rawAy = (Wire.read() << 8) | Wire.read();
  int16_t rawAz = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Skip temperature
  int16_t rawGx = (Wire.read() << 8) | Wire.read();
  int16_t rawGy = (Wire.read() << 8) | Wire.read();
  int16_t rawGz = (Wire.read() << 8) | Wire.read();

  ax = rawAx / 8192.0f;
  ay = rawAy / 8192.0f;
  az = rawAz / 8192.0f;
  gx = (rawGx / 65.5f) - gyroBiasX;
  gy = (rawGy / 65.5f) - gyroBiasY;
  gz = (rawGz / 65.5f) - gyroBiasZ;
  return true;
}

void calibrateGyro() {
  const int samples = 400;
  float sx = 0, sy = 0, sz = 0;
  float ax, ay, az, gx, gy, gz;
  int ok = 0;
  for (int i = 0; i < samples; i++) {
    if (readRawIMU(ax, ay, az, gx, gy, gz)) {
      sx += gx; sy += gy; sz += gz;
      ok++;
    }
    delay(3);
  }
  if (ok > 0) {
    gyroBiasX = sx / ok;
    gyroBiasY = sy / ok;
    gyroBiasZ = sz / ok;
  }
}

void updateAttitude(float dt) {
  float ax, ay, az, gx, gy, gz;
  if (!readRawIMU(ax, ay, az, gx, gy, gz)) return;

  tel.gyroX = gx; tel.gyroY = gy; tel.gyroZ = gz;

  // Accelerometer angles (deg)
  float accRoll  = atan2f(ay, az) * 57.29578f;
  float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;

  // Complementary filter (98% gyro, 2% accel)
  constexpr float ALPHA = 0.98f;
  tel.roll  = ALPHA * (tel.roll + gx * dt)  + (1.0f - ALPHA) * accRoll;
  tel.pitch = ALPHA * (tel.pitch + gy * dt) + (1.0f - ALPHA) * accPitch;
}

// ------------------------- 7. BATTERY & DOCK SENSING ------------------------
float readAdcVoltage(uint8_t pin) {
  // Use ESP32 factory-calibrated millivolts reading
  uint32_t mv = analogReadMilliVolts(pin);
  return (mv / 1000.0f) * VDIV_RATIO;
}

void updateBatteryAndDock() {
  float vBat = readAdcVoltage(PIN_BAT_ADC);
  float vDoc = readAdcVoltage(PIN_DOCK_ADC);

  // Exponential smoothing to reject motor current spikes
  tel.batVoltage  = tel.batVoltage * 0.90f + vBat * 0.10f;
  tel.dockVoltage = tel.dockVoltage * 0.85f + vDoc * 0.15f;

  float pct = ((tel.batVoltage - BAT_EMPTY_V) / (BAT_FULL_V - BAT_EMPTY_V)) * 100.0f;
  tel.batPercent = constrain(pct, 0.0f, 100.0f);
  tel.docked = (tel.dockVoltage >= DOCK_DETECT_V);
}

// ------------------------- 8. SENSOR PARSERS (HOOKS) ------------------------
// UART2 receives newline-terminated alerts from ESP32-CAM, e.g.:
//   MOTION:ATRIUM\n
void pollCameraAlerts() {
  static String buf;
  while (CamSerial.available()) {
    char c = (char)CamSerial.read();
    if (c == '\n') {
      buf.trim();
      if (buf.startsWith("MOTION:")) {
        String zone = buf.substring(7);
        zone.toCharArray(tel.alertZone, sizeof(tel.alertZone));
        tel.motionAlert = true;
        tel.alertUntil = millis() + 3000;
        Serial.printf("[ALERT] Motion detected in %s\n", tel.alertZone);
      }
      buf = "";
    } else if (buf.length() < 48) {
      buf += c;
    }
  }
  if (tel.motionAlert && millis() > tel.alertUntil) {
    tel.motionAlert = false;
  }
}

// UART1 placeholder: replace with official RPLIDAR packet parser (or TFmini/ToF)
// Expects simple text "MIN:<meters>\n" when testing with a companion bridge.
void pollLidarClearance() {
  static String buf;
  while (LidarSerial.available()) {
    char c = (char)LidarSerial.read();
    if (c == '\n') {
      buf.trim();
      if (buf.startsWith("MIN:")) {
        float d = buf.substring(4).toFloat();
        if (d > 0.05f && d < 12.0f) tel.lidarMinM = d;
      }
      buf = "";
    } else if (buf.length() < 32) {
      buf += c;
    }
  }
}

// ------------------------- 9. BUZZER & STATUS LED ---------------------------
void updateBuzzerAndLed(uint32_t nowMs) {
  if (tel.motionAlert) {
    // Non-blocking pulsed alarm (matches simulator piezo pattern)
    if (nowMs - lastBuzzMs >= 200) {
      lastBuzzMs = nowMs;
      buzzerOn = !buzzerOn;
      digitalWrite(PIN_BUZZER, buzzerOn ? HIGH : LOW);
      digitalWrite(PIN_STATUS_LED, buzzerOn ? HIGH : LOW);
    }
  } else {
    buzzerOn = false;
    digitalWrite(PIN_BUZZER, LOW);
    // Heartbeat LED pattern by state
    bool led = (tel.state == STATE_CHARGING) ? ((nowMs / 600) % 2 == 0)
             : (tel.armed)                   ? true
                                             : ((nowMs / 1000) % 2 == 0);
    digitalWrite(PIN_STATUS_LED, led ? HIGH : LOW);
  }
}

// ------------------------- 10. AUTONOMOUS STATE MACHINE ---------------------
void updateStateMachine() {
  // Autonomous Low-Battery Failsafe (<20%) -> Return to Dock
  if (tel.armed && tel.batPercent < BAT_LOW_PCT &&
      !tel.lowBatLatched && tel.state != STATE_RETURNING &&
      tel.state != STATE_LANDING && tel.state != STATE_CHARGING) {
    tel.lowBatLatched = true;
    tel.state = STATE_RETURNING;
    Serial.println("[FSM] Battery < 20%! Switching to RETURNING.");
  }

  switch (tel.state) {
    case STATE_CHARGING:
      tel.armed = false;
      stopAllMotors();
      if (tel.batPercent >= 99.0f) {
        tel.lowBatLatched = false;
        tel.armed = true;
        tel.state = STATE_TAKEOFF;
        Serial.println("[FSM] Battery 100%! Launching to resume patrol.");
      }
      break;

    case STATE_LANDING:
      // Gently reduce altitude target until docked or near ground
      if (tel.docked || tel.altM < 0.08f) {
        tel.armed = false;
        stopAllMotors();
        tel.state = STATE_CHARGING;
        Serial.println("[FSM] Landed on dock. CHARGING...");
      }
      break;

    case STATE_TAKEOFF:
      if (tel.altM >= TARGET_HOVER_ALT_M - 0.1f) {
        tel.state = STATE_PATROL;
        Serial.println("[FSM] Hover reached. Resuming AUTO PATROL.");
      }
      break;

    case STATE_MANUAL:
      // Manual command timeout failsafe (1.5 s with no Wi-Fi command -> hover)
      if (millis() - tel.lastCmdMs > 1500) {
        tel.cmdRollDeg = 0.0f;
        tel.cmdPitchDeg = 0.0f;
        tel.cmdYawRate = 0.0f;
      }
      break;

    default:
      break;
  }
}

// ------------------------- 11. X-QUAD MOTOR MIXER ---------------------------
void runFlightController(float dt) {
  if (!tel.armed || !tel.imuOk || tel.state == STATE_DISARMED || tel.state == STATE_CHARGING) {
    stopAllMotors();
    return;
  }

  // Determine target setpoints based on FSM mode
  float targetRoll  = 0.0f;
  float targetPitch = 0.0f;
  float targetYaw   = 0.0f;
  int   baseThrUs   = 1380; // Nominal hover throttle — calibrate for your airframe!

  if (tel.state == STATE_MANUAL) {
    targetRoll  = constrain(tel.cmdRollDeg,  -MAX_TILT_DEG, MAX_TILT_DEG);
    targetPitch = constrain(tel.cmdPitchDeg, -MAX_TILT_DEG, MAX_TILT_DEG);
    targetYaw   = constrain(tel.cmdYawRate,  -90.0f, 90.0f);
    baseThrUs   = ESC_IDLE_US + (int)(constrain(tel.cmdThrottle, 0.0f, 1.0f) * 720.0f);
  } else {
    // Altitude hold using downward VL53L1X ToF
    float targetAlt = (tel.state == STATE_LANDING) ? 0.0f : TARGET_HOVER_ALT_M;
    baseThrUs += (int)pidAlt.update(targetAlt, tel.altM, dt);

    // Simple obstacle backoff bias from 2D LiDAR clearance
    if (tel.lidarMinM < MIN_CLEARANCE_M) {
      targetPitch = -6.0f; // Gentle brake/retreat angle
    }
    // Plug Optical Flow (PMW3901) velocity hold & dock IR/vision beacon homing here
  }

  baseThrUs = constrain(baseThrUs, ESC_IDLE_US, 1800);

  // Attitude stabilization PID outputs (microseconds)
  float rollOut  = pidRoll.update(targetRoll,   tel.roll,  dt);
  float pitchOut = pidPitch.update(targetPitch, tel.pitch, dt);
  float yawOut   = pidYaw.update(targetYaw,     tel.gyroZ, dt);

  // Standard X-Quadcopter Mixer (MPU6050: +roll = right down, +pitch = nose up):
  //   M1 = Front-Right (CCW)   M4 = Front-Left (CW)
  //   M2 = Rear-Right  (CW)    M3 = Rear-Left  (CCW)
  //   Verify all 3 axis signs with PROPS OFF before any flight!
  int m1 = baseThrUs - rollOut + pitchOut + yawOut;
  int m2 = baseThrUs - rollOut - pitchOut - yawOut;
  int m3 = baseThrUs + rollOut - pitchOut + yawOut;
  int m4 = baseThrUs + rollOut + pitchOut - yawOut;

  // Hard tilt safety cutoff (>55 deg flips -> disarm immediately)
  if (fabsf(tel.roll) > 55.0f || fabsf(tel.pitch) > 55.0f) {
    tel.armed = false;
    tel.state = STATE_DISARMED;
    stopAllMotors();
    Serial.println("[SAFETY] Excessive tilt detected! Disarmed.");
    return;
  }

  writeAllMotors(m1, m2, m3, m4);
}

// ------------------------- 12. WI-FI IoT CONTROL API ------------------------
void setupWebApi() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("[Wi-Fi] AP ready at http://");
  Serial.println(WiFi.softAPIP());

  server.on("/status", HTTP_GET, []() {
    char json[360];
    snprintf(json, sizeof(json),
      "{\"state\":\"%s\",\"armed\":%s,\"bat_v\":%.2f,\"bat_pct\":%.1f,"
      "\"docked\":%s,\"roll\":%.1f,\"pitch\":%.1f,\"alt_m\":%.2f,"
      "\"lidar_min_m\":%.2f,\"alert\":%s,\"zone\":\"%s\"}",
      stateToString(tel.state),
      tel.armed ? "true" : "false",
      tel.batVoltage,
      tel.batPercent,
      tel.docked ? "true" : "false",
      tel.roll,
      tel.pitch,
      tel.altM,
      tel.lidarMinM,
      tel.motionAlert ? "true" : "false",
      tel.alertZone
    );
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "application/json", json);
  });

  server.on("/arm", HTTP_GET, []() {
    bool v = server.arg("v") == "1";
    if (v && tel.imuOk) {
      tel.armed = true;
      tel.state = STATE_MANUAL;
      tel.lastCmdMs = millis();
      Serial.println("[API] ARMED");
    } else {
      tel.armed = false;
      tel.state = STATE_DISARMED;
      stopAllMotors();
      Serial.println("[API] DISARMED");
    }
    server.send(200, "text/plain", tel.armed ? "ARMED" : "DISARMED");
  });

  server.on("/mode", HTTP_GET, []() {
    String m = server.arg("m");
    if (m == "auto") {
      tel.state = tel.armed ? STATE_PATROL : STATE_DISARMED;
    } else if (m == "manual") {
      tel.state = tel.armed ? STATE_MANUAL : STATE_DISARMED;
      tel.lastCmdMs = millis();
    }
    server.send(200, "text/plain", stateToString(tel.state));
  });

  server.on("/rth", HTTP_GET, []() {
    if (tel.armed) {
      tel.state = STATE_RETURNING;
      Serial.println("[API] Return to Charge requested");
    }
    server.send(200, "text/plain", stateToString(tel.state));
  });

  server.on("/manual", HTTP_GET, []() {
    if (server.hasArg("roll"))  tel.cmdRollDeg  = server.arg("roll").toFloat();
    if (server.hasArg("pitch")) tel.cmdPitchDeg = server.arg("pitch").toFloat();
    if (server.hasArg("yaw"))   tel.cmdYawRate  = server.arg("yaw").toFloat();
    if (server.hasArg("thr"))   tel.cmdThrottle = server.arg("thr").toFloat();
    tel.lastCmdMs = millis();
    server.send(200, "text/plain", "OK");
  });

  server.begin();
}

// ------------------------- 13. SETUP & MAIN LOOP ----------------------------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== SentinelDrone #SD-01 Booting ===");

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  initESCs();

  // Initialize I2C for MPU6050 (+ attach VL53L1X library on same bus)
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  tel.imuOk = initMPU6050();
  if (tel.imuOk) {
    Serial.println("[IMU] MPU6050 online. Calibrating gyro (keep drone still)...");
    calibrateGyro();
    Serial.println("[IMU] Calibration complete.");
  } else {
    Serial.println("[IMU] ERROR: MPU6050 not found! Flight locked out.");
  }

  // Initialize sensor UARTs
  LidarSerial.begin(115200, SERIAL_8N1, PIN_LIDAR_RX, PIN_LIDAR_TX);
  CamSerial.begin(115200, SERIAL_8N1, PIN_CAM_RX, PIN_CAM_TX);

  analogReadResolution(12);
  updateBatteryAndDock();
  setupWebApi();

  lastLoopUs = micros();
  lastSlowMs = millis();
}

void loop() {
  uint32_t nowUs = micros();
  uint32_t nowMs = millis();

  // 250 Hz real-time attitude & flight control loop
  if (nowUs - lastLoopUs >= LOOP_PERIOD_US) {
    float dt = (nowUs - lastLoopUs) / 1000000.0f;
    lastLoopUs = nowUs;

    if (tel.imuOk) updateAttitude(dt);
    runFlightController(dt);
  }

  // 20 Hz slower tasks (battery, FSM, sensor parsing, HTTP)
  if (nowMs - lastSlowMs >= SLOW_TASK_MS) {
    lastSlowMs = nowMs;
    updateBatteryAndDock();
    updateStateMachine();
    // TODO: Update tel.altM from VL53L1X library and tel.flowVx/Vy from PMW3901 SPI
    server.handleClient();
  }

  pollCameraAlerts();
  pollLidarClearance();
  updateBuzzerAndLed(nowMs);
}
