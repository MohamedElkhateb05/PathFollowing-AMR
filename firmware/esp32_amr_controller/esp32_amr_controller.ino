/**
 * MCT443s Autonomous Mobile Robot — Low-Level ESP32 Controller Firmware
 *
 * Responsibilities on ESP32 (real-time low-level layer):
 *   - 4x quadrature wheel encoders + 2-state [theta, omega] Kalman filter per wheel
 *   - MPU6050/MPU9250 IMU + 2-state [psi, gyro_bias] Kalman filter fused with encoders
 *   - Dual alternating non-blocking HC-SR04 ultrasonics + 1D Kalman filters
 *   - 100 Hz closed-loop PID + Feedforward DC motor velocity control
 *   - 300 ms hardware safety watchdog (stops motors if Raspberry Pi stops sending CMD)
 *   - 50 Hz XOR-checksummed serial telemetry (TEL,...*XX) <-> Raspberry Pi ROS 2
 *
 * Open this folder in Arduino IDE (select "ESP32 Dev Module") or build with PlatformIO.
 * No third-party Arduino libraries are required!
 */
#include <Arduino.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "kalman_filters.h"
#include "imu_mpu6050.h"
#include "motor_pid.h"
#include "ultrasonic_hcsr04.h"

static MotorChannel g_motor_left(PIN_L_PWM, PIN_L_IN1, PIN_L_IN2, 0, 1, LEFT_MOTOR_SIGN);
static MotorChannel g_motor_right(PIN_R_PWM, PIN_R_IN1, PIN_R_IN2, 2, 3, RIGHT_MOTOR_SIGN);
static WheelKalmanFilter g_kf_left;
static WheelKalmanFilter g_kf_right;
static HeadingKalmanFilter g_kf_heading;
static ImuMpu6050 g_imu;
static DualUltrasonic g_ultrasonic;

static float g_target_wl = 0.0f;
static float g_target_wr = 0.0f;
static bool g_motors_enabled = false;
static bool g_watchdog_tripped = true;
static uint32_t g_last_cmd_ms = 0;

static float g_prev_enc_l = 0.0f;
static float g_prev_enc_r = 0.0f;
static float g_enc_yaw = 0.0f;

static uint32_t g_last_ctrl_us = 0;
static uint32_t g_last_tel_ms = 0;
static uint32_t g_last_led_ms = 0;

static char g_rx_buf[128];
static size_t g_rx_len = 0;

// ---- NMEA-style XOR checksum ----
static uint8_t computeChecksum(const char *s, size_t len) {
  uint8_t cs = 0;
  for (size_t i = 0; i < len; ++i) {
    cs ^= (uint8_t)s[i];
  }
  return cs;
}

static bool verifyChecksum(const char *line, size_t &payload_len) {
  const char *star = strrchr(line, '*');
  if (!star || strlen(star) < 3) return false;
  payload_len = (size_t)(star - line);
  uint8_t expected = (uint8_t)strtoul(star + 1, nullptr, 16);
  return computeChecksum(line, payload_len) == expected;
}

static void handleSerialLine(char *line) {
  size_t plen = 0;
  if (!verifyChecksum(line, plen)) {
    return;
  }
  line[plen] = '\0';

  if (strncmp(line, "CMD,", 4) == 0) {
    float wl = 0.0f, wr = 0.0f;
    int en = 0;
    if (sscanf(line + 4, "%f,%f,%d", &wl, &wr, &en) == 3) {
      g_target_wl = constrain(wl, -MAX_WHEEL_RAD_S, MAX_WHEEL_RAD_S);
      g_target_wr = constrain(wr, -MAX_WHEEL_RAD_S, MAX_WHEEL_RAD_S);
      g_motors_enabled = (en != 0);
      g_watchdog_tripped = false;
      g_last_cmd_ms = millis();
      if (!g_motors_enabled) {
        g_motor_left.stop();
        g_motor_right.stop();
      }
    }
  } else if (strcmp(line, "STOP") == 0) {
    g_target_wl = 0.0f;
    g_target_wr = 0.0f;
    g_motors_enabled = false;
    g_motor_left.stop();
    g_motor_right.stop();
  } else if (strcmp(line, "RST") == 0) {
    encodersReset();
    g_prev_enc_l = 0.0f;
    g_prev_enc_r = 0.0f;
    g_enc_yaw = 0.0f;
    g_kf_left.reset(0.0f);
    g_kf_right.reset(0.0f);
    g_kf_heading.reset(g_imu.boot_gz_bias);
    Serial.println("INFO,Encoders and heading Kalman filter reset");
  }
}

static void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      g_rx_buf[g_rx_len] = '\0';
      if (g_rx_len > 0) {
        handleSerialLine(g_rx_buf);
      }
      g_rx_len = 0;
    } else if (g_rx_len < sizeof(g_rx_buf) - 1) {
      g_rx_buf[g_rx_len++] = c;
    } else {
      g_rx_len = 0;  // Overflow: discard partial line
    }
  }
}

static void publishTelemetry() {
  uint8_t flags = 0;
  if (g_imu.ok) flags |= (1 << 0);
  if (g_motors_enabled && !g_watchdog_tripped) flags |= (1 << 1);
  if (g_watchdog_tripped) flags |= (1 << 2);

  char payload[180];
  int n = snprintf(
      payload, sizeof(payload),
      "TEL,%lu,%.5f,%.5f,%.4f,%.4f,%.5f,%.5f,%.3f,%.3f,%.3f,%.4f,%.4f,%u",
      (unsigned long)millis(),
      g_kf_left.theta,
      g_kf_right.theta,
      g_kf_left.omega,
      g_kf_right.omega,
      g_kf_heading.rate_filtered,
      g_kf_heading.psi,
      g_imu.ax,
      g_imu.ay,
      g_imu.az,
      g_ultrasonic.kf_left.value,
      g_ultrasonic.kf_right.value,
      (unsigned)flags);
  if (n > 0 && n < (int)sizeof(payload)) {
    uint8_t cs = computeChecksum(payload, (size_t)n);
    Serial.printf("%s*%02X\n", payload, cs);
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, HIGH);

  g_motor_left.begin();
  g_motor_right.begin();
  encodersBegin();
  g_ultrasonic.begin();

  bool imu_ready = g_imu.begin();
  g_kf_left.reset(0.0f);
  g_kf_right.reset(0.0f);
  g_kf_heading.reset(g_imu.boot_gz_bias);

  g_last_ctrl_us = micros();
  g_last_tel_ms = millis();
  g_last_cmd_ms = millis();

  Serial.printf("INFO,ESP32 AMR ready | imu=%s bias_gz=%.5f rad/s\n",
                imu_ready ? "OK" : "MISSING", g_imu.boot_gz_bias);
  digitalWrite(PIN_STATUS_LED, LOW);
}

void loop() {
  pollSerial();
  g_ultrasonic.tick();

  // ---- 100 Hz deterministic Kalman + Motor PID loop ----
  uint32_t now_us = micros();
  constexpr uint32_t CTRL_DT_US = 1000000UL / CONTROL_LOOP_HZ;
  if ((uint32_t)(now_us - g_last_ctrl_us) >= CTRL_DT_US) {
    float dt = (float)(now_us - g_last_ctrl_us) * 1e-6f;
    g_last_ctrl_us = now_us;

    // 1. Read quadrature encoders & update wheel Kalman filters
    float enc_l = 0.0f, enc_r = 0.0f;
    encodersReadRad(enc_l, enc_r);
    g_kf_left.update(enc_l, dt);
    g_kf_right.update(enc_r, dt);

    float dl = enc_l - g_prev_enc_l;
    float dr = enc_r - g_prev_enc_r;
    g_prev_enc_l = enc_l;
    g_prev_enc_r = enc_r;
    float dyaw_enc = (WHEEL_RADIUS_M * (dr - dl)) / WHEEL_TRACK_M;
    g_enc_yaw += dyaw_enc;

    // 2. Read IMU & update heading + gyro-bias Kalman filter
    // Standstill ZUPT requires: zero ticks, zero command, and gyro rate near current bias.
    bool cmd_zero = (!g_motors_enabled || g_watchdog_tripped) ||
                    (fabsf(g_target_wl) < 0.05f && fabsf(g_target_wr) < 0.05f);
    if (g_imu.read()) {
      bool still = (fabsf(dl) + fabsf(dr) < 1e-4f) && cmd_zero &&
                   (fabsf(g_imu.gz - g_kf_heading.bias) < 0.015f);
      if (still) {
        g_kf_heading.updateStandstill(g_imu.gz, dt);
      } else {
        g_kf_heading.predictFromGyro(g_imu.gz, dt);
        g_kf_heading.updateWithEncoderYaw(g_enc_yaw);
      }
    } else {
      // IMU missing fallback: track encoder yaw directly
      g_kf_heading.psi = g_enc_yaw;
      g_kf_heading.rate_filtered = (dt > 1e-5f) ? (dyaw_enc / dt) : 0.0f;
    }

    // 3. Hardware safety watchdog
    if ((uint32_t)(millis() - g_last_cmd_ms) > CMD_WATCHDOG_MS) {
      g_watchdog_tripped = true;
      g_motors_enabled = false;
      g_target_wl = 0.0f;
      g_target_wr = 0.0f;
    }

    // 4. Closed-loop PID motor control using Kalman-filtered wheel speeds
    if (g_motors_enabled && !g_watchdog_tripped) {
      g_motor_left.updateSpeed(g_target_wl, g_kf_left.omega, dt);
      g_motor_right.updateSpeed(g_target_wr, g_kf_right.omega, dt);
    } else {
      g_motor_left.stop();
      g_motor_right.stop();
    }
  }

  // ---- 50 Hz telemetry to Raspberry Pi ----
  uint32_t now_ms = millis();
  constexpr uint32_t TEL_DT_MS = 1000UL / TELEMETRY_HZ;
  if ((uint32_t)(now_ms - g_last_tel_ms) >= TEL_DT_MS) {
    g_last_tel_ms = now_ms;
    publishTelemetry();
  }

  // ---- LED heartbeat (fast blink when motors enabled, slow blink when idle/safe) ----
  static bool led_on = false;
  uint32_t blink_ms = (g_motors_enabled && !g_watchdog_tripped) ? 150UL : 750UL;
  if ((uint32_t)(now_ms - g_last_led_ms) >= blink_ms) {
    g_last_led_ms = now_ms;
    led_on = !led_on;
    digitalWrite(PIN_STATUS_LED, led_on ? HIGH : LOW);
  }
}
