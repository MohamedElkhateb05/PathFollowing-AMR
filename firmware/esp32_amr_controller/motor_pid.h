#pragma once
/**
 * Quadrature 4x Encoder Interrupts + Closed-Loop PID + Feedforward DC Motor Driver
 * Supports ESP32 Arduino Core 2.x and 3.x PWM APIs, and L298N / BTS7960 / TB6612 drivers.
 */
#include <Arduino.h>
#include <math.h>
#include "config.h"

// ---- Shared ISR encoder tick counters (4x quadrature via lookup table) ----
static volatile int32_t g_enc_left_ticks = 0;
static volatile int32_t g_enc_right_ticks = 0;
static volatile uint8_t g_enc_left_state = 0;
static volatile uint8_t g_enc_right_state = 0;
static portMUX_TYPE g_enc_mux = portMUX_INITIALIZER_UNLOCKED;

#ifdef DRAM_ATTR
static DRAM_ATTR const int8_t QDEC_TABLE[16] = {
#else
static const int8_t QDEC_TABLE[16] = {
#endif
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

void IRAM_ATTR isrEncLeft() {
  portENTER_CRITICAL_ISR(&g_enc_mux);
  uint8_t s = ((uint8_t)digitalRead(PIN_ENC_L_A) << 1) | (uint8_t)digitalRead(PIN_ENC_L_B);
  g_enc_left_ticks += QDEC_TABLE[(g_enc_left_state << 2) | s];
  g_enc_left_state = s;
  portEXIT_CRITICAL_ISR(&g_enc_mux);
}

void IRAM_ATTR isrEncRight() {
  portENTER_CRITICAL_ISR(&g_enc_mux);
  uint8_t s = ((uint8_t)digitalRead(PIN_ENC_R_A) << 1) | (uint8_t)digitalRead(PIN_ENC_R_B);
  g_enc_right_ticks += QDEC_TABLE[(g_enc_right_state << 2) | s];
  g_enc_right_state = s;
  portEXIT_CRITICAL_ISR(&g_enc_mux);
}

inline void encodersBegin() {
  // GPIO 34 & 35 are input-only with no internal pull-up; use INPUT (matches verified test sketch)
  pinMode(PIN_ENC_L_A, INPUT);
  pinMode(PIN_ENC_L_B, INPUT);
  pinMode(PIN_ENC_R_A, INPUT);
  pinMode(PIN_ENC_R_B, INPUT);

  g_enc_left_state  = ((uint8_t)digitalRead(PIN_ENC_L_A) << 1) | (uint8_t)digitalRead(PIN_ENC_L_B);
  g_enc_right_state = ((uint8_t)digitalRead(PIN_ENC_R_A) << 1) | (uint8_t)digitalRead(PIN_ENC_R_B);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrEncLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrEncLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrEncRight, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrEncRight, CHANGE);
}

inline void encodersReset() {
  portENTER_CRITICAL(&g_enc_mux);
  g_enc_left_ticks = 0;
  g_enc_right_ticks = 0;
  portEXIT_CRITICAL(&g_enc_mux);
}

inline void encodersReadRad(float &left_rad, float &right_rad) {
  portENTER_CRITICAL(&g_enc_mux);
  int32_t tl = g_enc_left_ticks;
  int32_t tr = g_enc_right_ticks;
  portEXIT_CRITICAL(&g_enc_mux);
  constexpr float TWO_PI_F = 6.28318530718f;
  left_rad  = (float)(LEFT_ENC_SIGN  * tl) * (TWO_PI_F / TICKS_PER_WHEEL_REV);
  right_rad = (float)(RIGHT_ENC_SIGN * tr) * (TWO_PI_F / TICKS_PER_WHEEL_REV);
}

// ---- ESP32 Arduino Core 2.x / 3.x compatible PWM helper ----
inline void pwmSetupPin(uint8_t pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcAttach(pin, PWM_FREQ_HZ, PWM_RES_BITS);
#else
  ledcSetup(ch, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(pin, ch);
#endif
}

inline void pwmWritePin(uint8_t pin, uint8_t ch, uint32_t duty) {
  if (duty > PWM_MAX_DUTY) duty = PWM_MAX_DUTY;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

// ---- Single Motor Channel (Hardware Output + Velocity PID) ----
class MotorChannel {
public:
  MotorChannel(uint8_t pin_pwm, uint8_t pin_in1, uint8_t pin_in2,
               uint8_t ch_a, uint8_t ch_b, int8_t sign)
      : pin_pwm_(pin_pwm), pin_in1_(pin_in1), pin_in2_(pin_in2),
        ch_a_(ch_a), ch_b_(ch_b), sign_(sign) {}

  void begin() {
#if MOTOR_DRIVER_TYPE == DRIVER_BTS7960
    pwmSetupPin(pin_pwm_, ch_a_);
    pwmSetupPin(pin_in1_, ch_b_);
#else
    pinMode(pin_in1_, OUTPUT);
    pinMode(pin_in2_, OUTPUT);
    pwmSetupPin(pin_pwm_, ch_a_);
#endif
    stop();
  }

  void resetPid() {
    integral_ = 0.0f;
    prev_err_ = 0.0f;
  }

  void stop() {
    resetPid();
    driveNormalized(0.0f);
  }

  // Closed-loop PID + Feedforward given target [rad/s] and Kalman-filtered velocity [rad/s]
  void updateSpeed(float target_rad_s, float measured_rad_s, float dt) {
    if (fabsf(target_rad_s) < 0.05f) {
      stop();
      return;
    }
    target_rad_s = constrain(target_rad_s, -MAX_WHEEL_RAD_S, MAX_WHEEL_RAD_S);
    float err = target_rad_s - measured_rad_s;
    float i_lim = PID_I_CLAMP / fmaxf((float)PID_KI, 1e-4f);
    integral_ = constrain(integral_ + err * dt, -i_lim, i_lim);
    float deriv = (dt > 1e-5f) ? ((err - prev_err_) / dt) : 0.0f;
    prev_err_ = err;

    float u = PID_KFF * target_rad_s + PID_KP * err + PID_KI * integral_ + PID_KD * deriv;

    // Deadband compensation in direction of requested motion
    if (fabsf(u) > 0.01f && fabsf(u) < MOTOR_MIN_PWM_DEADBAND) {
      u = (u > 0.0f) ? MOTOR_MIN_PWM_DEADBAND : -MOTOR_MIN_PWM_DEADBAND;
    }
    driveNormalized(constrain(u, -1.0f, 1.0f));
  }

  void driveNormalized(float u) {
    float cmd = (float)sign_ * constrain(u, -1.0f, 1.0f);
    uint32_t duty = (uint32_t)(fabsf(cmd) * (float)PWM_MAX_DUTY);

#if MOTOR_DRIVER_TYPE == DRIVER_BTS7960
    if (cmd >= 0.0f) {
      pwmWritePin(pin_pwm_, ch_a_, duty);
      pwmWritePin(pin_in1_, ch_b_, 0);
    } else {
      pwmWritePin(pin_pwm_, ch_a_, 0);
      pwmWritePin(pin_in1_, ch_b_, duty);
    }
#else
    if (duty == 0) {
      digitalWrite(pin_in1_, LOW);
      digitalWrite(pin_in2_, LOW);
      pwmWritePin(pin_pwm_, ch_a_, 0);
    } else if (cmd > 0.0f) {
      digitalWrite(pin_in1_, HIGH);
      digitalWrite(pin_in2_, LOW);
      pwmWritePin(pin_pwm_, ch_a_, duty);
    } else {
      digitalWrite(pin_in1_, LOW);
      digitalWrite(pin_in2_, HIGH);
      pwmWritePin(pin_pwm_, ch_a_, duty);
    }
#endif
  }

private:
  uint8_t pin_pwm_, pin_in1_, pin_in2_;
  uint8_t ch_a_, ch_b_;
  int8_t sign_;
  float integral_ = 0.0f;
  float prev_err_ = 0.0f;
};
