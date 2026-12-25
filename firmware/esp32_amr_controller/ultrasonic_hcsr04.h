#pragma once
/**
 * 100% Non-Blocking Interrupt-Driven Dual HC-SR04 Ultrasonic Driver
 *
 * Fires Left and Right sensors ALTERNATELY every ULTRASONIC_PERIOD_MS so there is
 * zero acoustic crosstalk and zero blocking of the 100 Hz motor PID / Kalman loop.
 */
#include <Arduino.h>
#include "config.h"
#include "kalman_filters.h"

struct EchoChannel {
  volatile uint32_t rise_us = 0;
  volatile uint32_t pulse_us = 0;
  volatile bool ready = false;
  uint32_t trig_us = 0;
  bool waiting = false;
};

static EchoChannel g_us_left_ch;
static EchoChannel g_us_right_ch;

void IRAM_ATTR isrUsLeft() {
  uint32_t now = micros();
  if (digitalRead(PIN_US_L_ECHO) == HIGH) {
    g_us_left_ch.rise_us = now;
  } else if (g_us_left_ch.rise_us != 0) {
    g_us_left_ch.pulse_us = now - g_us_left_ch.rise_us;
    g_us_left_ch.ready = true;
    g_us_left_ch.rise_us = 0;
  }
}

void IRAM_ATTR isrUsRight() {
  uint32_t now = micros();
  if (digitalRead(PIN_US_R_ECHO) == HIGH) {
    g_us_right_ch.rise_us = now;
  } else if (g_us_right_ch.rise_us != 0) {
    g_us_right_ch.pulse_us = now - g_us_right_ch.rise_us;
    g_us_right_ch.ready = true;
    g_us_right_ch.rise_us = 0;
  }
}

class DualUltrasonic {
public:
  RangeKalmanFilter kf_left;
  RangeKalmanFilter kf_right;

  void begin() {
    pinMode(PIN_US_L_TRIG, OUTPUT);
    pinMode(PIN_US_R_TRIG, OUTPUT);
    digitalWrite(PIN_US_L_TRIG, LOW);
    digitalWrite(PIN_US_R_TRIG, LOW);

    pinMode(PIN_US_L_ECHO, INPUT_PULLDOWN);
    pinMode(PIN_US_R_ECHO, INPUT_PULLDOWN);
    attachInterrupt(digitalPinToInterrupt(PIN_US_L_ECHO), isrUsLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_US_R_ECHO), isrUsRight, CHANGE);

    kf_left.reset();
    kf_right.reset();
    last_ping_ms_ = millis();
  }

  void tick() {
    // Harvest any completed echo or expired timeout without blocking
    processChannel(g_us_left_ch, kf_left);
    processChannel(g_us_right_ch, kf_right);

    uint32_t now_ms = millis();
    if (now_ms - last_ping_ms_ >= ULTRASONIC_PERIOD_MS) {
      last_ping_ms_ = now_ms;
      if (ping_left_next_) {
        trigger(PIN_US_L_TRIG, g_us_left_ch);
      } else {
        trigger(PIN_US_R_TRIG, g_us_right_ch);
      }
      ping_left_next_ = !ping_left_next_;
    }
  }

private:
  uint32_t last_ping_ms_ = 0;
  bool ping_left_next_ = true;

  void trigger(uint8_t trig_pin, EchoChannel &ch) {
    noInterrupts();
    ch.ready = false;
    ch.rise_us = 0;
    interrupts();
    ch.waiting = true;
    ch.trig_us = micros();

    digitalWrite(trig_pin, LOW);
    delayMicroseconds(2);
    digitalWrite(trig_pin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trig_pin, LOW);
  }

  void processChannel(EchoChannel &ch, RangeKalmanFilter &kf) {
    if (!ch.waiting) return;
    if (ch.ready) {
      noInterrupts();
      uint32_t dt_us = ch.pulse_us;
      ch.ready = false;
      interrupts();
      ch.waiting = false;

      // Speed of sound ~343 m/s -> 0.0001715 m/us round-trip
      float dist_m = (float)dt_us * 0.0001715f;
      bool valid = (dist_m >= US_MIN_RANGE_M && dist_m <= US_MAX_RANGE_M);
      kf.update(dist_m, valid);
    } else if ((uint32_t)(micros() - ch.trig_us) > US_TIMEOUT_US) {
      ch.waiting = false;
      kf.update(-1.0f, false);  // No echo within range -> clear (+inf)
    }
  }
};
