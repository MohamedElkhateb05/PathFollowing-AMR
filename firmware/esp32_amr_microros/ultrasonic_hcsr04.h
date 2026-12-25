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
  volatile uint32_t trig_us = 0;
  volatile bool waiting = false;
  volatile bool ready = false;
};

static EchoChannel g_us_left_ch;
static EchoChannel g_us_right_ch;
static portMUX_TYPE g_us_mux = portMUX_INITIALIZER_UNLOCKED;

static inline void IRAM_ATTR handleEchoIsr(EchoChannel &ch, uint8_t echo_pin) {
  uint32_t now = micros();
  int level = digitalRead(echo_pin);
  portENTER_CRITICAL_ISR(&g_us_mux);
  if (!ch.waiting || ch.ready) {
    portEXIT_CRITICAL_ISR(&g_us_mux);
    return;
  }
  if (level == HIGH) {
    // Ignore trigger crosstalk (< 150 us) and never overwrite an active echo start time
    if (ch.rise_us == 0 && (uint32_t)(now - ch.trig_us) >= 150UL) {
      ch.rise_us = now;
    }
  } else if (ch.rise_us != 0) {
    uint32_t dt = now - ch.rise_us;
    ch.rise_us = 0;
    // Reject sub-115 us (< ~2 cm) motor EMI spikes so they never abort a real echo
    if (dt >= 115UL) {
      ch.pulse_us = dt;
      ch.ready = true;
    }
  }
  portEXIT_CRITICAL_ISR(&g_us_mux);
}

void IRAM_ATTR isrUsLeft() {
  handleEchoIsr(g_us_left_ch, PIN_US_L_ECHO);
}

void IRAM_ATTR isrUsRight() {
  handleEchoIsr(g_us_right_ch, PIN_US_R_ECHO);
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
        trigger(PIN_US_L_TRIG, PIN_US_L_ECHO, g_us_left_ch, isrUsLeft);
      } else {
        trigger(PIN_US_R_TRIG, PIN_US_R_ECHO, g_us_right_ch, isrUsRight);
      }
      ping_left_next_ = !ping_left_next_;
    }
  }

private:
  uint32_t last_ping_ms_ = 0;
  bool ping_left_next_ = true;

  void trigger(uint8_t trig_pin, uint8_t echo_pin, EchoChannel &ch, void (*isr)()) {
    // Recover HC-SR04 clones whose ECHO pin locks HIGH past their normal 38 ms cycle
    if (digitalRead(echo_pin) == HIGH) {
      detachInterrupt(digitalPinToInterrupt(echo_pin));
      pinMode(echo_pin, OUTPUT);
      digitalWrite(echo_pin, LOW);
      delayMicroseconds(500);
      pinMode(echo_pin, INPUT_PULLDOWN);
      attachInterrupt(digitalPinToInterrupt(echo_pin), isr, CHANGE);
    }

    portENTER_CRITICAL(&g_us_mux);
    ch.ready = false;
    ch.rise_us = 0;
    ch.trig_us = micros();
    ch.waiting = true;
    portEXIT_CRITICAL(&g_us_mux);

    digitalWrite(trig_pin, LOW);
    delayMicroseconds(2);
    digitalWrite(trig_pin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trig_pin, LOW);
  }

  void processChannel(EchoChannel &ch, RangeKalmanFilter &kf) {
    portENTER_CRITICAL(&g_us_mux);
    bool waiting = ch.waiting;
    bool ready = ch.ready;
    uint32_t dt_us = ch.pulse_us;
    uint32_t trig_us = ch.trig_us;
    if (ready) {
      ch.ready = false;
      ch.waiting = false;
    }
    portEXIT_CRITICAL(&g_us_mux);

    if (!waiting) return;
    if (ready) {
      // Speed of sound ~343 m/s -> 0.0001715 m/us round-trip
      float dist_m = (float)dt_us * 0.0001715f;
      if (dist_m < US_MIN_RANGE_M) {
        return;  // Sub-2 cm EMI glitch: ignore without counting as clear sky (+inf)
      }
      bool valid = (dist_m <= US_MAX_RANGE_M);
      kf.update(dist_m, valid);
    } else if ((uint32_t)(micros() - trig_us) > US_TIMEOUT_US) {
      portENTER_CRITICAL(&g_us_mux);
      ch.waiting = false;
      ch.rise_us = 0;
      portEXIT_CRITICAL(&g_us_mux);
      kf.update(-1.0f, false);  // No echo within range -> clear streak
    }
  }
};
