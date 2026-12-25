#pragma once
/**
 * Low-level Kalman Filters for ESP32:
 *   1. WheelKalmanFilter   : 2-state [theta, omega] filter on wheel encoders (smooth velocity for PID).
 *   2. HeadingKalmanFilter : 2-state [psi, gyro_bias] filter fusing MPU6050 gyro with encoder yaw
 *                            plus 1D Kalman smoothing on gyro z rate.
 *   3. RangeKalmanFilter   : 1D Kalman filter with outlier rejection & fast step reset for HC-SR04.
 */
#include <math.h>
#include "config.h"

// ---------------------------------------------------------------------------
// 1. 2-State Constant-Velocity Wheel Encoder Kalman Filter: x = [theta, omega]^T
// ---------------------------------------------------------------------------
class WheelKalmanFilter {
public:
  float theta = 0.0f;  // Estimated wheel angle [rad]
  float omega = 0.0f;  // Estimated wheel angular velocity [rad/s]

  void reset(float init_theta = 0.0f) {
    theta = init_theta;
    omega = 0.0f;
    P00_ = 1e-3f; P01_ = 0.0f;
    P10_ = 0.0f;  P11_ = 1.0f;
  }

  void update(float measured_theta, float dt) {
    if (dt <= 1e-5f) return;

    // Predict: x^- = F x,  F = [[1, dt], [0, 1]]
    theta += omega * dt;

    float p00 = P00_ + dt * (P10_ + P01_) + dt * dt * P11_ + KF_WHEEL_Q_POS;
    float p01 = P01_ + dt * P11_;
    float p10 = P10_ + dt * P11_;
    float p11 = P11_ + KF_WHEEL_Q_VEL * dt;

    // Update: z = measured_theta,  H = [1, 0]
    float y = measured_theta - theta;
    float S = p00 + KF_WHEEL_R_POS;
    float K0 = p00 / S;
    float K1 = p10 / S;

    theta += K0 * y;
    omega += K1 * y;

    P00_ = (1.0f - K0) * p00;
    P01_ = (1.0f - K0) * p01;
    P10_ = p10 - K1 * p00;
    P11_ = p11 - K1 * p01;
  }

private:
  float P00_ = 1e-3f, P01_ = 0.0f;
  float P10_ = 0.0f,  P11_ = 1.0f;
};

// ---------------------------------------------------------------------------
// 2. 2-State Heading & Gyro-Bias Kalman Filter: x = [psi, gyro_bias]^T
//    + 1D Kalman rate filter on gyro z
// ---------------------------------------------------------------------------
class HeadingKalmanFilter {
public:
  float psi = 0.0f;          // Estimated heading [rad]
  float bias = 0.0f;         // Estimated gyro z bias [rad/s]
  float rate_filtered = 0.0f;// Kalman-filtered, bias-compensated yaw rate [rad/s]

  void reset(float initial_bias = 0.0f) {
    psi = 0.0f;
    bias = initial_bias;
    rate_filtered = 0.0f;
    P00_ = 1e-3f; P01_ = 0.0f;
    P10_ = 0.0f;  P11_ = 1e-3f;
    P_rate_ = 0.1f;
  }

  void predictFromGyro(float raw_gyro_z, float dt) {
    if (dt <= 1e-5f) return;

    // Bias-compensated yaw rate + 1D Kalman smoothing on gyro rate
    float unb_rate = raw_gyro_z - bias;
    float p_r = P_rate_ + KF_GYRO_Q;
    float k_r = p_r / (p_r + KF_GYRO_R);
    rate_filtered += k_r * (unb_rate - rate_filtered);
    P_rate_ = (1.0f - k_r) * p_r;

    // 2-state prediction: psi^- = psi + (g - bias)*dt, bias^- = bias
    psi += unb_rate * dt;

    // F = [[1, -dt], [0, 1]]
    float p00 = P00_ - dt * (P10_ + P01_) + dt * dt * P11_ + KF_HDG_Q_PSI * dt;
    float p01 = P01_ - dt * P11_;
    float p10 = P10_ - dt * P11_;
    float p11 = P11_ + KF_HDG_Q_BIAS * dt;

    P00_ = p00; P01_ = p01;
    P10_ = p10; P11_ = p11;
  }

  // Fuse encoder-integrated heading (H = [1, 0])
  void updateWithEncoderYaw(float enc_yaw) {
    float y = enc_yaw - psi;
    float S = P00_ + KF_HDG_R_ENC_YAW;
    float K0 = P00_ / S;
    float K1 = P10_ / S;

    psi  += K0 * y;
    bias += K1 * y;

    float p00 = P00_, p01 = P01_, p10 = P10_, p11 = P11_;
    P00_ = (1.0f - K0) * p00;
    P01_ = (1.0f - K0) * p01;
    P10_ = p10 - K1 * p00;
    P11_ = p11 - K1 * p01;
  }

  // Standstill Zero-Velocity Update (ZUPT): when wheels are stationary, raw_gyro_z ≈ bias
  // Uses validated BIAS_Q / BIAS_R converted to rad/s from ImuValidation.ino.
  void updateStandstill(float raw_gyro_z, float dt = 0.01f) {
    P11_ += KF_HDG_Q_BIAS * dt;
    float y = raw_gyro_z - bias;
    float S = P11_ + KF_HDG_R_ZUPT;
    float K1 = P11_ / S;
    bias += K1 * y;
    P11_ *= (1.0f - K1);
    rate_filtered = 0.0f;
  }

private:
  float P00_ = 1e-3f, P01_ = 0.0f;
  float P10_ = 0.0f,  P11_ = 1e-3f;
  float P_rate_ = 0.1f;
};

// ---------------------------------------------------------------------------
// 3. 1D Ultrasonic Range Kalman Filter with Outlier Rejection & Fast Step Reset
// ---------------------------------------------------------------------------
class RangeKalmanFilter {
public:
  // Wire convention: >=0 valid [m], -1.0 clear (+inf), -2.0 invalid (NaN)
  float value = -1.0f;

  void reset() {
    value = -1.0f;
    initialized_ = false;
    P_ = 0.1f;
    clear_streak_ = 0;
    jump_streak_ = 0;
  }

  void update(float raw_range_m, bool valid_echo) {
    if (!valid_echo) {
      jump_streak_ = 0;
      clear_streak_++;
      if (clear_streak_ >= 4) {
        initialized_ = false;
        value = -1.0f;  // Confirmed clear after 4 consecutive misses (~240 ms) -> ROS +inf
      }
      return;
    }

    clear_streak_ = 0;
    if (!initialized_) {
      value = raw_range_m;
      P_ = KF_US_R;
      initialized_ = true;
      jump_streak_ = 0;
      return;
    }

    // Outlier gate: ignore 1-ping noise spikes, but re-anchor on 2 consistent step readings
    if (fabsf(raw_range_m - value) > KF_US_JUMP_GATE_M) {
      jump_streak_++;
      if (jump_streak_ >= 2) {
        value = raw_range_m;
        P_ = KF_US_R;
        jump_streak_ = 0;
      }
      return;
    }
    jump_streak_ = 0;

    // Standard 1D Kalman update
    float p_pred = P_ + KF_US_Q;
    float K = p_pred / (p_pred + KF_US_R);
    value += K * (raw_range_m - value);
    P_ = (1.0f - K) * p_pred;
  }

private:
  bool initialized_ = false;
  float P_ = 0.1f;
  int clear_streak_ = 0;
  int jump_streak_ = 0;
};
