#pragma once
/**
 * MCT443s AMR Low-Level ESP32 Configuration
 *
 * Edit ONLY this file to match your physical wiring, motor driver, wheel radius,
 * encoder CPR, and PID tuning.
 */

// ==================== Serial Link to Raspberry Pi ====================
#define SERIAL_BAUD             115200
#define CMD_WATCHDOG_MS         300     // Cut motors if Pi is silent > 300 ms
#define CONTROL_LOOP_HZ         100     // 10 ms deterministic PID + Kalman loop
#define TELEMETRY_HZ            50      // 20 ms telemetry packets to Pi
#define ULTRASONIC_PERIOD_MS    30      // Alternate L/R ping every 30 ms (~16.6 Hz per sensor)

// ==================== Motor Driver Selection =========================
// Choose ONE: DRIVER_L298N (default), DRIVER_BTS7960, DRIVER_TB6612
#define DRIVER_L298N            1
#define DRIVER_BTS7960          2
#define DRIVER_TB6612           3
#define MOTOR_DRIVER_TYPE       DRIVER_L298N

// Left DC Motor Pins (verified from user hardware test)
#define PIN_L_PWM               19      // L298N ENA (LE)
#define PIN_L_IN1               26      // L298N IN1 (L1)
#define PIN_L_IN2               25      // L298N IN2 (L2)

// Right DC Motor Pins (verified by user: IN3=4, IN4=27, ENB=18)
#define PIN_R_PWM               18      // L298N ENB (RE)
#define PIN_R_IN1               4       // L298N IN3 (R1)
#define PIN_R_IN2               27      // L298N IN4 (R2)

#define PWM_FREQ_HZ             1000    // 1 kHz matches Arduino analogWrite for reliable L298N torque
#define PWM_RES_BITS            8       // 0..255 PWM duty
#define PWM_MAX_DUTY            ((1 << PWM_RES_BITS) - 1)

// Verified electrical polarity: right motor reversed (-1)
#define LEFT_MOTOR_SIGN         1
#define RIGHT_MOTOR_SIGN        1

// ==================== Quadrature Encoders (4x) =======================
// Verified from user hardware test: Left = 34/35 (input-only), Right = 32/33
#define PIN_ENC_L_A             34
#define PIN_ENC_L_B             35
#define PIN_ENC_R_A             32
#define PIN_ENC_R_B             33

// Verified from live run (odom_x went -2.20 m driving forward -> both encoders count negative forward)
#define LEFT_ENC_SIGN           -1
#define RIGHT_ENC_SIGN          -1

// Total quadrature counts per ONE FULL WHEEL REVOLUTION (after gearbox!).
// Example: 11 PPR motor hall encoder * 4x decoding * 30:1 gearbox = 1320.0f.
// Measure experimentally by rotating one wheel exactly 10 turns and dividing delta_ticks by 10!
#define TICKS_PER_WHEEL_REV     1320.0f

// ==================== Robot Mechanical Geometry ======================
// Must match amr_description/config/geometry_hardware.yaml!
#define WHEEL_RADIUS_M          0.0325f // [m] measure by rolling 5 m / total wheel radians
#define WHEEL_TRACK_M           0.3240f // [m] tire center-to-center (35 cm overall - 2.6 cm tire); MEASURE!

// ==================== Motor Velocity PID + Feedforward ===============
// Input: wheel angular velocity [rad/s]; Output: normalized PWM [-1.0, +1.0]
#define MAX_WHEEL_RAD_S         25.0f   // Physical no-load/safe wheel speed cap [rad/s]
#define PID_KFF                 0.042f  // Feedforward: ~1.0 / max_wheel_rad_s
#define PID_KP                  0.065f  // Proportional gain
#define PID_KI                  0.180f  // Integral gain
#define PID_KD                  0.002f  // Derivative gain
#define PID_I_CLAMP             0.45f   // Integral anti-windup clamp
#define MOTOR_MIN_PWM_DEADBAND  0.28f   // Minimum normalized duty for L298N + gearbox stiction

// ==================== IMU (MPU6050 / MPU6500 / MPU9250) ==============
#define PIN_I2C_SDA             21
#define PIN_I2C_SCL             22
#define MPU_I2C_ADDR            0x68    // Auto-probes 0x68 and 0x69
#define IMU_Z_SIGN              1.0f    // +Z up -> CCW positive (verified from user test)
#define IMU_BOOT_CAL_SAMPLES    300     // ~1.5 s standstill gyro-bias calibration on boot

// ==================== Dual HC-SR04 Ultrasonic Sensors ================
// IMPORTANT: HC-SR04 ECHO outputs 5V! Use a 1kOhm (series) + 2kOhm (to GND)
// voltage divider to bring ECHO down to 3.3V before connecting to GPIO 16 / 17!
#define PIN_US_L_TRIG           16
#define PIN_US_L_ECHO           13
#define PIN_US_R_TRIG           23
#define PIN_US_R_ECHO           17
#define US_MIN_RANGE_M          0.02f
#define US_MAX_RANGE_M          2.00f
#define US_TIMEOUT_US           14000UL // ~2.4 m max wait before declaring clear (+inf)

// ==================== Kalman Filter Tuning ===========================
// 1. Wheel encoder [theta, omega] Kalman filter
#define KF_WHEEL_Q_POS          1e-5f
#define KF_WHEEL_Q_VEL          1.5e-1f // Process noise on wheel acceleration (higher = faster response)
#define KF_WHEEL_R_POS          2.5e-4f // Encoder quantization variance [rad^2]

// 2. IMU heading [psi, gyro_bias] Kalman filter
//    Converted directly from validated 15-min ImuValidation.ino MPU6500 measurements
//    (deg -> rad factor c = pi/180, c^2 = 3.046e-4):
//      - Measured gyro Z SD  = 0.0436 deg/s -> 0.00076 rad/s
//      - BIAS_Q = 9.0e-6 (deg/s)^2/s        -> 2.74e-9 (rad/s)^2/s
//      - BIAS_R = 4.0e-4 (deg/s)^2 per 0.5s -> 6.1e-6 (rad/s)^2 per 100 Hz ZUPT sample
//      - KF_Q_ANGLE = 5.6e-4 deg^2/s (+ vibration margin) -> 2.0e-6 rad^2/s
#define KF_HDG_Q_PSI            2.0e-6f // Gyro angle random walk [rad^2/s]
#define KF_HDG_Q_BIAS           2.74e-9f // Validated MPU6500 bias random walk [(rad/s)^2/s]
#define KF_HDG_R_ZUPT           6.1e-6f // Standstill ZUPT bias variance [(rad/s)^2]
#define KF_HDG_R_ENC_YAW        3.5e-2f // Encoder yaw variance (trusts MPU6500 short-term!)
#define KF_GYRO_Q               2.5e-5f // 1D gyro rate KF process noise (~12 ms low-lag response)
#define KF_GYRO_R               6.0e-6f // 1D gyro rate KF measurement noise (from 0.044 deg/s SD)

// 3. Ultrasonic 1D Kalman filter
#define KF_US_Q                 0.008f
#define KF_US_R                 0.015f
#define KF_US_JUMP_GATE_M       0.25f   // Confirm sudden obstacle appearance/clearance quickly

// ==================== Status LED =====================================
#define PIN_STATUS_LED          2
