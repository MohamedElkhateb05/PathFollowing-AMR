#pragma once
/**
 * Self-contained MPU6050 / MPU6500 / MPU9250 I2C driver using only Arduino Wire.h.
 * Zero external library dependencies!
 */
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "config.h"

class ImuMpu6050 {
public:
  bool ok = false;
  float ax = 0.0f, ay = 0.0f, az = 9.80665f;  // [m/s^2]
  float gz = 0.0f;                            // Raw z angular velocity [rad/s]
  float boot_gz_bias = 0.0f;                  // Measured standstill bias [rad/s]

  bool begin() {
    // Retry up to 10 times on cold boot (MPU6500 I2C lines can need a few retries right after power-on)
    uint8_t who = 0xFF;
    bool found = false;
    for (int attempt = 0; attempt < 10 && !found; ++attempt) {
      Wire.end();
      pinMode(PIN_I2C_SDA, INPUT_PULLUP);
      pinMode(PIN_I2C_SCL, INPUT_PULLUP);
      delay(5);
      Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000);
      Wire.setTimeOut(20);
      delay(30);

      for (uint8_t a = 0x68; a <= 0x69; ++a) {
        addr_ = a;
        who = readReg(0x75);
        if (who == 0x68 || who == 0x70 || who == 0x71 || who == 0x73) {
          found = true;
          break;
        }
      }
      if (!found) delay(100);
    }
    if (!found) {
      ok = false;
      return false;
    }

    // Soft reset, then wake with PLL X-gyro clock (matches ImuValidation.ino)
    writeReg(0x6B, 0x80);
    delay(100);
    writeReg(0x6B, 0x01);
    delay(50);
    writeReg(0x6C, 0x00);  // All accel + gyro axes enabled
    // DLPF = 41 Hz, Sample rate = 1 kHz / (1 + 4) = 200 Hz
    writeReg(0x1A, 0x03);
    writeReg(0x19, 0x04);
    // Gyro: +-500 deg/s (65.5 LSB/(deg/s)), Accel: +-2g (16384 LSB/g)
    writeReg(0x1B, 0x08);
    writeReg(0x1C, 0x00);
    // MPU6500 accel DLPF (~41 Hz)
    if (who == 0x70) {
      writeReg(0x1D, 0x03);
    }

    // Try 400 kHz I2C; fall back to 100 kHz if any read glitches (matches ImuValidation.ino)
    Wire.setClock(400000);
    for (int i = 0; i < 30; ++i) {
      if (readReg(0x75) != who) {
        Wire.setClock(100000);
        break;
      }
    }

    ok = true;
    calibrateBootBias();
    return true;
  }

  void calibrateBootBias() {
    if (!ok) return;
    double sum = 0.0;
    int valid = 0;
    for (int i = 0; i < IMU_BOOT_CAL_SAMPLES; ++i) {
      if (read()) {
        sum += (double)gz;
        valid++;
      }
      delay(5);
    }
    boot_gz_bias = (valid > 0) ? (float)(sum / valid) : 0.0f;
  }

  bool read() {
    if (!ok) return false;
    Wire.beginTransmission(addr_);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) {
      return false;
    }
    if (Wire.requestFrom((int)addr_, 14) != 14) {
      return false;
    }
    uint8_t buf[14];
    for (int i = 0; i < 14; ++i) {
      buf[i] = (uint8_t)Wire.read();
    }
    int16_t raw_ax = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
    int16_t raw_ay = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
    int16_t raw_az = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
    // buf[6..7]=temp, buf[8..9]=gx, buf[10..11]=gy (unused)
    int16_t raw_gz = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);

    constexpr float ACC_SCALE = 9.80665f / 16384.0f;  // +-2g (VAL_ACCEL_CONFIG = 0x00)
    constexpr float GYRO_SCALE = (3.1415926535f / 180.0f) / 65.5f;  // +-500 deg/s

    ax = raw_ax * ACC_SCALE;
    ay = raw_ay * ACC_SCALE;
    az = raw_az * ACC_SCALE;
    gz = IMU_Z_SIGN * (raw_gz * GYRO_SCALE);
    return true;
  }

private:
  uint8_t addr_ = MPU_I2C_ADDR;

  void writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr_);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
  }

  uint8_t readReg(uint8_t reg) {
    Wire.beginTransmission(addr_);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return 0xFF;
    if (Wire.requestFrom((int)addr_, 1) != 1) return 0xFF;
    return (uint8_t)Wire.read();
  }
};
