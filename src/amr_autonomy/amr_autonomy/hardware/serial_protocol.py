"""Line-based XOR-checksummed serial protocol shared by Raspberry Pi ROS 2 and ESP32 firmware.

Pi -> ESP32:
  CMD,<left_rad_s>,<right_rad_s>,<enable:0|1>*XX\\n
  STOP*XX\\n
  RST*XX\\n

ESP32 -> Pi:
  TEL,<t_ms>,<ql_rad>,<qr_rad>,<wl_rad_s>,<wr_rad_s>,<gz_rad_s>,<yaw_rad>,<ax>,<ay>,<az>,<us_l_m>,<us_r_m>,<flags>*XX\\n
  where ultrasonic values are:
    >= 0.0 : valid Kalman-filtered range in metres
    -1.0   : clear / no echo (maps to +inf in sensor_msgs/Range)
    -2.0   : sensor error / invalid (maps to NaN in sensor_msgs/Range)
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

FLAG_IMU_OK = 1 << 0
FLAG_MOTORS_ENABLED = 1 << 1
FLAG_WATCHDOG_TRIPPED = 1 << 2


def xor_checksum(payload: str) -> int:
    cs = 0
    for b in payload.encode('ascii', errors='ignore'):
        cs ^= b
    return cs & 0xFF


def frame_message(payload: str) -> str:
    return f'{payload}*{xor_checksum(payload):02X}\n'


def encode_wheel_cmd(left_rad_s: float, right_rad_s: float, enable: bool) -> str:
    en = 1 if enable else 0
    return frame_message(f'CMD,{left_rad_s:.4f},{right_rad_s:.4f},{en}')


def encode_stop_cmd() -> str:
    return frame_message('STOP')


def encode_reset_cmd() -> str:
    return frame_message('RST')


def decode_ultrasonic_value(raw: float) -> float:
    """Map ESP32 wire sentinel values to ROS sensor_msgs/Range convention."""
    if raw <= -1.5:
        return math.nan
    if raw < 0.0:
        return math.inf
    return float(raw)


@dataclass
class Esp32Telemetry:
    t_ms: int
    left_pos_rad: float
    right_pos_rad: float
    left_vel_rad_s: float
    right_vel_rad_s: float
    gyro_z_rad_s: float
    yaw_kf_rad: float
    accel_x: float
    accel_y: float
    accel_z: float
    us_left_m: float
    us_right_m: float
    flags: int

    @property
    def imu_ok(self) -> bool:
        return bool(self.flags & FLAG_IMU_OK)

    @property
    def motors_enabled(self) -> bool:
        return bool(self.flags & FLAG_MOTORS_ENABLED)

    @property
    def watchdog_tripped(self) -> bool:
        return bool(self.flags & FLAG_WATCHDOG_TRIPPED)


def parse_telemetry_line(line: str) -> Optional[Esp32Telemetry]:
    """Parse and checksum-verify one `TEL,...*XX` line from the ESP32. Returns None if invalid."""
    s = line.strip()
    if not s or '*' not in s:
        return None
    payload, _, cs_hex = s.rpartition('*')
    if len(cs_hex) != 2:
        return None
    try:
        expected = int(cs_hex, 16)
    except ValueError:
        return None
    if xor_checksum(payload) != expected:
        return None
    parts = payload.split(',')
    if len(parts) != 14 or parts[0] != 'TEL':
        return None
    try:
        return Esp32Telemetry(
            t_ms=int(parts[1]),
            left_pos_rad=float(parts[2]),
            right_pos_rad=float(parts[3]),
            left_vel_rad_s=float(parts[4]),
            right_vel_rad_s=float(parts[5]),
            gyro_z_rad_s=float(parts[6]),
            yaw_kf_rad=float(parts[7]),
            accel_x=float(parts[8]),
            accel_y=float(parts[9]),
            accel_z=float(parts[10]),
            us_left_m=decode_ultrasonic_value(float(parts[11])),
            us_right_m=decode_ultrasonic_value(float(parts[12])),
            flags=int(parts[13]),
        )
    except ValueError:
        return None
