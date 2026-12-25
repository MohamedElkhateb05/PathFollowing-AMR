"""ROS 2 <-> ESP32 USB-Serial hardware bridge node (runs on Raspberry Pi).

Subscribes (from base_driver):
  * /wheel_cmd/left   (std_msgs/Float64, rad/s)
  * /wheel_cmd/right  (std_msgs/Float64, rad/s)

Publishes (exact hardware.yaml contract for base_driver, obstacle_detector, behavior):
  * /joint_states       (sensor_msgs/JointState: left_wheel_joint, right_wheel_joint [rad, rad/s])
  * /imu/data           (sensor_msgs/Imu: Kalman-filtered yaw & gyro z, accel)
  * /ultrasonic/left    (sensor_msgs/Range: ULTRASOUND)
  * /ultrasonic/right   (sensor_msgs/Range: ULTRASOUND)
  * /esp32/diagnostics  (std_msgs/String: JSON link & firmware status)

Services:
  * ~/estop           (std_srvs/Trigger)
  * ~/clear_estop     (std_srvs/Trigger)
  * ~/reset_encoders  (std_srvs/Trigger)
"""
from __future__ import annotations

import glob
import json
import math
import threading
import time
from typing import Optional

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, Range
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

from amr_autonomy.hardware.serial_protocol import (
    Esp32Telemetry,
    FLAG_IMU_OK,
    FLAG_MOTORS_ENABLED,
    encode_reset_cmd,
    encode_stop_cmd,
    encode_wheel_cmd,
    parse_telemetry_line,
)

try:
    import serial
except ImportError:
    serial = None


def auto_detect_serial_port() -> Optional[str]:
    for pattern in ('/dev/serial/by-id/*', '/dev/ttyUSB*', '/dev/ttyACM*'):
        matches = sorted(glob.glob(pattern))
        if matches:
            return matches[0]
    return None


class Esp32BridgeNode(Node):
    def __init__(self):
        super().__init__('esp32_bridge_node')
        p = self.declare_parameter
        self.serial_port_cfg = str(p('serial_port', 'auto').value)
        self.baud_rate = int(p('baud_rate', 115200).value)
        self.cmd_rate_hz = max(10.0, float(p('cmd_rate_hz', 50.0).value))
        self.cmd_timeout_sec = float(p('cmd_timeout_sec', 0.25).value)
        self.reconnect_sec = float(p('reconnect_interval_sec', 2.0).value)

        self.left_joint = str(p('left_joint', 'left_wheel_joint').value)
        self.right_joint = str(p('right_joint', 'right_wheel_joint').value)
        self.imu_frame = str(p('imu_frame', 'imu_link').value)
        self.us_left_frame = str(p('us_left_frame', 'ultrasonic_left_link').value)
        self.us_right_frame = str(p('us_right_frame', 'ultrasonic_right_link').value)
        self.us_fov = float(p('us_fov', 0.42).value)
        self.us_min_range = float(p('us_min_range', 0.02).value)
        self.us_max_range = float(p('us_max_range', 2.0).value)

        self.mock_esp32 = bool(p('mock_esp32', False).value)
        self.mock_r = float(p('mock_wheel_radius', 0.0321).value)
        self.mock_b = float(p('mock_wheel_separation', 0.200).value)

        self.pub_joints = self.create_publisher(JointState, '/joint_states', qos_profile_sensor_data)
        self.pub_imu = self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
        self.pub_us_l = self.create_publisher(Range, '/ultrasonic/left', qos_profile_sensor_data)
        self.pub_us_r = self.create_publisher(Range, '/ultrasonic/right', qos_profile_sensor_data)
        self.pub_diag = self.create_publisher(String, '/esp32/diagnostics', 10)

        self.create_subscription(Float64, '/wheel_cmd/left', self._on_cmd_left, 10)
        self.create_subscription(Float64, '/wheel_cmd/right', self._on_cmd_right, 10)

        self.create_service(Trigger, '~/estop', self._srv_estop)
        self.create_service(Trigger, '~/clear_estop', self._srv_clear_estop)
        self.create_service(Trigger, '~/reset_encoders', self._srv_reset)

        self.cmd_l = 0.0
        self.cmd_r = 0.0
        self.t_cmd_l = -1e9
        self.t_cmd_r = -1e9
        self.estopped = False

        self.ser = None
        self.ser_lock = threading.Lock()
        self.active_port = ''
        self.running = True
        self.rx_ok = 0
        self.rx_bad = 0
        self.last_tel: Optional[Esp32Telemetry] = None
        self.last_rx_mono = -1e9

        # Mock ESP32 internal kinematics state (used only when mock_esp32:=true)
        self.mock_ql = 0.0
        self.mock_qr = 0.0
        self.mock_yaw = 0.0
        self.mock_t_prev = time.monotonic()

        if self.mock_esp32:
            self.get_logger().warn('esp32_bridge_node running in MOCK mode (no physical serial port).')
            self.create_timer(0.02, self._mock_tick)
        else:
            if serial is None:
                self.get_logger().error('pyserial is not installed! Install python3-serial.')
            else:
                self.reader_thread = threading.Thread(target=self._serial_reader_loop, daemon=True)
                self.reader_thread.start()

        self.create_timer(1.0 / self.cmd_rate_hz, self._send_cmd_tick)
        self.create_timer(0.5, self._publish_diagnostics)
        self.get_logger().info(
            f'esp32_bridge_node started: port={self.serial_port_cfg}, baud={self.baud_rate}, '
            f'mock={self.mock_esp32}'
        )

    def _on_cmd_left(self, msg: Float64):
        self.cmd_l = float(msg.data)
        self.t_cmd_l = time.monotonic()

    def _on_cmd_right(self, msg: Float64):
        self.cmd_r = float(msg.data)
        self.t_cmd_r = time.monotonic()

    def _srv_estop(self, _req, res):
        self.estopped = True
        self._write_serial(encode_stop_cmd())
        res.success, res.message = True, 'ESP32 E-STOP latched; motors stopped.'
        self.get_logger().warn(res.message)
        return res

    def _srv_clear_estop(self, _req, res):
        self.estopped = False
        res.success, res.message = True, 'ESP32 E-STOP cleared.'
        self.get_logger().info(res.message)
        return res

    def _srv_reset(self, _req, res):
        if self.mock_esp32:
            self.mock_ql = self.mock_qr = self.mock_yaw = 0.0
            res.success, res.message = True, 'Mock encoders & yaw reset.'
            return res
        ok = self._write_serial(encode_reset_cmd())
        res.success = ok
        res.message = 'Sent encoder/heading reset to ESP32.' if ok else 'ESP32 serial not connected.'
        return res

    def _write_serial(self, line: str) -> bool:
        with self.ser_lock:
            if self.ser is None or not self.ser.is_open:
                return False
            try:
                self.ser.write(line.encode('ascii'))
                return True
            except Exception as e:
                self.get_logger().warn(f'ESP32 serial write error: {e}', throttle_duration_sec=2.0)
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
                return False

    def _active_wheel_cmd(self) -> tuple[float, float, bool]:
        if self.estopped:
            return 0.0, 0.0, False
        now = time.monotonic()
        fresh = (now - self.t_cmd_l <= self.cmd_timeout_sec) and (now - self.t_cmd_r <= self.cmd_timeout_sec)
        if not fresh:
            return 0.0, 0.0, False
        return self.cmd_l, self.cmd_r, True

    def _send_cmd_tick(self):
        if self.mock_esp32:
            return
        wl, wr, en = self._active_wheel_cmd()
        self._write_serial(encode_wheel_cmd(wl, wr, en))

    def _serial_reader_loop(self):
        while self.running:
            if self.ser is None:
                port = (
                    auto_detect_serial_port()
                    if not self.serial_port_cfg or self.serial_port_cfg.lower() == 'auto'
                    else self.serial_port_cfg
                )
                if not port:
                    self.get_logger().warn(
                        'Waiting for ESP32 USB serial port (/dev/ttyUSB* or /dev/ttyACM*)...',
                        throttle_duration_sec=3.0,
                    )
                    time.sleep(self.reconnect_sec)
                    continue
                try:
                    s = serial.Serial(port, self.baud_rate, timeout=0.1)
                    time.sleep(0.2)
                    s.reset_input_buffer()
                    with self.ser_lock:
                        self.ser = s
                        self.active_port = port
                    self.get_logger().info(f'Connected to ESP32 on {port} @ {self.baud_rate} baud')
                except Exception as e:
                    self.get_logger().warn(f'Cannot open ESP32 serial {port}: {e}', throttle_duration_sec=3.0)
                    time.sleep(self.reconnect_sec)
                    continue

            try:
                raw = self.ser.readline()
            except Exception as e:
                self.get_logger().warn(f'ESP32 serial disconnected: {e}', throttle_duration_sec=2.0)
                with self.ser_lock:
                    try:
                        if self.ser is not None:
                            self.ser.close()
                    except Exception:
                        pass
                    self.ser = None
                time.sleep(self.reconnect_sec)
                continue

            if not raw:
                continue
            try:
                line = raw.decode('ascii', errors='ignore').strip()
            except Exception:
                continue
            if not line:
                continue
            if line.startswith('TEL,'):
                tel = parse_telemetry_line(line)
                if tel is not None:
                    self.rx_ok += 1
                    self.last_tel = tel
                    self.last_rx_mono = time.monotonic()
                    self._publish_telemetry(tel)
                else:
                    self.rx_bad += 1
            elif line.startswith('INFO,'):
                self.get_logger().info(f'[ESP32] {line[5:]}')

    def _mock_tick(self):
        now = time.monotonic()
        dt = max(1e-4, min(0.1, now - self.mock_t_prev))
        self.mock_t_prev = now
        wl, wr, en = self._active_wheel_cmd()
        if not en:
            wl = wr = 0.0
        self.mock_ql += wl * dt
        self.mock_qr += wr * dt
        gz = self.mock_r * (wr - wl) / max(self.mock_b, 1e-4)
        self.mock_yaw += gz * dt
        flags = FLAG_IMU_OK | (FLAG_MOTORS_ENABLED if en else 0)
        tel = Esp32Telemetry(
            t_ms=int(now * 1000) & 0x7FFFFFFF,
            left_pos_rad=self.mock_ql,
            right_pos_rad=self.mock_qr,
            left_vel_rad_s=wl,
            right_vel_rad_s=wr,
            gyro_z_rad_s=gz,
            yaw_kf_rad=self.mock_yaw,
            accel_x=0.0,
            accel_y=0.0,
            accel_z=9.80665,
            us_left_m=math.inf,
            us_right_m=math.inf,
            flags=flags,
        )
        self.rx_ok += 1
        self.last_tel = tel
        self.last_rx_mono = now
        self._publish_telemetry(tel)

    def _publish_telemetry(self, tel: Esp32Telemetry):
        stamp = self.get_clock().now().to_msg()

        # 1. Wheel encoder JointState
        js = JointState()
        js.header.stamp = stamp
        js.name = [self.left_joint, self.right_joint]
        js.position = [float(tel.left_pos_rad), float(tel.right_pos_rad)]
        js.velocity = [float(tel.left_vel_rad_s), float(tel.right_vel_rad_s)]
        self.pub_joints.publish(js)

        # 2. IMU (Kalman-filtered yaw & gyro z)
        if tel.imu_ok:
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = self.imu_frame
            imu.orientation.z = math.sin(0.5 * tel.yaw_kf_rad)
            imu.orientation.w = math.cos(0.5 * tel.yaw_kf_rad)
            imu.orientation_covariance[0] = -1.0  # yaw-only 2D orientation
            imu.angular_velocity.z = float(tel.gyro_z_rad_s)
            imu.angular_velocity_covariance[8] = 4e-5
            imu.linear_acceleration.x = float(tel.accel_x)
            imu.linear_acceleration.y = float(tel.accel_y)
            imu.linear_acceleration.z = float(tel.accel_z)
            self.pub_imu.publish(imu)

        # 3. Dual alternating HC-SR04 Ultrasonic Ranges
        for pub, frame, rng in (
            (self.pub_us_l, self.us_left_frame, tel.us_left_m),
            (self.pub_us_r, self.us_right_frame, tel.us_right_m),
        ):
            r = Range()
            r.header.stamp = stamp
            r.header.frame_id = frame
            r.radiation_type = Range.ULTRASOUND
            r.field_of_view = float(self.us_fov)
            r.min_range = float(self.us_min_range)
            r.max_range = float(self.us_max_range)
            r.range = float(rng)
            pub.publish(r)

    def _publish_diagnostics(self):
        age = time.monotonic() - self.last_rx_mono if self.last_rx_mono > 0 else -1.0
        tel = self.last_tel
        diag = {
            'connected': self.mock_esp32 or (self.ser is not None and age >= 0 and age < 0.5),
            'mock': self.mock_esp32,
            'port': 'mock' if self.mock_esp32 else self.active_port,
            'rx_ok': self.rx_ok,
            'rx_bad_crc': self.rx_bad,
            'telemetry_age_s': round(age, 3) if age >= 0 else None,
            'estopped': self.estopped,
            'imu_ok': tel.imu_ok if tel else False,
            'motors_enabled': tel.motors_enabled if tel else False,
            'watchdog_tripped': tel.watchdog_tripped if tel else False,
            'us_left_m': (None if not tel or not math.isfinite(tel.us_left_m) else round(tel.us_left_m, 3)),
            'us_right_m': (None if not tel or not math.isfinite(tel.us_right_m) else round(tel.us_right_m, 3)),
        }
        self.pub_diag.publish(String(data=json.dumps(diag)))

    def destroy_node(self):
        self.running = False
        self._write_serial(encode_stop_cmd())
        with self.ser_lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
        super().destroy_node()


def main():
    rclpy.init()
    node = Esp32BridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
