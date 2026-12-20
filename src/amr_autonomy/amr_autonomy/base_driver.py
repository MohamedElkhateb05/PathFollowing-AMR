"""Robot driver + odometry: the single drive/odometry authority (sim and hardware).

in : /cmd_vel (Twist), /joint_states (wheel encoders), /imu/data (gyro)
out: /wheel_cmd/{left,right} (Float64, rad/s), /odom (Odometry), TF odom->base_footprint
Command output is gated by parameter `output_enabled` (default False on hardware) and a
`~/enable_output` SetBool service; commands time out to zero after `cmd_timeout`.
"""
import math

import rclpy
import rclpy.executors
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64
from std_srvs.srv import SetBool
from tf2_ros import TransformBroadcaster

from amr_autonomy.kinematics import body_to_wheels, integrate, limit_wheels, wheels_to_body


class BaseDriver(Node):
    def __init__(self):
        super().__init__('base_driver')
        import random
        self.noise_rng = random.Random(self.declare_parameter('noise_seed', 0).value)
        self.encoder_sigma = self.declare_parameter('encoder_sigma', 0.0).value
        p = self.declare_parameter
        self.r = p('wheel_radius', 0.0321).value
        self.b = p('wheel_separation', 0.20).value
        self.wmax = p('max_wheel_speed', 30.0).value          # rad/s (~0.96 m/s)
        self.acc = p('max_accel', 1.0).value                   # m/s^2 per wheel rim
        self.timeout = p('cmd_timeout', 0.5).value
        self.gyro_w = p('gyro_weight', 0.95).value             # heading fusion weight
        self.enabled = p('output_enabled', True).value
        self.publish_tf = p('publish_tf', True).value
        self.left, self.right = p('left_joint', 'left_wheel_joint').value, p('right_joint', 'right_wheel_joint').value
        self.left_sign, self.right_sign = p('left_sign', 1.0).value, p('right_sign', 1.0).value
        self.add_on_set_parameters_callback(self.on_params)
        self.pub_l = self.create_publisher(Float64, '/wheel_cmd/left', 10)
        self.pub_r = self.create_publisher(Float64, '/wheel_cmd/right', 10)
        self.pub_odom = self.create_publisher(Odometry, '/odom', 20)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_service(SetBool, '~/enable_output', self.on_enable)
        self.cmd, self.cmd_t = (0.0, 0.0), None
        self.out = [0.0, 0.0]
        self.prev = None
        self.gyro, self.gyro_t = 0.0, None
        self.bias, self.bias_alpha = 0.0, p('gyro_bias_alpha', 0.02).value
        self.x = self.y = self.yaw = 0.0
        self.latest = None
        self.create_timer(0.02, self.control)
        self.create_timer(1.0 / p('odom_rate', 50.0).value, self.odometry)
        self.get_logger().info(f'base_driver r={self.r} b={self.b} output_enabled={self.enabled}')

    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == 'output_enabled':
                self.enabled = bool(prm.value)
                self.get_logger().warn(f'output_enabled -> {self.enabled}')
        return SetParametersResult(successful=True)

    def on_enable(self, req, res):
        self.enabled = req.data
        res.success, res.message = True, f'output_enabled={self.enabled}'
        self.get_logger().warn(res.message)
        return res

    def on_cmd(self, m):
        self.cmd, self.cmd_t = (m.linear.x, m.angular.z), self.get_clock().now()

    def on_imu(self, m):
        self.gyro, self.gyro_t = m.angular_velocity.z, self.get_clock().now()

    def control(self):
        now = self.get_clock().now()
        v, w = self.cmd
        if self.cmd_t is None or (now - self.cmd_t).nanoseconds * 1e-9 > self.timeout:
            v, w = 0.0, 0.0
        tl, tr = limit_wheels(*body_to_wheels(v, w, self.r, self.b), self.wmax)
        dmax = self.acc / self.r * 0.02
        self.out = [o + max(-dmax, min(dmax, t - o)) for o, t in zip(self.out, (tl, tr))]
        if not self.enabled:
            self.out = [0.0, 0.0]
            return
        self.pub_l.publish(Float64(data=self.left_sign * self.out[0]))
        self.pub_r.publish(Float64(data=self.right_sign * self.out[1]))

    def on_joints(self, m):
        # encoder positions are absolute: keep the latest sample, integrate at a fixed rate
        try:
            il, ir = m.name.index(self.left), m.name.index(self.right)
        except ValueError:
            return
        self.latest = (m.header.stamp, self.left_sign * m.position[il], self.right_sign * m.position[ir])

    def odometry(self):
        if self.latest is None:
            return
        stamp, ql, qr = self.latest
        t = rclpy.time.Time.from_msg(stamp)
        if self.prev is None:
            self.prev = (t, ql, qr)
            return
        dt = (t - self.prev[0]).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        dl, dr = ql - self.prev[1], qr - self.prev[2]
        self.prev = (t, ql, qr)
        if self.encoder_sigma:
            dl *= self.noise_rng.gauss(1.0, self.encoder_sigma)
            dr *= self.noise_rng.gauss(1.0, self.encoder_sigma)
        ds, dyaw_enc = wheels_to_body(dl, dr, self.r, self.b)
        gyro_ok = self.gyro_t is not None and (self.get_clock().now() - self.gyro_t).nanoseconds < 2e8
        still = abs(dl) + abs(dr) < 1e-4 and self.out == [0.0, 0.0]
        if still and gyro_ok:
            # wheels at rest: learn the gyro bias, do not integrate heading
            self.bias += self.bias_alpha * (self.gyro - self.bias)
            dyaw = 0.0
        else:
            g = self.gyro - self.bias
            dyaw = self.gyro_w * g * dt + (1 - self.gyro_w) * dyaw_enc if gyro_ok else dyaw_enc
        self.x, self.y, self.yaw = integrate(self.x, self.y, self.yaw, ds, dyaw)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = ds / dt, dyaw / dt
        o.pose.covariance[0] = o.pose.covariance[7] = 1e-3
        o.pose.covariance[35] = 1e-3
        self.pub_odom.publish(o)
        if self.publish_tf:
            tf = TransformStamped()
            tf.header = o.header
            tf.child_frame_id = 'base_footprint'
            tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
            tf.transform.rotation = o.pose.pose.orientation
            self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = BaseDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
