"""SIM-ONLY ultrasonic model (no native sonar in Gazebo Harmonic, LiDAR is forbidden).

Two independently timed channels. Each fires at `rate` Hz (right channel phase-shifted by half
a period, like sequentially triggered HC-SR04s), computes the nearest obstacle inside a finite
cone (fan of rays over `fov`) from scene geometry and the robot's true pose, adds range-
proportional Gaussian noise, 3 mm quantisation and random dropouts, and publishes
sensor_msgs/Range (+inf = no echo, REP-117). Ground truth stays inside this node.
"""
import json
import math
import random

import rclpy
import rclpy.executors
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range

from amr_sim.geom import box, cone_range


class UltrasonicSim(Node):
    def __init__(self):
        super().__init__('ultrasonic_sim')
        p = self.declare_parameter
        scene = json.load(open(p('scene_file', '').value))
        geo = yaml.safe_load(open(p('geometry_file', '').value))
        self.rate = p('rate', 15.0).value
        self.sigma0 = p('noise_sigma', 0.005).value
        self.sigma_rel = p('noise_sigma_per_m', 0.01).value
        self.dropout = p('dropout_prob', 0.02).value
        self.rays = p('rays', 15).value
        self.stale_channel = p('fault_stale_channel', '').value
        self.stale_x = p('fault_stale_after_x', 1e9).value
        random.seed(p('seed', 0).value)
        us = geo['ultrasonic']
        self.fov, self.rmin, self.rmax = us['fov'], us['min_range'], us['max_range']
        self.polys = [box(o) for o in scene['obstacles']]
        self.heights = [o['size'][2] for o in scene['obstacles']]
        self.pose = None
        self.create_subscription(Odometry, '/sim/ground_truth/odom', self.on_truth, 10)
        self.chan, self._starters = {}, {}
        period = 1.0 / self.rate
        for i, side in enumerate(('left', 'right')):
            pub = self.create_publisher(Range, f'/ultrasonic/{side}', qos_profile_sensor_data)
            self.chan[side] = (us[side], pub)
            # independent timers; right channel starts half a period later
            self._starters[side] = self.create_timer(period / 2 * i + 1e-3, lambda s=side: self.start(s))
        self.period = period

    def start(self, side):
        self._starters[side].cancel()
        self.create_timer(self.period, lambda s=side: self.fire(s))

    def on_truth(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def fire(self, side):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        if self.stale_channel in (side, 'both') and x > self.stale_x:
            return  # fault injection: channel goes silent (stale)
        cfg, pub = self.chan[side]
        c, s = math.cos(yaw), math.sin(yaw)
        ox, oy = x + c * cfg['x'] - s * cfg['y'], y + s * cfg['x'] + c * cfg['y']
        polys = [pl for pl, h in zip(self.polys, self.heights) if h >= cfg['z'] - 0.02]
        r = cone_range(ox, oy, yaw + cfg['yaw'], self.fov, polys, self.rays)
        if random.random() < self.dropout:
            r = math.inf
        elif math.isfinite(r):
            r += random.gauss(0.0, self.sigma0 + self.sigma_rel * r)
            r = round(max(r, self.rmin) / 0.003) * 0.003
            if r > self.rmax:
                r = math.inf
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'ultrasonic_{side}_link'
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = float(self.fov)
        msg.min_range, msg.max_range = float(self.rmin), float(self.rmax)
        msg.range = float(r)
        pub.publish(msg)


def main():
    rclpy.init()
    node = UltrasonicSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
