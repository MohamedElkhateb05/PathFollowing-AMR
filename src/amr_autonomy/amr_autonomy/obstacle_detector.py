"""Two-channel ultrasonic obstacle evidence (robot-relative, no world knowledge).

Each channel: freshness (message age <= stale_timeout, finite-or-inf, >= min_range) and a
debounced hit (n_confirm consecutive readings < detect_range; n_release readings above to
clear). Classification:
  AHEAD      both channels hit and |r_l - r_r| <= consistency  -> object in the robot's lane
  LEFT_ONLY / RIGHT_ONLY  only one channel hits                 -> object offset to that side
Beam geometry (README §Ultrasonic attribution): with sensors at y=+-s and cone half-angle
alpha, an object in an adjacent lane (inner edge at lateral distance e from the robot) can
enter the far-side cone only beyond d = (e + s - margin) / tan(alpha + psi_max), so requiring
both channels within detect_range < d attributes the hit to the robot's own lane.
"""
import math

import rclpy
import rclpy.executors
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range

from amr_interfaces.msg import ObstacleEvidence


class Channel:
    def __init__(self, n_confirm, n_release, detect_range):
        self.n_confirm, self.n_release, self.detect = n_confirm, n_release, detect_range
        self.range, self.stamp, self.hit = math.inf, None, False
        self.above = self.below = 0

    def update(self, r, stamp, min_range):
        if math.isnan(r) or (math.isfinite(r) and r < min_range * 0.5):
            return  # invalid reading: ignore, freshness will expire
        self.range, self.stamp = r, stamp
        if r < self.detect:
            self.below, self.above = self.below + 1, 0
        else:
            self.above, self.below = self.above + 1, 0
        if not self.hit and self.below >= self.n_confirm:
            self.hit = True
        elif self.hit and self.above >= self.n_release:
            self.hit = False


def classify(left_hit, right_hit, rl, rr, consistency):
    if left_hit and right_hit and abs(rl - rr) <= consistency:
        return ObstacleEvidence.AHEAD
    if left_hit and right_hit:
        return ObstacleEvidence.LEFT_ONLY if rl < rr else ObstacleEvidence.RIGHT_ONLY
    if left_hit:
        return ObstacleEvidence.LEFT_ONLY
    if right_hit:
        return ObstacleEvidence.RIGHT_ONLY
    return ObstacleEvidence.NONE


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        p = self.declare_parameter
        self.detect = p('detect_range', 1.20).value
        self.consistency = p('consistency', 0.15).value
        self.stale = p('stale_timeout', 0.25).value
        self.min_range = p('min_range', 0.02).value
        self.use_receive_time = bool(p('use_receive_time', False).value)
        self.log_readings = bool(p('log_readings', False).value)
        self.log_period_sec = float(p('log_period_sec', 0.0).value)
        nc, nr = p('n_confirm', 3).value, p('n_release', 3).value
        self.ch = {s: Channel(nc, nr, self.detect) for s in ('left', 'right')}
        self.cls, self.onset = ObstacleEvidence.NONE, Time()
        self.pub = self.create_publisher(ObstacleEvidence, '/obstacle/evidence', 10)
        for s in ('left', 'right'):
            self.create_subscription(Range, f'/ultrasonic/{s}', lambda m, s=s: self.on_range(s, m),
                                     qos_profile_sensor_data)
        self.create_timer(1.0 / p('rate', 20.0).value, self.tick)

    def on_range(self, side, m):
        stamp = self.get_clock().now() if self.use_receive_time else rclpy.time.Time.from_msg(m.header.stamp)
        self.ch[side].update(m.range, stamp, self.min_range)

    def tick(self):
        now = self.get_clock().now()
        e = ObstacleEvidence()
        e.header.stamp = now.to_msg()
        e.header.frame_id = 'base_link'
        fresh = {}
        for s, c in self.ch.items():
            fresh[s] = c.stamp is not None and (now - c.stamp).nanoseconds * 1e-9 <= self.stale
        L, R = self.ch['left'], self.ch['right']
        e.left_fresh, e.right_fresh = fresh['left'], fresh['right']
        e.range_left, e.range_right = float(L.range), float(R.range)
        e.left_hit, e.right_hit = L.hit and fresh['left'], R.hit and fresh['right']
        e.nearest = float(min(L.range if fresh['left'] else math.inf, R.range if fresh['right'] else math.inf))
        cls = classify(e.left_hit, e.right_hit, L.range, R.range, self.consistency)
        if cls != self.cls:
            self.cls, self.onset = cls, now.to_msg()
        e.classification, e.onset = cls, self.onset
        self.pub.publish(e)
        if self.log_readings:
            cls_name = ('NONE', 'AHEAD', 'LEFT_ONLY', 'RIGHT_ONLY')[cls] if 0 <= cls <= 3 else str(cls)
            fmt = lambda r: f'{r:.3f}m' if math.isfinite(r) else str(r)
            msg = (
                f'US L={fmt(L.range)}(hit={int(e.left_hit)},b={L.below},f={int(fresh["left"])}) '
                f'R={fmt(R.range)}(hit={int(e.right_hit)},b={R.below},f={int(fresh["right"])}) '
                f'| cls={cls_name} nearest={fmt(e.nearest)}'
            )
            if self.log_period_sec > 0.0:
                self.get_logger().info(msg, throttle_duration_sec=self.log_period_sec)
            else:
                self.get_logger().info(msg)


def main():
    rclpy.init()
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
