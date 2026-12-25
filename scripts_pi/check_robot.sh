#!/usr/bin/env bash
# Pre-flight check before running Terminal 3 (start_robot.sh).
# Verifies all ESP32 (micro-ROS) and high-level ROS 2 topics are publishing live.
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/install/setup.bash"

python3 - <<'PY'
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, Range
from std_msgs.msg import String
from amr_interfaces.msg import LaneEstimate, ObstacleEvidence

rclpy.init()
node = Node('preflight_check')

warmup_s = 1.5
measure_s = 2.5
measuring = False
counts = {}
latest = {}
checks = {}


def add_sub(topic, msg_cls, qos, fmt_fn, ok_fn=lambda m: True):
    counts[topic] = 0
    latest[topic] = 'NO DATA'
    checks[topic] = False

    def cb(msg):
        if measuring:
            counts[topic] += 1
        latest[topic] = fmt_fn(msg)
        checks[topic] = bool(ok_fn(msg))

    node.create_subscription(msg_cls, topic, cb, qos)


def fmt_r(r):
    return f'{r:.3f}m' if math.isfinite(r) else str(r)


add_sub(
    '/joint_states', JointState, qos_profile_sensor_data,
    lambda m: f'pos={[round(x, 2) for x in m.position]}',
)
add_sub(
    '/imu/data', Imu, qos_profile_sensor_data,
    lambda m: f'gz={m.angular_velocity.z:+.4f} rad/s',
)
add_sub(
    '/ultrasonic/left', Range, qos_profile_sensor_data,
    lambda m: fmt_r(m.range),
)
add_sub(
    '/ultrasonic/right', Range, qos_profile_sensor_data,
    lambda m: fmt_r(m.range),
)
add_sub(
    '/odom', Odometry, 10,
    lambda m: f'x={m.pose.pose.position.x:.3f}m v={m.twist.twist.linear.x:.2f}',
)
add_sub(
    '/lane/estimate', LaneEstimate, 10,
    lambda m: f'valid={m.valid} n={m.num_boundaries} off={m.lateral_offset:+.3f}m c={m.confidence:.2f}',
    ok_fn=lambda m: bool(m.valid),
)
add_sub(
    '/obstacle/evidence', ObstacleEvidence, 10,
    lambda m: f'L={fmt_r(m.range_left)}(f={int(m.left_fresh)}) R={fmt_r(m.range_right)}(f={int(m.right_fresh)}) cls={m.classification}',
    ok_fn=lambda m: bool(m.left_fresh and m.right_fresh),
)
add_sub(
    '/behavior/state', String, 10,
    lambda m: m.data,
    ok_fn=lambda m: m.data == 'WAIT_READY',
)

print(f'Discovering ROS 2 & micro-ROS topics ({warmup_s:.1f}s warmup + {measure_s:.1f}s sample)...')
t0 = time.monotonic()
while time.monotonic() - t0 < warmup_s:
    rclpy.spin_once(node, timeout_sec=0.05)

measuring = True
t1 = time.monotonic()
while time.monotonic() - t1 < measure_s:
    rclpy.spin_once(node, timeout_sec=0.05)

all_ok = True
print('')
for topic in counts:
    hz = counts[topic] / measure_s
    receiving = counts[topic] > 0
    good = receiving and checks[topic]
    tag = '[OK]  ' if good else ('[WARN]' if receiving else '[FAIL]')
    if not good:
        all_ok = False
    print(f'{tag} {topic:20s} {hz:5.1f} Hz | {latest[topic]}')

print('')
if all_ok:
    print('=== READY FOR TERMINAL 3 (bash scripts_pi/start_robot.sh) ===')
else:
    print('=== NOT READY — check [FAIL]/[WARN] lines above before starting ===')

node.destroy_node()
rclpy.shutdown()
sys.exit(0 if all_ok else 1)
PY
