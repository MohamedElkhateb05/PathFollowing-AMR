"""ROS wrapper for behavior_core: lane-keeping + lane-change controller and state machine.

in : /odom (wheel+IMU odometry), /imu/data, /lane/estimate, /obstacle/evidence
out: /cmd_vel, /behavior/road_pose (PoseWithCovarianceStamped, road frame, stamped with the time of
     the last integrated odometry sample), /behavior/state, /behavior/events (JSON), /behavior/reference (road frame),
     /behavior/planned_path (odom frame), /behavior/markers (obstacle memory)
srv: ~/start (std_srvs/Trigger) when auto_start is false.
"""
import dataclasses
import json
import math

import rclpy
import rclpy.executors
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from amr_autonomy.behavior_core import Behavior, Inputs, Params
from amr_autonomy.kinematics import wrap
from amr_interfaces.msg import LaneEstimate, ObstacleEvidence


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class BehaviorNode(Node):
    def __init__(self):
        super().__init__('behavior')
        prm = {}
        for f in dataclasses.fields(Params):
            prm[f.name] = self.declare_parameter(f.name, f.default).value
        self.b = Behavior(Params(**prm))
        self.b.started = self.declare_parameter('auto_start', True).value
        self.rate = self.declare_parameter('rate', 50.0).value
        self.pub_filter = self.create_publisher(String, '/behavior/estimate', 10)
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, '/behavior/road_pose', 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_state = self.create_publisher(String, '/behavior/state', 10)
        self.pub_ev = self.create_publisher(String, '/behavior/events', 50)
        self.pub_ref = self.create_publisher(PointStamped, '/behavior/reference', 10)
        self.pub_path = self.create_publisher(Path, '/behavior/planned_path', 1)
        self.pub_mk = self.create_publisher(MarkerArray, '/behavior/markers', 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaneEstimate, '/lane/estimate', self.on_lane, 10)
        self.create_subscription(ObstacleEvidence, '/obstacle/evidence', self.on_ev, 10)
        self.create_service(Trigger, '~/start', self.on_start)
        self.odom_prev = None
        self.odom_pose = (0.0, 0.0, 0.0)
        self.acc_ds = self.acc_dyaw = 0.0
        self.v = self.gyro = 0.0
        self.lane, self.ev = None, None
        self.t_cam = self.t_odom = self.t_imu = self.t_ev = -1e9
        self.odom_stamp = None          # header time of the last odometry sample in the prediction
        self.cam_stamp = None           # header (capture) time of the pending camera fix
        self.n_ev = 0
        self.k = 0
        self.t_prev = None
        self.create_timer(1.0 / self.rate, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_start(self, req, res):
        self.b.started = True
        res.success, res.message = True, 'started'
        return res

    def on_odom(self, m):
        x, y, yaw = m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)
        if self.odom_prev is not None:
            px, py, pyaw = self.odom_prev
            dyaw = wrap(yaw - pyaw)
            # signed travelled distance along the previous mid-heading
            self.acc_ds += (x - px) * math.cos(pyaw + dyaw / 2) + (y - py) * math.sin(pyaw + dyaw / 2)
            self.acc_dyaw += dyaw
        self.odom_prev = self.odom_pose = (x, y, yaw)
        self.v = m.twist.twist.linear.x
        self.t_odom = self.now()
        self.odom_stamp = m.header.stamp

    def on_imu(self, m):
        self.gyro, self.t_imu = m.angular_velocity.z, self.now()

    def on_lane(self, m):
        self.lane, self.t_cam, self.cam_stamp = m, self.now(), m.header.stamp

    def on_ev(self, m):
        self.ev, self.t_ev = m, self.now()

    def tick(self):
        t = self.now()
        u = Inputs(t=t, ds=self.acc_ds, dyaw=self.acc_dyaw, v=self.v, yaw_rate=self.gyro, lane=self.lane,
                   ev=self.ev, t_camera=self.t_cam, t_odom=self.t_odom, t_imu=self.t_imu, t_ev=self.t_ev)
        self.acc_ds = self.acc_dyaw = 0.0
        self.lane = None
        n_before = len(self.b.events)
        # Controller step = measured sim-time interval, bounded so a clock jump or a stalled
        # executor cannot make the rate limiter / integrator take one huge step.
        nominal = 1.0 / self.rate
        dt = nominal if self.t_prev is None else min(max(t - self.t_prev, 0.5 * nominal), 2.5 * nominal)
        self.t_prev = t
        v, w = self.b.step(u, dt)
        sec = lambda st: st.sec + st.nanosec * 1e-9 if st is not None else None
        fused = self.b.camera_used and u.lane is not None
        estimate = dict(prior=self.b.prior, pose=[self.b.x, self.b.y, self.b.psi],
                        covariance=self.b.covariance.tolist(), camera_used=bool(self.b.camera_used),
                        stamp=sec(self.odom_stamp), tick=t,
                        camera_stamp=sec(self.cam_stamp) if fused else None)
        self.pub_filter.publish(String(data=json.dumps(estimate)))
        if self.odom_stamp is not None:
            self.publish_pose()
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.pub_cmd.publish(cmd)
        self.pub_state.publish(String(data=self.b.state))
        for e in self.b.events[n_before:]:
            self.pub_ev.publish(String(data=json.dumps(e)))
            self.get_logger().info(f"EVENT {e['event']} {json.dumps(e)}")
        y_ref = self.b.reference()[0]
        ref = PointStamped()
        ref.header.stamp, ref.header.frame_id = self.get_clock().now().to_msg(), 'road'
        ref.point.x, ref.point.y = self.b.x, y_ref
        self.pub_ref.publish(ref)
        self.k += 1
        if self.k % 10 == 0:
            self.publish_viz(ref.header.stamp)

    def publish_pose(self):
        """Road-frame pose and its 3x3 covariance (x, y, yaw) in a 6x6 ROS covariance."""
        m = PoseWithCovarianceStamped()
        m.header.stamp, m.header.frame_id = self.odom_stamp, 'road'
        m.pose.pose.position.x, m.pose.pose.position.y = float(self.b.x), float(self.b.y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(self.b.psi / 2), math.cos(self.b.psi / 2)
        P, idx = self.b.covariance, (0, 1, 5)
        for i in range(3):
            for j in range(3):
                m.pose.covariance[6 * idx[i] + idx[j]] = float(P[i, j])
        self.pub_pose.publish(m)

    def road_to_odom(self):
        """Transform from road frame to odom using the current robot pose in both."""
        ox, oy, oyaw = self.odom_pose
        th = wrap(oyaw - self.b.psi)
        c, s = math.cos(th), math.sin(th)
        tx = ox - (c * self.b.x - s * self.b.y)
        ty = oy - (s * self.b.x + c * self.b.y)
        return lambda x, y: (tx + c * x - s * y, ty + s * x + c * y)

    def publish_viz(self, stamp):
        f = self.road_to_odom()
        path = Path()
        path.header.stamp, path.header.frame_id = stamp, 'odom'
        saved = self.b.x
        for i in range(25):
            self.b.x = saved + 0.08 * i
            yr = self.b.reference()[0]
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = f(self.b.x, yr)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.b.x = saved
        self.pub_path.publish(path)
        ma = MarkerArray()
        for i, mem in enumerate(self.b.memory):
            mk = Marker()
            mk.header = path.header
            mk.ns, mk.id, mk.type = 'obstacle_memory', i, Marker.CUBE
            mk.pose.position.x, mk.pose.position.y = f(mem.x + 0.15, self.b.centre(mem.lane))
            mk.pose.position.z = 0.15
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = mk.scale.z = 0.3
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 0.4, 0.0, 0.6
            ma.markers.append(mk)
        self.pub_mk.publish(ma)


def main():
    rclpy.init()
    node = BehaviorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
