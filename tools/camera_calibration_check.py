"""Static camera check (simulation only): place the robot at known poses with gz set_pose and
compare /lane/estimate with Gazebo truth. Prints bias and spread; writes the table to OUT.json.

Start the simulation first, with autonomy off so nothing drives the robot:
  ros2 launch amr_bringup sim.launch.py task:=1 lane_width:=0.60 autonomy:=false
then:  python3 tools/camera_calibration_check.py /tmp/calib.json
"""
import json, math, subprocess, sys, time
import numpy as np, rclpy
from nav_msgs.msg import Odometry
from amr_interfaces.msg import LaneEstimate
from sensor_msgs.msg import CameraInfo
rclpy.init(); n = rclpy.create_node('calib', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
lanes, truth, info = [], [None], [None]
n.create_subscription(LaneEstimate, '/lane/estimate', lambda m: lanes.append(m), 10)
n.create_subscription(Odometry, '/sim/ground_truth/odom', lambda m: truth.__setitem__(0, m), 10)
n.create_subscription(CameraInfo, '/camera/camera_info', lambda m: info.__setitem__(0, m), rclpy.qos.qos_profile_sensor_data)
def spin(sec):
    end = time.time() + sec
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
spin(3)
print('camera_info K', list(info[0].k) if info[0] else None, 'size', info[0].width if info[0] else None, info[0].height if info[0] else None)
rows = []
for yaw in (0.0, 0.05, -0.05):
    for y in (-0.10, -0.05, 0.0, 0.05, 0.10):
        q = f'name: "amr", position: {{x: 2.0, y: {y}, z: 0.002}}, orientation: {{z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}'
        subprocess.run(['gz', 'service', '-s', '/world/amr_world/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '2000', '--req', q], capture_output=True)
        spin(1.5); lanes.clear(); spin(1.5)
        p = truth[0].pose.pose; ty = p.position.y; tyaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
        v = [m for m in lanes if m.valid and m.num_boundaries == 2]
        off = np.array([m.lateral_offset for m in v]); hd = np.array([m.heading_error for m in v])
        rows.append(dict(set_y=y, set_yaw=yaw, truth_y=ty, truth_yaw=tyaw, n=len(v), off=off.mean(), off_sd=off.std(),
                         hd=hd.mean(), hd_sd=hd.std(), err_mm=1000*(off.mean()-ty), herr_deg=math.degrees(hd.mean()-tyaw)))
        r = rows[-1]; print(f"z {p.position.z:+.4f} pitch {math.degrees(math.asin(2*(p.orientation.w*p.orientation.y-p.orientation.z*p.orientation.x))):+.3f}deg yaw {yaw:+.2f} y {y:+.2f}: truth y {ty:+.4f} meas {r['off']:+.4f} sd {1000*r['off_sd']:.2f} mm  err {r['err_mm']:+.2f} mm | hdg err {r['herr_deg']:+.3f} deg sd {math.degrees(r['hd_sd']):.3f}  n={len(v)}")
json.dump(rows, open(sys.argv[1], 'w'), indent=1)
e = np.array([r['err_mm'] for r in rows]); h = np.array([r['herr_deg'] for r in rows])
print(f'lateral bias mean {e.mean():+.2f} mm, spread across poses sd {e.std():.2f} mm; heading bias {h.mean():+.3f} deg sd {h.std():.3f}')
