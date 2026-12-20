#!/usr/bin/env bash
# Live interface check: rates, TF, /clock, and forward / turn / stop signs (odom vs truth).
set +u
WS=$(cd "$(dirname "$0")/.." && pwd); OUT=${1:-$WS/evidence/interface_check.txt}
source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"; export ROS_DOMAIN_ID=43
pkill -f "gz sim"; sleep 1
ros2 launch amr_bringup sim.launch.py task:=2 autonomy:=false run_dir:=/tmp/amr_sim/check > /tmp/amr_sim_check.log 2>&1 &
LP=$!; sleep 15
{
echo "== topic rates (sim time) =="
for t in /clock /camera/image_raw /camera/camera_info /imu/data /joint_states /ultrasonic/left /ultrasonic/right /odom /lane/estimate /obstacle/evidence; do
  echo "$t $(timeout 6 ros2 topic hz -w 50 $t 2>/dev/null | grep -m1 average)"; done
echo "== range message =="; timeout 3 ros2 topic echo --once /ultrasonic/left | grep -E "frame_id|radiation|field|min_range|max_range|range"
echo "== TF chain =="
for f in base_link camera_optical_frame imu_link ultrasonic_left_link ultrasonic_right_link left_wheel; do
  echo "base_footprint->$f: $(timeout 4 ros2 run tf2_ros tf2_echo base_footprint $f 2>/dev/null | grep -m1 Translation)"; done
echo "odom->base_footprint: $(timeout 4 ros2 run tf2_ros tf2_echo odom base_footprint 2>/dev/null | grep -m1 Translation)"
pose() { python3 - <<'PY'
import rclpy,math
from nav_msgs.msg import Odometry
rclpy.init(); n=rclpy.create_node('probe'); d={}
n.create_subscription(Odometry,'/odom',lambda m:d.__setitem__('o',m),10)
n.create_subscription(Odometry,'/sim/ground_truth/odom',lambda m:d.__setitem__('t',m),10)
while len(d)<2: rclpy.spin_once(n,timeout_sec=0.2)
y=lambda q:math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
o,t=d['o'].pose.pose,d['t'].pose.pose
print(f"odom x={o.position.x:+.3f} y={o.position.y:+.3f} yaw={y(o.orientation):+.1f} | truth x={t.position.x:+.3f} y={t.position.y:+.3f} yaw={y(t.orientation):+.1f}")
PY
}
echo "== motion =="; echo -n "start:   "; pose
timeout 2.2 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}" >/dev/null; sleep 1; echo -n "forward 0.3 m/s ~2 s: "; pose
timeout 2.2 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.8}}" >/dev/null; sleep 1; echo -n "turn +0.8 rad/s ~2 s (CCW): "; pose
sleep 1; echo -n "stop (cmd timeout) +1 s: "; pose; sleep 1; echo -n "stop +2 s: "; pose
} > "$OUT" 2>&1
kill -TERM $LP; sleep 5; pkill -f "gz sim"; pkill -f "amr_autonomy/lib"; pkill -f "amr_sim/lib"; cat "$OUT"
