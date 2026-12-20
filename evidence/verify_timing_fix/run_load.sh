#!/usr/bin/env bash
# Task 2 under heavy CPU load plus ROS graph introspection traffic (the condition of the old safe stop).
cd ~/AMR; D=evidence/verify_timing_fix
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=42
for s in 1 2 3; do
  pids=()
  for i in $(seq 36); do (while :; do :; done) & pids+=($!); done
  ( while :; do ros2 node list >/dev/null 2>&1; ros2 topic list -t >/dev/null 2>&1; ros2 node info /behavior >/dev/null 2>&1; done ) & ipid=$!
  tools/run_eval.sh $D/t2_load_s$s task:=2 lane_width:=0.60 seed:=$s 2>&1 | tail -1
  kill ${pids[@]} $ipid 2>/dev/null; pkill -f "ros2 node" ; pkill -f "ros2 topic"; wait 2>/dev/null
  grep -o 'SAFE_STOP[^}]*' $D/t2_load_s$s/launch.log | head -2
done
