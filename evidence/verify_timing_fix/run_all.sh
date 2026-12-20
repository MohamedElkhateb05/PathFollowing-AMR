#!/usr/bin/env bash
cd ~/AMR; D=evidence/verify_timing_fix
r(){ n=$1; shift; tools/run_eval.sh $D/$n "$@" 2>&1 | tail -1; }
for s in 1 2 3; do r t1_demo_s$s task:=1 lane_width:=0.60 vision_demo:=true seed:=$s; done
for s in 1 2 3; do r t2_s$s task:=2 lane_width:=0.60 seed:=$s; done
r t2_moved task:=2 lane_width:=0.60 seed:=1 obstacle_1_x:=5.5
r t2_removed task:=2 lane_width:=0.60 seed:=1 obstacle_1_x:=none
r t2_blocked task:=2 lane_width:=0.60 seed:=1 extra_obstacles:=left@3.6
r t2_stale task:=2 lane_width:=0.60 seed:=1 fault_stale_channel:=left fault_stale_after_x:=2.0
