#!/usr/bin/env bash
# One evaluated headless run. Usage: tools/run_eval.sh <run_dir> <launch args...>
# Example: tools/run_eval.sh evidence/runs/task1_r1 task:=1 seed:=1
set +u
RUN_DIR=$(realpath -m "$1"); shift
WS=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash"
pkill -f "gz sim" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null; sleep 1
mkdir -p "$RUN_DIR"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
timeout ${RUN_TIMEOUT:-180} ros2 launch amr_bringup sim.launch.py evaluate:=true run_dir:="$RUN_DIR" "$@" \
  > "$RUN_DIR/launch.log" 2>&1
pkill -f "gz sim" 2>/dev/null; pkill -f "amr_autonomy/lib" 2>/dev/null; pkill -f "amr_sim/lib" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null
if [ -f "$RUN_DIR/result.json" ]; then
  python3 -c "import json,sys;r=json.load(open('$RUN_DIR/result.json'));print('$RUN_DIR', {k:r[k] for k in ('success','clean','end','finish_time','lane_sequence','wheel_tape_contacts','collisions','lane_error_rms')})"
else
  echo "$RUN_DIR: NO RESULT (see launch.log)"; exit 1
fi
