#!/usr/bin/env bash
# Launch full Raspberry Pi ROS 2 autonomy stack for Task 1 (10 m x 40 cm lane following, Pure Pursuit).
# Extra ros2 launch arguments can be appended, e.g.:
#   bash scripts_pi/run_task1.sh esp_mode:=serial cruise_speed:=0.30
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/install/setup.bash"

exec ros2 launch amr_bringup hardware_robot.launch.py \
  task:=1 \
  variant:=hardware \
  esp_mode:=microros \
  controller_type:=pure_pursuit \
  lane_width:=0.40 \
  finish_distance:=10.0 \
  "$@"
