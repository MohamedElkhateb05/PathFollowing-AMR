#!/usr/bin/env bash
# Launch full Raspberry Pi ROS 2 autonomy stack for Task 2 (10 m, 2 lanes x 40 cm obstacle avoidance, Pure Pursuit).
# Robot MUST start in the RIGHT lane (Right -> Left -> Right).
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/install/setup.bash"

exec ros2 launch amr_bringup hardware_robot.launch.py \
  task:=2 \
  variant:=hardware \
  esp_mode:=microros \
  controller_type:=pure_pursuit \
  lane_width:=0.40 \
  start_lane:=0 \
  finish_distance:=10.0 \
  "$@"
