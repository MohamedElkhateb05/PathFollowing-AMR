#!/usr/bin/env bash
# Arm motor output and start autonomous Task 1 / Task 2 run.
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/install/setup.bash"

echo "1/2 Enabling motor output on /base_driver/enable_output ..."
ros2 service call /base_driver/enable_output std_srvs/srv/SetBool "{data: true}"

echo "2/2 Starting autonomous mission on /behavior/start ..."
ros2 service call /behavior/start std_srvs/srv/Trigger "{}"

echo "GO! Watch live state with: ros2 topic echo /behavior/events"
