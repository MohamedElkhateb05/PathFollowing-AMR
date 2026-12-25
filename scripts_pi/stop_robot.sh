#!/usr/bin/env bash
# Emergency stop: immediately disables motor output (and triggers ESP32 bridge estop if active).
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/install/setup.bash"

ros2 service call /base_driver/enable_output std_srvs/srv/SetBool "{data: false}" || true
ros2 service call /esp32_bridge_node/estop std_srvs/srv/Trigger "{}" 2>/dev/null || true
echo "ROBOT STOPPED."
