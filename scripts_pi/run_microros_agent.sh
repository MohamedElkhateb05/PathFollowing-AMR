#!/usr/bin/env bash
# Start the micro-ROS agent on Raspberry Pi for the ESP32 USB serial link.
# Usage: bash scripts_pi/run_microros_agent.sh [/dev/ttyUSB0] [115200]
set -eo pipefail

PORT="${1:-}"
BAUD="${2:-115200}"

if [[ -z "$PORT" ]]; then
  for p in /dev/ttyUSB0 /dev/ttyACM0 /dev/ttyUSB1 /dev/ttyACM1; do
    if [[ -e "$p" ]]; then
      PORT="$p"
      break
    fi
  done
fi

if [[ -z "$PORT" || ! -e "$PORT" ]]; then
  echo "ERROR: No ESP32 USB serial device found (/dev/ttyUSB* or /dev/ttyACM*)."
  echo "Plug in the ESP32 and re-run, or pass the port explicitly: $0 /dev/ttyUSB0"
  exit 1
fi

echo "Starting micro-ROS agent on $PORT @ $BAUD baud..."
source /opt/ros/jazzy/setup.bash

if [[ -f "$HOME/microros_ws/install/local_setup.bash" ]]; then
  source "$HOME/microros_ws/install/local_setup.bash"
  exec ros2 run micro_ros_agent micro_ros_agent serial --dev "$PORT" -b "$BAUD" -v4
elif ros2 pkg prefix micro_ros_agent >/dev/null 2>&1; then
  exec ros2 run micro_ros_agent micro_ros_agent serial --dev "$PORT" -b "$BAUD" -v4
elif command -v docker >/dev/null 2>&1; then
  TTY_FLAGS=()
  [[ -t 0 && -t 1 ]] && TTY_FLAGS=(-it)
  exec docker run "${TTY_FLAGS[@]}" --rm --net=host --device="$PORT" \
    microros/micro-ros-agent:jazzy serial --dev "$PORT" -b "$BAUD" -v4
else
  echo "ERROR: micro_ros_agent not found. See HARDWARE_GUIDE.md §3 to build micro-ros-agent,"
  echo "or switch to esp_mode:=serial (no agent needed!)."
  exit 1
fi
