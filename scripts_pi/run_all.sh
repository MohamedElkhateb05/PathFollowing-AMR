#!/usr/bin/env bash
# Single-window all-in-one launcher for Laptop (WSL2) and Raspberry Pi.
# Usage:
#   bash scripts_pi/run_all.sh <task:1|2> [esp_mode:microros|serial|mock] [cruise_speed] [show_gui:true|false]
set -eo pipefail

TASK="${1:-1}"
ESP_MODE="${2:-microros}"
SPEED="${3:-0.30}"
SHOW_GUI="${4:-false}"

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/install/setup.bash"

AGENT_PID=""
STACK_PID=""

cleanup() {
  echo ""
  echo "=== STOPPING ROBOT & SHUTTING DOWN ==="
  ros2 service call /base_driver/enable_output std_srvs/srv/SetBool "{data: false}" >/dev/null 2>&1 || true
  ros2 service call /esp32_bridge_node/estop std_srvs/srv/Trigger "{}" >/dev/null 2>&1 || true
  if [[ -n "$STACK_PID" ]] && kill -0 "$STACK_PID" 2>/dev/null; then
    kill -INT "$STACK_PID" 2>/dev/null || true
    wait "$STACK_PID" 2>/dev/null || true
  fi
  if [[ -n "$AGENT_PID" ]] && kill -0 "$AGENT_PID" 2>/dev/null; then
    kill -INT "$AGENT_PID" 2>/dev/null || true
    wait "$AGENT_PID" 2>/dev/null || true
  fi
  echo "=== ALL NODES STOPPED CLEANLY ==="
}
trap cleanup EXIT INT TERM

if [[ "$ESP_MODE" == "microros" ]]; then
  echo "=== [1/3] Starting micro-ROS agent ==="
  bash "$REPO_DIR/scripts_pi/run_microros_agent.sh" &
  AGENT_PID=$!
  sleep 2
fi

FINISH_DIST="10.0"

echo "=== [2/3] Starting Task $TASK ROS 2 stack (Pure Pursuit, speed=$SPEED m/s, finish=${FINISH_DIST}m, esp=$ESP_MODE) ==="
ros2 launch amr_bringup hardware_robot.launch.py \
  task:="$TASK" \
  variant:=hardware \
  esp_mode:="$ESP_MODE" \
  controller_type:=pure_pursuit \
  lane_width:=0.40 \
  finish_distance:="$FINISH_DIST" \
  cruise_speed:="$SPEED" \
  show_gui:="$SHOW_GUI" &
STACK_PID=$!

sleep 4
echo ""
echo "=================================================================="
echo "  ROBOT READY (MOTORS DISARMED) — Task $TASK | Pure Pursuit"
echo "  Press [ENTER] to ARM MOTORS & START DRIVING (Ctrl+C to abort)"
echo "=================================================================="
read -r _

echo "=== [3/3] Arming motors & starting Task $TASK ==="
ros2 service call /base_driver/enable_output std_srvs/srv/SetBool "{data: true}"
ros2 service call /behavior/start std_srvs/srv/Trigger "{}"

echo ""
echo "=================================================================="
echo "  DRIVING! Press [ENTER] or [Ctrl+C] anytime for EMERGENCY STOP"
echo "=================================================================="
read -r _
