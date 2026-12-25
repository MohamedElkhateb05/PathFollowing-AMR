#!/usr/bin/env bash
# One-time setup script on Raspberry Pi (Ubuntu 24.04 + ROS 2 Jazzy).
# Run from inside PathFollowing-AMR/:  bash scripts_pi/setup_pi.sh
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
echo "=== [1/4] Installing ROS 2 Jazzy & Python hardware dependencies ==="
sudo apt-get update
sudo apt-get install -y \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-xacro \
  ros-jazzy-cv-bridge \
  ros-jazzy-tf2-ros \
  python3-opencv \
  python3-numpy \
  python3-yaml \
  python3-serial \
  python3-pytest \
  v4l-utils

echo "=== [2/4] Adding user '$USER' to video and dialout (USB camera + ESP32 serial) ==="
sudo usermod -aG video,dialout "$USER"

echo "=== [3/4] Building PathFollowing-AMR workspace ==="
cd "$REPO_DIR"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

echo "=== [4/4] Running automated tests ==="
source "$REPO_DIR/install/setup.bash"
python3 -m pytest -q src

echo ""
echo "Setup complete! Log out and back in once so video/dialout group permissions apply."
echo "Next:"
echo "  - If using micro-ROS on ESP32, install micro-ros-agent (see HARDWARE_GUIDE.md §3)."
echo "  - Copy your calibrated ~/.ros/amr_hardware/*.yaml or calibrate on the Pi."
echo "  - Run: bash scripts_pi/run_task1.sh  or  bash scripts_pi/run_task2.sh"
