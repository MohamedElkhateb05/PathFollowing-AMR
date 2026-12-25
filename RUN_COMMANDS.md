# Robot Run Commands (Terminal-by-Terminal)

Low-level control (encoders, MPU6050 IMU, Kalman filters, dual HC-SR04 ultrasonics, 100 Hz DC motor PID) runs on the **ESP32**.  
Keep the robot still for **2 seconds** after ESP32 power-on so the IMU completes startup gyro-bias calibration.

All lane-following and obstacle-avoidance nodes are started together by `hardware_robot.launch.py` (`robot_state_publisher`, `camera_node`, `lane_centering_node`, `obstacle_detector`, `base_driver`, and `behavior` with Pure Pursuit).

---

## Section 1 — Laptop (WSL2) + ESP32

### Windows PowerShell (Admin) — Attach Webcam & ESP32

```powershell
usbipd attach --wsl --busid 2-3; usbipd attach --wsl --busid <ESP_BUSID>
```

### Terminal 1 (WSL2) — USB Drivers & micro-ROS Agent

```bash
sudo modprobe -a cp210x ch341 cdc_acm uvcvideo; sudo chmod 666 /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null; ls -l /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null; cd ~/autonomous_project_ws/PathFollowing-AMR && bash scripts_pi/run_microros_agent.sh
```

### Terminal 2 (WSL2) — Launch All Autonomy Nodes

**Task 1 (10 m × 40 cm Lane Following — Pure Pursuit):**

```bash
cd ~/autonomous_project_ws/PathFollowing-AMR && source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch amr_bringup hardware_robot.launch.py task:=1 variant:=hardware esp_mode:=microros controller_type:=pure_pursuit lane_width:=0.40 cruise_speed:=0.30 show_gui:=true
```

**Task 2 (10 m, Two 40 cm Lanes Obstacle Avoidance — Start in Right Lane: Right → Left → Right):**

```bash
cd ~/autonomous_project_ws/PathFollowing-AMR && source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch amr_bringup hardware_robot.launch.py task:=2 variant:=hardware esp_mode:=microros controller_type:=pure_pursuit lane_width:=0.40 cruise_speed:=0.30 show_gui:=true
```

### Terminal 3 (WSL2) — Arm & Start / Emergency Stop

**Arm motors & start driving:**

```bash
cd ~/autonomous_project_ws/PathFollowing-AMR && bash scripts_pi/start_robot.sh
```

**Emergency stop (anytime):**

```bash
cd ~/autonomous_project_ws/PathFollowing-AMR && bash scripts_pi/stop_robot.sh
```

### Terminal 4 (WSL2, Optional) — Live Monitoring

**Behavior state & events:**

```bash
source /opt/ros/jazzy/setup.bash && source ~/autonomous_project_ws/PathFollowing-AMR/install/setup.bash && ros2 topic echo /behavior/events
```

**Camera lane centering status:**

```bash
source /opt/ros/jazzy/setup.bash && source ~/autonomous_project_ws/PathFollowing-AMR/install/setup.bash && ros2 topic echo /lane/centering_status
```

### Single-Terminal Shortcut (Laptop — Runs Terminals 1 + 2 + 3 Together)

**Task 1:**

```bash
sudo modprobe -a cp210x ch341 cdc_acm uvcvideo; sudo chmod 666 /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null; cd ~/autonomous_project_ws/PathFollowing-AMR && bash scripts_pi/run_all.sh 1 microros 0.30 true
```

**Task 2:**

```bash
sudo modprobe -a cp210x ch341 cdc_acm uvcvideo; sudo chmod 666 /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null; cd ~/autonomous_project_ws/PathFollowing-AMR && bash scripts_pi/run_all.sh 2 microros 0.30 true
```

---

## Section 2 — Raspberry Pi + ESP32

### Terminal 1 (Pi) — micro-ROS Agent

```bash
cd ~/PathFollowing-AMR && bash scripts_pi/run_microros_agent.sh
```

### Terminal 2 (Pi) — Launch All Autonomy Nodes

**Task 1 (10 m × 40 cm Lane Following — Pure Pursuit):**

```bash
cd ~/PathFollowing-AMR && source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch amr_bringup hardware_robot.launch.py task:=1 variant:=hardware esp_mode:=microros controller_type:=pure_pursuit lane_width:=0.40 cruise_speed:=0.30 show_gui:=false
```

**Task 2 (10 m, Two 40 cm Lanes Obstacle Avoidance — Start in Right Lane: Right → Left → Right):**

```bash
cd ~/PathFollowing-AMR && source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch amr_bringup hardware_robot.launch.py task:=2 variant:=hardware esp_mode:=microros controller_type:=pure_pursuit lane_width:=0.40 cruise_speed:=0.30 show_gui:=false
```

### Terminal 3 (Pi) — Arm & Start / Emergency Stop

**Arm motors & start driving:**

```bash
cd ~/PathFollowing-AMR && bash scripts_pi/start_robot.sh
```

**Emergency stop (anytime):**

```bash
cd ~/PathFollowing-AMR && bash scripts_pi/stop_robot.sh
```

### Terminal 4 (Pi, Optional) — Live Monitoring

**Behavior state & events:**

```bash
source /opt/ros/jazzy/setup.bash && source ~/PathFollowing-AMR/install/setup.bash && ros2 topic echo /behavior/events
```

**Camera lane centering status:**

```bash
source /opt/ros/jazzy/setup.bash && source ~/PathFollowing-AMR/install/setup.bash && ros2 topic echo /lane/centering_status
```

### Single-Terminal Shortcut (Pi — Runs Terminals 1 + 2 + 3 Together)

**Task 1:**

```bash
cd ~/PathFollowing-AMR && bash scripts_pi/run_all.sh 1 microros 0.30 false
```

**Task 2:**

```bash
cd ~/PathFollowing-AMR && bash scripts_pi/run_all.sh 2 microros 0.30 false
```

---

## Section 3 — Serial Backup Mode (No micro-ROS Agent Needed)

Use this only if you uploaded `firmware/esp32_amr_controller/esp32_amr_controller.ino` instead of `esp32_amr_microros.ino` — skip Terminal 1 completely and run:

### Laptop — Task 1

```bash
sudo modprobe -a cp210x ch341 cdc_acm uvcvideo; sudo chmod 666 /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null; cd ~/autonomous_project_ws/PathFollowing-AMR && bash scripts_pi/run_all.sh 1 serial 0.30 true
```

### Laptop — Task 2

```bash
sudo modprobe -a cp210x ch341 cdc_acm uvcvideo; sudo chmod 666 /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null; cd ~/autonomous_project_ws/PathFollowing-AMR && bash scripts_pi/run_all.sh 2 serial 0.30 true
```

### Raspberry Pi — Task 1

```bash
cd ~/PathFollowing-AMR && bash scripts_pi/run_all.sh 1 serial 0.30 false
```

### Raspberry Pi — Task 2

```bash
cd ~/PathFollowing-AMR && bash scripts_pi/run_all.sh 2 serial 0.30 false
```
