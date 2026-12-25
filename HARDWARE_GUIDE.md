# Complete Hardware Deployment Guide (Raspberry Pi + ESP32 micro-ROS + Pure Pursuit)

This guide covers deploying the entire **MCT443s Autonomous Mobile Robot** onto real hardware for **Task 1 (10 m × 40 cm lane following)** and **Task 2 (10 m, two 40 cm lanes obstacle avoidance)**.

---

## 1. System Architecture

```text
┌────────────────────────────────────────────────────────────────────────────┐
│                   HIGH LEVEL — Raspberry Pi (ROS 2 Jazzy)                  │
│                                                                            │
│  USB Camera ──► camera_node (undistort) ──► lane_centering_node (IPM)      │
│                                                    │ /lane/estimate        │
│                                                    ▼                       │
│  micro-ros-agent  ──► /joint_states, /imu/data ──► base_driver ──► /odom   │
│  (or serial bridge)   /ultrasonic/{left,right} ──► obstacle_detector       │
│                                                    │ /obstacle/evidence    │
│                                                    ▼                       │
│                              behavior (Road-Frame EKF + Pure Pursuit +     │
│                                        Quintic Lane-Change State Machine)  │
│                                                    │ /cmd_vel              │
│                                                    ▼                       │
│                              base_driver ──► /wheel_cmd/{left,right}       │
└────────────────────────────────────────────────────┼───────────────────────┘
                                                     │ USB Serial (115200)
                                                     │ micro-ROS (or Serial)
┌────────────────────────────────────────────────────▼───────────────────────┐
│                LOW LEVEL — ESP32 (Arduino IDE, 100 Hz Loop)                │
│                                                                            │
│  • 4× Quadrature Encoders ──► 2-State Wheel Kalman Filter [theta, omega]   │
│  • MPU6050/MPU9250 I2C    ──► 2-State Heading+Bias Kalman Filter [psi, bg] │
│  • Dual HC-SR04 (alternating interrupts) ──► 1D Range Kalman Filter        │
│  • 100 Hz Closed-Loop PID + Feedforward DC Motor Speed Control             │
│  • 300 ms Hardware Safety Watchdog (cuts PWM to 0 if Pi stops sending)     │
└────────────────────────────────────────────────────────────────────────────┘
```

---

## 2. ESP32 Wiring Table (`firmware/esp32_amr_microros/config.h`)

| Subsystem | Signal | ESP32 GPIO | Notes |
|---|---|---:|---|
| **Left Motor (L298N)** | `ENA` (PWM) / `IN1` / `IN2` | `19` / `26` / `25` | `LEFT_MOTOR_SIGN = +1`, 1 kHz PWM |
| **Right Motor (L298N)** | `ENB` (PWM) / `IN3` / `IN4` | `18` / `4` / `27` | `RIGHT_MOTOR_SIGN = 1` (flip to `-1` if reversed), common GND |
| **Left Encoder** | `CH A` / `CH B` | `34` / `35` | Input-only pins (`INPUT` mode), 4× quadrature interrupts |
| **Right Encoder** | `CH A` / `CH B` | `32` / `33` | 3.3 V sensor signals, 4× quadrature interrupts |
| **IMU (MPU6500/6050)** | `SDA` / `SCL` | `21` / `22` | 3.3 V power, 100 kHz I2C, auto-probes `0x68`/`0x69` (`WHO_AM_I=0x70/0x68`) |
| **Left HC-SR04** | `TRIG` / `ECHO` | `16` / `13` | **CRITICAL:** put **1 kΩ + 2 kΩ voltage divider** on 5 V `ECHO` → 3.3 V! |
| **Right HC-SR04** | `TRIG` / `ECHO` | `23` / `17` | **CRITICAL:** put **1 kΩ + 2 kΩ voltage divider** on 5 V `ECHO` → 3.3 V! |
| **Status LED** | Built-in LED | `2` | Slow = waiting agent, medium = ROS connected, fast = driving |

> **HC-SR04 Voltage Divider (Mandatory for ESP32):**
> ```text
> HC-SR04 ECHO (5V) ──[ 1 kΩ ]──┬──► ESP32 GPIO 34 or 35 (~3.3V)
>                               └──[ 2 kΩ ]──► GND
> ```
> Never connect 5 V HC-SR04 `ECHO` directly to an ESP32 GPIO pin.

---

## 3. Flash ESP32 in Arduino IDE (micro-ROS)

### A. Recommended: micro-ROS Firmware (`firmware/esp32_amr_microros/`)

1. **Install ESP32 Board Support in Arduino IDE:**
   - *Tools → Board → Boards Manager* → search **`esp32`** by Espressif Systems.
   - Install **`2.0.17`** *(recommended for `micro_ros_arduino` prebuilt binaries — ESP32 Core 3.x can cause linker errors with precompiled `micro_ros_arduino` ZIPs)*.
2. **Install `micro_ros_arduino` library (Jazzy release):**
   - Download the **Jazzy** `.zip` from `https://github.com/micro-ROS/micro_ros_arduino/releases`.
   - In Arduino IDE: *Sketch → Include Library → Add .ZIP Library…* and select the downloaded `.zip`.
   - *(No MPU6050 library needed — our `imu_mpu6050.h` uses built-in `Wire.h` directly!)*
3. **Open & configure:**
   - Open `PathFollowing-AMR/firmware/esp32_amr_microros/esp32_amr_microros.ino` in Arduino IDE (all 6 `.h` tabs open automatically).
   - Edit `config.h`:
     - `TICKS_PER_WHEEL_REV` (rotate one wheel 10 full turns, divide total ticks by 10)
     - `WHEEL_RADIUS_M` & `WHEEL_TRACK_M` (must match `src/amr_description/config/geometry_hardware.yaml`)
     - `MOTOR_DRIVER_TYPE` (`DRIVER_L298N`, `DRIVER_BTS7960`, or `DRIVER_TB6612`)
     - `LEFT_MOTOR_SIGN`, `RIGHT_MOTOR_SIGN`, `LEFT_ENC_SIGN`, `RIGHT_ENC_SIGN`
4. **Upload:**
   - Select **Board: `ESP32 Dev Module`**, select your COM/USB port, click **Upload**.
   - Keep the robot **still for 2 seconds** after power-on while the MPU6050 measures its startup gyro bias.

### B. Zero-Library Fallback Firmware (`firmware/esp32_amr_controller/`)

If you ever hit a `micro_ros_arduino` version issue on Arduino IDE, open `firmware/esp32_amr_controller/esp32_amr_controller.ino` instead — it uses **zero third-party libraries**, runs the exact same 3 Kalman filters & 100 Hz PID, and connects via `esp_mode:=serial` on the Pi!

---

## 4. Copy-Paste Setup on Raspberry Pi (Ubuntu 24.04 + ROS 2 Jazzy)

1. **Copy this entire `PathFollowing-AMR` folder onto the Raspberry Pi** (via `git clone`, `scp`, or USB drive):
   ```bash
   scp -r /home/mohamed/autonomous_project_ws/PathFollowing-AMR pi@<PI_IP>:~/
   # Also copy your calibrated camera YAML files if calibrated on the same USB camera:
   scp -r ~/.ros/amr_hardware pi@<PI_IP>:~/.ros/
   ```
2. **Run one-time Pi setup & build:**
   ```bash
   cd ~/PathFollowing-AMR
   bash scripts_pi/setup_pi.sh
   ```
   *(Log out and SSH back in once so `video` and `dialout` permissions take effect.)*
3. **Install `micro-ros-agent` on Raspberry Pi (for `esp_mode:=microros`):**
   - **Option A — Docker (fastest, 1 command):**
     ```bash
     sudo apt install -y docker.io && sudo usermod -aG docker $USER
     # run_microros_agent.sh automatically uses microros/micro-ros-agent:jazzy
     ```
   - **Option B — Build native `micro_ros_agent` on Pi:**
     ```bash
     mkdir -p ~/microros_ws/src && cd ~/microros_ws
     git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
     source /opt/ros/jazzy/setup.bash
     colcon build && source install/local_setup.bash
     ros2 run micro_ros_setup create_agent_ws.sh
     ros2 run micro_ros_setup build_agent.sh
     ```
4. **Update your physical robot dimensions** in `src/amr_description/config/geometry_hardware.yaml` (`wheel_radius`, `wheel_separation`, `chassis`, `ultrasonic`), and run **Stage 2 lane calibration** once the camera is mounted on the physical robot:
   ```bash
   source /opt/ros/jazzy/setup.bash && source ~/PathFollowing-AMR/install/setup.bash
   ros2 launch amr_bringup hardware_calibrate_lanes.launch.py \
       device_index:=0 lane_width:=0.40 cal_x_near:=0.35 cal_x_far:=0.95
   ```

---

## 5. Bench Check (Wheels Lifted Off the Floor!)

1. **Terminal 1 (Pi) — Start micro-ROS agent** (skip if using `esp_mode:=serial`):
   ```bash
   cd ~/PathFollowing-AMR && bash scripts_pi/run_microros_agent.sh
   ```
   Verify all ESP32 topics appear:
   ```bash
   ros2 topic list   # should show /joint_states, /imu/data, /ultrasonic/left, /ultrasonic/right
   ```
2. **Verify encoder & IMU signs:**
   - Spin left & right wheels **forward** by hand → both positions in `ros2 topic echo /joint_states` must **increase**. (If negative, flip `LEFT_ENC_SIGN` or `RIGHT_ENC_SIGN` in `config.h`.)
   - Rotate robot **counter-clockwise (left)** → `angular_velocity.z` in `ros2 topic echo /imu/data` must be **positive**. (If negative, flip `IMU_Z_SIGN` in `config.h`.)
   - Hold a box 50 cm in front of left/right HC-SR04 → `ros2 topic echo /ultrasonic/left` and `/ultrasonic/right` should read `~0.50` m, and `inf` when clear.

---

## 6. Running Task 1 & Task 2 on Competition Day

### Task 1 — Straight Single-Lane Following (10 m × 40 cm, Pure Pursuit)

- **Terminal 1 (Pi):** `bash scripts_pi/run_microros_agent.sh`
- **Terminal 2 (Pi):** `bash scripts_pi/run_task1.sh` *(motors stay disabled until you run `start_robot.sh`!)*
- Check camera sees both black lanes (`ros2 topic echo /lane/centering_status --once` → `num_boundaries: 2`, `lane_width_cm ≈ 40`).
- **Terminal 3 (Pi) — GO:** `bash scripts_pi/start_robot.sh`
- **Emergency Stop anytime:** `bash scripts_pi/stop_robot.sh`

### Task 2 — Two-Lane Obstacle Avoidance (10 m, 2 × 40 cm lanes, Pure Pursuit)

- Place robot centered in the **RIGHT lane** (start line).
- **Terminal 1 (Pi):** `bash scripts_pi/run_microros_agent.sh`
- **Terminal 2 (Pi):** `bash scripts_pi/run_task2.sh`
- **Terminal 3 (Pi) — GO:** `bash scripts_pi/start_robot.sh`
- Watch live decisions: `ros2 topic echo /behavior/events`
  - Expected sequence: `START` → `OBSTACLE_DETECTED` (box 1, right lane) → `LANE_CHANGE_START` → `LANE_CHANGE_DONE` → `LANE_ACQUIRED` (left lane) → `ARMED` → `OBSTACLE_DETECTED` (box 2, left lane) → `LANE_CHANGE_START` → `LANE_CHANGE_DONE` → `LANE_ACQUIRED` (right lane) → `FINISHED` → `STOPPED`.

> **Tuning tips (`src/amr_bringup/config/hardware/autonomy_hardware.yaml`):**
> - **Pure Pursuit oscillation:** increase `lookahead_min` (e.g. `0.28 → 0.35`) or `lookahead_gain`.
> - **Pure Pursuit sluggish / cuts corners on lane change:** decrease `lookahead_min` (e.g. `0.28 → 0.22`).
> - **Faster competition time (bonus marks!):** once tracking cleanly at `0.35 m/s`, step `cruise_speed` up gradually (`0.45`, `0.55`, `0.65 m/s`).
> - **Offline bench test without ESP32 or webcam:**
>   `ros2 launch amr_bringup hardware_robot.launch.py task:=1 esp_mode:=mock source_type:=synthetic`
