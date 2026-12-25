<h1 align="center">PathFollowing-AMR 🤖🛣️</h1>
<p align="center"><strong>Camera lane following · Ultrasonic obstacle avoidance · Sensor-triggered lane switching</strong><br>
MCT443s Design of Autonomous Systems · Ain Shams University · Faculty of Engineering · Mechatronics Engineering · Fall 2026</p>

<p align="center">
  <a href="#-get-started">Get started</a> ·
  <a href="#-real-hardware-runs">🤖 Hardware runs</a> ·
  <a href="media/hardware_task1.mp4">▶ Hardware Task 1 (44 s)</a> ·
  <a href="media/hardware_task2.mp4">▶ Hardware Task 2 (63 s)</a> ·
  <a href="media/AMR-Task1.mp4">▶ Sim Task 1 (39 s)</a> ·
  <a href="media/AMR-Task2.mp4">▶ Sim Task 2 (37 s)</a> ·
  <a href="#-hardware-stack">Hardware stack</a> ·
  <a href="#-how-it-works">How it works</a> ·
  <a href="#-team">Meet the team</a>
</p>

<p align="center">
  <img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white">
  <img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-F58113">
  <img alt="ESP32 micro-ROS" src="https://img.shields.io/badge/ESP32-micro--ROS-E7352C?logo=espressif&logoColor=white">
  <img alt="Python 3.12" src="https://img.shields.io/badge/Python-3.12-163747?logo=python&logoColor=white">
  <img alt="OpenCV" src="https://img.shields.io/badge/OpenCV-IPM_lanes-5C3EE8?logo=opencv&logoColor=white">
  <img alt="MIT License" src="https://img.shields.io/badge/License-MIT-163747">
</p>

## 🎬 Both tasks, start to finish

A differential-drive robot, modelled from our SolidWorks CAD, drives a 10 m taped road in Gazebo:

- **Task 1:** it starts turned 90° away from the lane, rotates until the camera sees both tape lines lined up, then follows the lane centre to the finish.
- **Task 2:** two ultrasonic sensors spot a box ahead, so it switches to the left lane, then back to the right lane at the second box.

No lane change is timed. Each one starts from a sensor detection and ends after a fixed distance of travel.

| Task 1 · Lane following (visual-search start) | Task 2 · Obstacle avoidance with lane switching |
|:---:|:---:|
| <a href="media/AMR-Task1.mp4"><img src="media/task1_preview.gif" width="420" alt="Task 1: the robot rotates to find the lane, then follows it to the finish"></a> | <a href="media/AMR-Task2.mp4"><img src="media/task2_preview.gif" width="420" alt="Task 2: the robot detects two boxes and switches lanes twice"></a> |
| [▶ Watch the full Task 1 run](media/AMR-Task1.mp4) | [▶ Watch the full Task 2 run](media/AMR-Task2.mp4) |

Each recording shows Gazebo (left), RViz with the sonar cones and camera debug view (right), and the live `/behavior/events` log (terminal). The previews play about 2× faster than real time.

[Download Sim Task 1 MP4](https://raw.githubusercontent.com/MohamedElkhateb05/PathFollowing-AMR/main/media/AMR-Task1.mp4) · [Download Sim Task 2 MP4](https://raw.githubusercontent.com/MohamedElkhateb05/PathFollowing-AMR/main/media/AMR-Task2.mp4)

## 🤖 Real hardware runs

The same ROS 2 autonomy core deployed onto our physical **35 cm-wide differential-drive robot** (ESP32 + micro-ROS low-level controller, onboard ROS 2 Jazzy high-level stack, USB webcam, MPU6500 IMU, 4× quadrature encoders, and dual HC-SR04 ultrasonics) driving real **40 cm black electrical-tape lanes** on a glossy granite corridor floor:

- **Hardware Task 1:** single-lane black-tape following using calibrated ground-plane IPM vision, Road-Frame EKF, and Adaptive-Lookahead Pure Pursuit.
- **Hardware Task 2:** two-lane ultrasonic-triggered obstacle avoidance around two corridor boxes using debounced dual-sonar detection and smooth quintic S-curve lane switching.

| Hardware Task 1 · Real 40 cm lane following | Hardware Task 2 · Real obstacle avoidance & lane switching |
|:---:|:---:|
| <a href="media/hardware_task1.mp4"><img src="media/hardware_task1_preview.gif" width="260" alt="Real hardware Task 1: physical AMR following a 40 cm black-tape corridor lane"></a> | <a href="media/hardware_task2.mp4"><img src="media/hardware_task2_preview.gif" width="260" alt="Real hardware Task 2: physical AMR detecting obstacle boxes and switching lanes"></a> |
| [▶ Watch full Hardware Task 1 run (44 s)](media/hardware_task1.mp4) | [▶ Watch full Hardware Task 2 run (63 s)](media/hardware_task2.mp4) |

[Download Hardware Task 1 MP4](https://raw.githubusercontent.com/MohamedElkhateb05/PathFollowing-AMR/main/media/hardware_task1.mp4) · [Download Hardware Task 2 MP4](https://raw.githubusercontent.com/MohamedElkhateb05/PathFollowing-AMR/main/media/hardware_task2.mp4) · [Hardware Deployment Guide](HARDWARE_GUIDE.md) · [Terminal Run Commands](RUN_COMMANDS.md)

## 👁 What the robot sees

These are the robot's own camera frames, recorded live during two scored runs, with the lane detector's output drawn on top.

| Task 1 · camera view | Task 2 · camera view |
|:---:|:---:|
| <a href="media/camera_task1.mp4"><img src="media/camera_task1.gif" width="400" alt="Robot camera in Task 1: NO LANE while searching, then both tape lines locked during lane following"></a> | <a href="media/camera_task2.mp4"><img src="media/camera_task2.gif" width="400" alt="Robot camera in Task 2: the box grows ahead, one boundary is tracked during each lane change"></a> |
| [▶ Camera MP4 (28 s)](media/camera_task1.mp4) | [▶ Camera MP4 (26 s)](media/camera_task2.mp4) |

How to read the overlay:

- **Green lines:** the tape lines found in this frame, fitted in the bird's-eye view.
- **Cyan line:** the estimated lane centre.
- **Black inset (bottom right):** the bird's-eye view the detector works in.
- **Red text (top):** what is published on `/lane/estimate`:
  - `e`: offset from the lane centre in metres;
  - `psi`: heading relative to the lane in degrees;
  - `c`: confidence;
  - `n`: number of boundaries seen.
- **Bottom bar:** the task, the simulation time and the behaviour state.

What to watch for:

- **Task 1.** `NO LANE` shows while the robot searches. Once both lines lock, `c = 1.00` and `e` stays within ±2 mm.
- **Task 2.** The box grows in the middle of the view until the sonars trigger. During each `LANE_CHANGE` only one boundary is visible (`n` and `c` drop), and the EKF carries the estimate until the target lane is acquired.

The previews play at 2× speed. These recordings come from the runs in [`evidence/report_runs/`](evidence/report_runs/). Record your own with `evaluate:=true record_video:=true`.

## 📊 Results at a glance

Latest code, 0.60 m demonstration lanes. Three seeds per task, scored automatically against Gazebo ground truth:

| Task 1 runs | Task 2 runs | Task 1 time | Task 2 time | Lane-centre error | Obstacle clearance | Collisions |
|:--:|:--:|:--:|:--:|:--:|:--:|:--:|
| **3 / 3 clean** | **3 / 3 clean** | **22.98 s** | **24.66–24.70 s** | **0.8–1.3 mm RMS** | **22.8–23.2 cm** | **0** |
| visual-search start | right → left → right | 10 m track | 10 m track | during lane following | closest approach | all runs |

The state estimator tracks the robot's lateral position to about **1.4 mm RMSE**, and **100 %** of its errors lie inside its own ±2σ bound. All **30 automated tests pass**.

<p align="center"><img src="docs/figures/latest_task2_paths.png" width="900" alt="Task 2 paths of three seeds at true scale"></p>

📁 [All runs behind this table](evidence/verify_timing_fix/) · [Run summary](evidence/verify_timing_fix/summary.txt) · [Rerun script](evidence/verify_timing_fix/run_all.sh)

## 📑 Contents

- [Real hardware runs](#-real-hardware-runs)
- [What the robot sees](#-what-the-robot-sees)
- [Project overview](#-project-overview)
- [Get started](#-get-started)
- [Demo guide](#-demo-guide): [One-command demo](#one-command-demo) · [Scenario tests](#scenario-tests) · [Troubleshooting](#troubleshooting)
- [How it works](#-how-it-works): [Robot model](#robot-model) · [Odometry](#kinematics-and-odometry) · [Lane detection](#camera-lane-detection) · [Obstacle detection](#obstacle-detection) · [EKF](#state-estimation-road-frame-ekf) · [Control and state machine](#control-and-state-machine)
- [Hardware stack](#-hardware-stack): [Architecture](#hardware-architecture) · [ESP32 firmware & wiring](#esp32-low-level-firmware--wiring) · [Camera calibration & vision](#two-stage-camera-calibration--glare-adaptive-vision) · [Running on hardware](#running-on-real-hardware)
- [Evidence](#-evidence): [Robustness scenarios](#robustness-scenarios) · [Estimation accuracy](#estimation-accuracy) · [ROS graph](#ros-graph)
- [Equations used](#-equations-used)
- [Repository structure](#-repository-structure)
- [Limitations](#-limitations)
- [Team](#-team)

---

## 📋 Project overview

The course asks for an autonomous mobile robot that is fully simulated in ROS 2 and deployed onto physical hardware. The robot must handle two tasks on a straight 10 m road made of black electrical tape.

| Task | What the robot must do | Sensors used | Simulation | Real Hardware |
|------|------------------------|--------------|------------|---------------|
| **Task 1** · Lane following | Follow the lane centre, hold heading, finish without leaving the lane | Camera, IMU, wheel encoders | ✅ 3/3 clean | ✅ [Verified (44 s)](media/hardware_task1.mp4) |
| **Task 2** · Obstacle avoidance | Start in the right lane, pass box 1 (right → left), pass box 2 (left → right), and finish | Camera, IMU, encoders, 2 × ultrasonic | ✅ 3/3 clean | ✅ [Verified (63 s)](media/hardware_task2.mp4) |

### How the system runs

```mermaid
flowchart LR
    subgraph SIM["Gazebo Harmonic (simulated world)"]
        W["World: tapes and boxes<br/>generated per run"]
        R["CAD robot<br/>camera · IMU · wheel joints"]
    end

    subgraph AUT["amr_autonomy (same code for sim and hardware)"]
        LD["lane_detector<br/>IPM + tape-line fitting"]
        OD["obstacle_detector<br/>2-sonar debounce"]
        BH["behavior<br/>EKF · state machine · controller"]
        BD["base_driver<br/>kinematics · odometry"]
    end

    US["ultrasonic_sim<br/>sonar model"]

    R -- "/camera/image_raw 20 Hz" --> LD
    R -- "/imu/data 100 Hz" --> BD
    R -- "/joint_states (encoders)" --> BD
    W -. "box geometry" .-> US
    US -- "/ultrasonic/left, right 15 Hz" --> OD
    LD -- "/lane/estimate" --> BH
    OD -- "/obstacle/evidence" --> BH
    BD -- "/odom 50 Hz" --> BH
    BH -- "/cmd_vel 50 Hz" --> BD
    BD -- "/wheel_cmd/left, right" --> R
```

> [!IMPORTANT]
> The autonomy nodes **never read simulator ground truth**, and `test_no_ground_truth.py` enforces this. Truth is used only by `ultrasonic_sim`, to synthesise noisy sonar echoes, and by the `evaluator`, to score each run.

---

## 🚀 Get started

You need Ubuntu 24.04 (native or WSL2), **ROS 2 Jazzy** and **Gazebo Harmonic**.

### 1. Install the dependencies

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
     ros-jazzy-rqt-graph ros-jazzy-rqt-image-view python3-opencv python3-pytest
```

### 2. Clone, build and test

```bash
git clone https://github.com/MohamedElkhateb05/PathFollowing-AMR.git ~/AMR
cd ~/AMR
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
python3 -m pytest -q src
# 30 passed
```

> [!NOTE]
> Run `source /opt/ros/jazzy/setup.bash && source ~/AMR/install/setup.bash` in every new terminal. With `--symlink-install`, Python edits take effect without a rebuild. A new launch file, message or executable needs `colcon build` again.

### 3. Launch a task

```bash
ros2 launch amr_bringup demo.launch.py task:=1 vision_demo:=true   # Task 1
ros2 launch amr_bringup demo.launch.py task:=2                     # Task 2
```

Press **Ctrl+C once** to stop.

---

## 🖥 Demo guide

### One-command demo

`demo.launch.py` opens everything the examiner needs to see:

- **Gazebo:** the world and the robot.
- **RViz:** the robot model, TF frames, both sonar cones, the odometry trail, the planned lane-change path and the obstacle memory.
- **`rqt_graph`:** the live node and topic graph.
- **Two image viewers:** the raw camera and the processed lane image.

It runs with 0.60 m lanes and seed 1. To watch each decision as it happens, run this in a second terminal:

```bash
ros2 topic echo /behavior/events
```

<p align="center">
  <img src="docs/screenshots/task1_search.jpg" width="420" alt="Task 1 search: the robot rotates while RViz shows the sonar cones">
  <img src="docs/screenshots/task1_driving.jpg" width="420" alt="Task 1 driving along the lane">
</p>
<p align="center">
  <img src="docs/screenshots/task2_lane_change.jpg" width="420" alt="Task 2 first lane change around the box">
  <img src="docs/screenshots/task2_second_change.jpg" width="420" alt="Task 2 returning to the right lane">
</p>
<p align="center"><em>Top: Task 1 visual search, then lane following. Bottom: Task 2 passing the first box, then returning to the right lane.</em></p>

What to watch for:

1. **Task 1.** The robot turns clockwise in place. Once **5 camera frames in a row** show two parallel boundaries 0.60 m apart, it emits `START` and drives.
2. **Task 2.** When both sonars read below 1.2 m three times in a row and agree within 0.15 m, the log shows `OBSTACLE_DETECTED` and `LANE_CHANGE_START`. The orange path in RViz is the 1.1 m quintic lane change.
3. **`rqt_graph`.** Choose **Nodes/Topics (all)** and refresh. Follow the chain camera → `lane_detector` → `/lane/estimate` → `behavior` → `/cmd_vel` → `base_driver` → `/wheel_cmd`.

### Scenario tests

`sim.launch.py` has options for moving boxes and injecting faults. Each scored run writes `result.json`, `events.json` and a full `trace.csv` to its `run_dir`.

```bash
mkdir -p ~/amr_runs
ros2 launch amr_bringup sim.launch.py task:=2 lane_width:=0.60 seed:=1 evaluate:=true run_dir:=$(mktemp -d ~/amr_runs/t2.XXXX)
ros2 launch amr_bringup sim.launch.py task:=2 lane_width:=0.60 obstacle_1_x:=5.5 evaluate:=true run_dir:=$(mktemp -d ~/amr_runs/moved.XXXX)
ros2 launch amr_bringup sim.launch.py task:=2 lane_width:=0.60 obstacle_1_x:=none evaluate:=true run_dir:=$(mktemp -d ~/amr_runs/removed.XXXX)
ros2 launch amr_bringup sim.launch.py task:=2 lane_width:=0.60 extra_obstacles:=left@3.6 evaluate:=true run_dir:=$(mktemp -d ~/amr_runs/blocked.XXXX)
ros2 launch amr_bringup sim.launch.py task:=2 lane_width:=0.60 fault_stale_channel:=left fault_stale_after_x:=2.0 evaluate:=true run_dir:=$(mktemp -d ~/amr_runs/stale.XXXX)
```

<details>
<summary>Show every launch argument</summary>

| Argument | Default | Meaning |
|---|---|---|
| `task` | `2` | `1` = lane following, `2` = obstacle avoidance |
| `lane_width` | `0.40` | Lane centre spacing in metres (allowed 0.30–0.80); the demo uses `0.60` |
| `vision_demo` | `false` | Task 1 only: start facing 90° left and find the lane with the camera |
| `variant` | `cad` | `cad` = our robot, `proxy` = narrow stand-in |
| `gui`, `rviz` | `false` | Open the Gazebo GUI and RViz |
| `evaluate` | `false` | Score the run against ground truth and stop when it ends |
| `record_video` | `false` | Save the camera debug video (needs `evaluate:=true`) |
| `run_dir` | `/tmp/amr_sim/task<N>` | Output folder for the world, scene and results |
| `obstacle_1_x`, `obstacle_2_x` | `default` | Move a box (metres) or remove it (`none`) |
| `extra_obstacles` | empty | Extra boxes, for example `left@3.6,right@6.0` |
| `fault_stale_channel`, `fault_stale_after_x` | none | Silence a sonar (`left`, `right` or `both`) after a given x |
| `seed` | `0` | Seed for the sensor noise |
| `autonomy` | `true` | `false` runs the driver and perception only (manual `/cmd_vel`) |

</details>

### Troubleshooting

| Symptom | What to check |
|---|---|
| Gazebo window is black (WSLg) | Run `export LIBGL_ALWAYS_SOFTWARE=1` and relaunch, or use `gui:=false rviz:=true` |
| Robot doesn't move | Run `ros2 topic echo /behavior/state`. `WAIT_READY` means a sensor isn't fresh yet or there aren't 10 camera fixes yet |
| `SAFE_STOP:<reason>` in the log | This is the designed fail-safe. The event names the reason and each sensor's age |
| `RCLError` traceback after Ctrl+C | A known rclpy shutdown message; the nodes have already exited |
| Gazebo closes unexpectedly | Don't run `tools/run_eval.sh` or `tools/check_interfaces.sh` during a demo: they `pkill` every Gazebo process |
| Tracking looks rough | Close other heavy programs. Under heavy CPU overload the error grows from about 1 mm to 2–3 mm RMS |

---

## 🧠 How it works

### Robot model

The URDF comes straight from our SolidWorks assembly (`amr_description`):

- **Drive:** two rear driven wheels and a front caster.
- **Wheels:** radius r = 0.0321 m, track b = 0.3538 m.
- **Mass properties:** 3.602 kg, with the full inertia tensor from the CAD.
- **Geometry split:** visuals are 8 CAD STL parts. Collision uses a simple box, cylinders and a sphere, for stable contact.

<p align="center">
  <img src="docs/figures/fig_robot_labelled.png" width="430" alt="Labelled CAD robot in Gazebo">
  <img src="docs/figures/fig_topview.png" width="430" alt="Dimensioned top view">
</p>

| Sensor | Mount (x, y, z) [m] | Simulated as | Rate | Noise |
|---|---|---|---|---|
| Camera | (0.266, −0.0075, 0.247) | Gazebo camera, 320×240, 74° FOV | 20 Hz | Gaussian, σ = 0.007 |
| IMU (gyro z) | axle midpoint | Gazebo IMU | 100 Hz | σ = 0.002 rad/s, bias 0.0005 rad/s |
| Wheel encoders | both wheels | `/joint_states` positions | ≈1 kHz | each increment × N(1, 0.02²) |
| 2 × HC-SR04 | (0.273, +0.051 / −0.061, 0.161) | 15-ray 24° cone, 0.02–2.0 m | 15 Hz each | σ = 5 mm + 1 % of range, 3 mm steps, 2 % dropouts |

### Kinematics and odometry

`base_driver` turns `/cmd_vel` into wheel speeds and integrates the encoders and the gyro into `/odom`.

- **Heading:** a complementary filter, Δψ = 0.95 (g − bias) Δt + 0.05 Δψ<sub>enc</sub>.
- **Gyro fallback:** if the gyro data are more than 0.2 s old, it uses the encoders alone.
- **Gyro bias:** learned while the robot stands still.

<details>
<summary>Worked example from a recorded lane change</summary>

At t = 7.500 s the controller sent v = 0.3995 m/s and ω = 1.1264 rad/s:

- ω<sub>L</sub> = (0.3995 − 1.1264 × 0.1769) / 0.0321 = **6.238 rad/s**
- ω<sub>R</sub> = (0.3995 + 0.1993) / 0.0321 = **18.653 rad/s**

The recorded `/wheel_cmd/left` and `/wheel_cmd/right` were 6.2377 and 18.6531 rad/s.

</details>

### Camera lane detection

`lane_detector` does **not** use a Hough transform. Each frame goes through these steps:

1. **Bird's-eye view (inverse perspective mapping).** The image is projected onto a 5 mm floor grid, 0.8–1.7 m ahead and ±0.7 m wide, using the camera intrinsics K and the TF extrinsics.
2. **Dark-tape threshold:** min(90, 0.55 × median brightness), so it adapts to lighting.
3. **Clean-up:** a 2×2 morphological opening that does not shift the mask.
4. **Tape runs:** in each of 10 row bands, keep dark runs whose width matches the tape (7.6–76 mm), which rejects the side of a box.
5. **Lines:** link the runs into tracks and fit y = a + b·x by least squares. Reject bad fits.
6. **Output:** offset e, heading ψ = −atan b, and a confidence of 1.0 (two boundaries) or 0.6 (one).

<p align="center"><img src="docs/figures/fig_perception_follow.png" width="880" alt="Lane detection steps on a real frame"></p>
<p align="center"><em>The pipeline on a recorded frame. Replaying it offline reproduces the published <code>/lane/estimate</code> exactly.</em></p>

### Obstacle detection

- **Hit and release:** each sonar must give 3 readings in a row below 1.2 m to count as a hit, and 3 above to release it.
- **AHEAD:** both channels hit and their ranges agree within 0.15 m.
- **One side only:** an object in the adjacent lane gives LEFT_ONLY or RIGHT_ONLY, which never starts a lane change.

<p align="center"><img src="docs/figures/fig_walkthrough_chain.png" width="760" alt="One lane change from echo to wheel"></p>
<p align="center"><em>One real lane change, from echo to wheel, recorded with <code>ros2 bag</code>: raw sonar ranges → AHEAD → <code>/cmd_vel</code> → wheel commands and measured wheel speeds.</em></p>

### State estimation: road-frame EKF

The `behavior` node runs an extended Kalman filter on the state [x, y, ψ] in road coordinates.

- **Predict:** from the odometry increments.
- **Correct:** the camera measures y and ψ.
  - Measurement noise R = diag(0.008², 0.012²) / confidence².
  - Validation gate: 0.12 m. Minimum confidence: 0.5.
  - Joseph-form covariance update.
- **Along-track position:** the x row of the gain is forced to zero, because parallel tape has no along-track landmark.

### Control and state machine

- **Lateral control (Stanley-like):** ψ<sub>des</sub> = ψ<sub>ref</sub> − atan(2e<sub>y</sub> / (v + 0.2)).
- **Yaw rate:** ω = 4(ψ<sub>des</sub> − ψ) + vκ, followed by gyro damping.
- **Speed:** 0.45 m/s cruise and 0.40 m/s during a lane change.
- **Lane change:** a quintic profile over **1.1 m of travel**.

<p align="center"><img src="docs/figures/fig_state_machine.png" width="900" alt="Behaviour state machine with its guards"></p>

```mermaid
sequenceDiagram
    participant S as Sonars (L, R)
    participant O as obstacle_detector
    participant B as behavior
    participant D as base_driver
    participant W as Wheels
    S->>O: 3 readings in a row < 1.2 m on each side
    O->>B: AHEAD (|rL − rR| ≤ 0.15 m)
    Note over B: armed and target lane free?<br/>OBSTACLE_DETECTED, LANE_CHANGE_START
    B->>D: /cmd_vel follows the quintic y_ref(x)
    D->>W: ω_L, ω_R = (v ∓ ωb/2) / r
    Note over B: after 1.1 m of travel: LANE_CHANGE_DONE
    Note over B: camera confirms target lane: LANE_ACQUIRED
    Note over B: after 0.25 m and both sonars clear: ARMED
```

> [!TIP]
> **Every manoeuvre is triggered by sensors or by distance, never by time.**
>
> | Decision | Trigger |
> |---|---|
> | Start | 10 consecutive camera fixes |
> | Visual search gives up | One measured turn (2π rad) |
> | Lane change starts | A fresh sonar AHEAD detection |
> | Lane change ends | 1.1 m of travel |
> | Re-arm for the next obstacle | 0.25 m of travel and both sonars clear |
> | Finish | 10 m of travel |
>
> Time appears only in safety checks: sensor-freshness timeouts that must persist for 3 control ticks, and a 30 s watchdog on the search.

---

## 🔧 Hardware stack

The physical robot runs a split **High-Level (ROS 2 Jazzy on Laptop WSL2 or Raspberry Pi) + Low-Level (ESP32 micro-ROS)** architecture while sharing the exact same `base_driver`, `obstacle_detector`, and `behavior_core` state machine / Road-Frame EKF used in simulation.

### Hardware architecture

```mermaid
flowchart LR
    subgraph HL["High Level — Laptop (WSL2) or Raspberry Pi (ROS 2 Jazzy)"]
        CAM["camera_node<br/>V4L2 MJPG + undistort"]
        LC["lane_centering_node<br/>calibrated IPM + glare-adaptive mask"]
        OD["obstacle_detector<br/>2-sonar debounce"]
        BD["base_driver<br/>kinematics · /odom · safety gate"]
        BH["behavior<br/>Road-Frame EKF · Pure Pursuit · S-curve"]
    end

    subgraph LL["Low Level — ESP32 (100 Hz Arduino + micro-ROS)"]
        ENC["4x Encoders<br/>2-state Wheel KFs"]
        IMU["MPU6500 I2C<br/>2-state Heading KF + ZUPT"]
        US["2x HC-SR04 ISRs<br/>1D Range KFs + EMI filter"]
        PID["100 Hz PID + FF<br/>L298N PWM + 300 ms watchdog"]
    end

    CAM -- "/camera/image_raw" --> LC
    LC -- "/lane/estimate" --> BH
    ENC -- "/joint_states" --> BD
    IMU -- "/imu/data" --> BD
    IMU -- "/imu/data" --> BH
    US -- "/ultrasonic/left, right" --> OD
    OD -- "/obstacle/evidence" --> BH
    BD -- "/odom" --> BH
    BH -- "/cmd_vel" --> BD
    BD -- "/wheel_cmd/left, right" --> PID
```

### ESP32 low-level firmware & wiring

Primary firmware lives in [`firmware/esp32_amr_microros/`](firmware/esp32_amr_microros/) (Arduino IDE + `micro_ros_arduino` Jazzy over USB Serial @ 115200 baud), with a zero-library framed serial fallback in [`firmware/esp32_amr_controller/`](firmware/esp32_amr_controller/) paired with `esp32_bridge_node`.

- **100 Hz real-time control & 5 per-sensor Kalman filters** ([`kalman_filters.h`](firmware/esp32_amr_microros/kalman_filters.h), [`motor_pid.h`](firmware/esp32_amr_microros/motor_pid.h)):
  - `g_kf_left`, `g_kf_right`: 2-state `[θ, ω]` wheel-encoder Kalman filters on 4× quadrature interrupts.
  - `g_kf_heading`: 2-state `[ψ, gyro_bias]` MPU6500 heading Kalman filter + 1D gyro-rate filter with standstill ZUPT bias tracking (tuned from 15-min IMU characterization).
  - `kf_left`, `kf_right`: alternating non-blocking dual HC-SR04 1D range Kalman filters (`ultrasonic_hcsr04.h`) with dual-core-safe spinlock (`portMUX_TYPE`), `< 115 µs` motor-EMI glitch rejection, stuck-`ECHO` pin auto-recovery, and `clear_streak` filtering.
  - Closed-loop PID + feedforward motor velocity control with a **300 ms hardware watchdog** that cuts PWM if commands stop arriving.
- **micro-ROS transport hardening** ([`esp32_amr_microros.ino`](firmware/esp32_amr_microros/esp32_amr_microros.ino)): staggered 4-slot round-robin telemetry (12.5 Hz per topic, ~63% of 115200 baud) with 1 KB UART buffers, non-blocking RX spin (`Serial.available() > 0` + timeout `0`), and `micros()`-anchored ROS timestamps.

| Subsystem | Hardware / Spec | ESP32 GPIO (`config.h`) | Key Notes |
|---|---|---|---|
| **Chassis geometry** | 35 cm overall width (for 40 cm lanes) | — | `wheel_radius = 0.0325 m`, `wheel_separation = 0.324 m` (`geometry_hardware.yaml`) |
| **Left DC motor** | L298N (`ENA` / `IN1` / `IN2`) | `19` / `26` / `25` | 1 kHz PWM, `LEFT_MOTOR_SIGN = +1` |
| **Right DC motor** | L298N (`ENB` / `IN3` / `IN4`) | `18` / `4` / `27` | 1 kHz PWM, `RIGHT_MOTOR_SIGN = +1` |
| **Wheel encoders** | Dual 4× quadrature (`L` / `R`) | `34, 35` / `32, 33` | `LEFT_ENC_SIGN = -1`, `RIGHT_ENC_SIGN = -1` |
| **IMU** | MPU6500 / MPU6050 I2C (`0x68`) | `SDA = 21`, `SCL = 22` | `IMU_Z_SIGN = +1.0`, ~1.5 s standstill bias calibration on boot |
| **Ultrasonics** | 2 × HC-SR04 (`L` / `R` TRIG, ECHO) | `16, 13` / `23, 17` | Mandatory 1 kΩ + 2 kΩ voltage divider on 5 V `ECHO` → 3.3 V |
| **USB camera** | 640×480 @ 30 Hz MJPG webcam | USB (Host) | Undistorted in `camera_node`, mounted at `z ≈ 0.126 m`, `pitch ≈ 15.3°` |

### Two-stage camera calibration & glare-adaptive vision

The hardware vision package ([`src/amr_autonomy/amr_autonomy/hardware/`](src/amr_autonomy/amr_autonomy/hardware/)) adds a three-step calibration and live-centering pipeline:

1. **Stage 1 — Lens intrinsics (`hardware_calibrate_intrinsics.launch.py`):** checkerboard calibration saved to `~/.ros/amr_hardware/camera_calibration.yaml` (verified at `0.225 px` reprojection error) and applied live in `camera_node`.
2. **Stage 2 — Ground-plane extrinsics & thresholds (`hardware_calibrate_lanes.launch.py`):** 4-corner black-tape click with sub-pixel tape snapping computes the exact camera-to-ground pose (`R, t`) and saves `~/.ros/amr_hardware/camera_extrinsics.yaml`.
3. **Stage 3 — Live lane detection & centering (`hardware_lane_centering.launch.py` / `lane_centering_node`):**
   - **Glare-adaptive hybrid thresholding** (`lane_vision_core.py`) handles reflections on shiny granite floors (`dark_threshold = 165`, `dark_relative = 0.88`, `local_contrast = 20`).
   - **3D-obstacle & clutter rejection:** HSV saturation filter (`max_saturation = 85`), FOV border-clipped shadow rejection, tight line-fit residual (`≤ 2.5 cm`), parallel `lane_width`-pair scoring, and a live ultrasonic inner-corridor BEV mask (`|y| < 0.13 m`) that removes boxes inside the lane without clipping the outer `±0.20 m` tapes.

### Simulation vs. hardware autonomy tuning

| Parameter / Module | Simulation (`autonomy.yaml`) | Real Hardware (`autonomy_hardware.yaml`) |
|---|---|---|
| **Lateral controller** | Modified Stanley (`stanley`) | Adaptive-Lookahead **Pure Pursuit** (`pure_pursuit`, `Ld ∈ [0.24, 0.55] m`) + IMU gyro damping |
| **Lane width / track length** | `0.60 m` demo / `10.0 m` | `0.40 m` lanes / `10.0 m` (`Right → Left → Right` in Task 2) |
| **Cruise / lane-change speed** | `0.45` / `0.40 m/s` | `0.30` / `0.28 m/s` (tight 35 cm robot inside 40 cm lanes) |
| **Lane-change S-curve** | `1.10 m` quintic | `0.95 m` quintic (`max_obstacles: 2`, `maneuver_block_range: 0.05 m`) |
| **Sonar detection** | `1.20 m`, `consistency: 0.15 m`, `n_confirm: 3` | `1.05 m`, `consistency: 0.08 m`, `n_confirm: 2`, `n_release: 5`, `use_receive_time: true` |
| **Motor safety gate** | Auto-enabled (`output_enabled: true`) | Disarmed on boot (`output_enabled: false`, `auto_start: false`) until explicitly armed |

### Running on real hardware

Full step-by-step wiring, Arduino IDE setup, and laptop WSL2 / Raspberry Pi commands are documented in [`HARDWARE_GUIDE.md`](HARDWARE_GUIDE.md) and [`RUN_COMMANDS.md`](RUN_COMMANDS.md).

```bash
# Terminal 1 — micro-ROS serial agent (ESP32 @ 115200 baud)
bash scripts_pi/run_microros_agent.sh

# Terminal 2 — Full ROS 2 hardware stack (motors stay disarmed until Terminal 3)
# Task 1 (lane following, ultrasonic automatically bypassed) or Task 2 (obstacle avoidance):
ros2 launch amr_bringup hardware_robot.launch.py task:=2 variant:=hardware \
    esp_mode:=microros controller_type:=pure_pursuit lane_width:=0.40 cruise_speed:=0.30 show_gui:=true

# Terminal 3 — Pre-flight topic check, arm & start (or emergency stop anytime)
bash scripts_pi/check_robot.sh
bash scripts_pi/start_robot.sh
# Emergency stop: bash scripts_pi/stop_robot.sh
```

Or run all three terminals together with `bash scripts_pi/run_all.sh 2 microros 0.30 true` (press `Enter` to arm/start, `Enter` or `Ctrl+C` for E-stop).

---

## 🔬 Evidence

### Robustness scenarios

Moving the box moves the lane change, and removing it removes the change. That shows the manoeuvre follows the sensors, not a schedule. Faults end in a latched, explained safe stop.

<p align="center"><img src="docs/figures/latest_scenarios.png" width="880" alt="Moved, removed, blocked and failed-sensor scenarios"></p>

| Scenario (latest code, 0.60 m) | Outcome | Evidence |
|---|---|---|
| Obstacle 1 moved 4 → 5.5 m | ✅ Clean, 24.68 s. First lane change at nose **4.31 m** instead of 2.78 m | [`t2_moved`](evidence/verify_timing_fix/t2_moved/) |
| Obstacle 1 removed | ✅ Clean, 22.96 s. **No** first lane change | [`t2_removed`](evidence/verify_timing_fix/t2_removed/) |
| Target lane blocked (box at left@3.6 m) | 🛑 `SAFE_STOP target_lane_blocked_during_change`, 25.7 cm from the box | [`t2_blocked`](evidence/verify_timing_fix/t2_blocked/) |
| Left sonar silent after x = 2 m | 🛑 `SAFE_STOP ultrasonic_stale_left` at nose 2.56 m | [`t2_stale`](evidence/verify_timing_fix/t2_stale/) |
| Heavy CPU overload, 3 seeds | ✅ Both changes done, no safe stop; tracking degrades to 2–3 mm RMS | [`t2_load_s*`](evidence/verify_timing_fix/) |

<p align="center"><img src="docs/figures/latest_task1_search.png" width="760" alt="Task 1 visual search, three seeds"></p>

### Estimation accuracy

<p align="center"><img src="docs/figures/fig_estimation_fresh.png" width="880" alt="EKF lateral error with its 2-sigma band"></p>

- **Top panel:** the EKF's lateral error against ground truth, compared at the estimate's own timestamp, with the filter's ±2σ band.
- **During lane changes:** the band widens while the camera sees only one boundary, then collapses when the target lane is acquired.
- **Bottom panel:** comparing against truth at the time the estimate was *received* inflates the error about 3×. This is why every run logs header timestamps.

<details>
<summary>Camera bias fix and the gyro blend</summary>

The 2×2 opening in OpenCV shifted the mask by one 5 mm cell, and Gazebo's principal point is half a pixel off OpenCV's pixel-centre convention. After both were fixed, the static camera error fell from +5.25 mm to +0.15 mm. The estimator's NEES fell from about 8.6 to 1.4–1.5; a consistent filter gives 2. The matched before/after runs are in [`evidence/estimation_fix/`](evidence/estimation_fix/).

<p align="center"><img src="docs/figures/fig_heading_replay.png" width="760" alt="Heading error for different gyro weights"></p>

Replaying the recorded encoders and gyro shows the gyro roughly halves the heading error compared with encoders alone (0.27° against 0.53° RMS).

</details>

### ROS graph

<p align="center"><img src="docs/figures/rqt_graph.png" width="900" alt="Live rqt_graph"></p>
<p align="center"><em>Live <code>rqt_graph</code> during Task 2: 7 nodes and 27 topics (8 nodes when the evaluator is running).</em></p>

| Package | Role |
|---|---|
| `amr_description` | URDF/xacro from the CAD, meshes, `geometry_cad.yaml`; the single source of geometry |
| `amr_interfaces` | `LaneEstimate.msg` and `ObstacleEvidence.msg`, the contract between perception and behaviour |
| `amr_autonomy` | `lane_detector`, `obstacle_detector`, `behavior` and `base_driver`. Identical for simulation and hardware |
| `amr_sim` | World generator, `ultrasonic_sim`, `evaluator`. The only code that touches ground truth |
| `amr_bringup` | `sim`, `demo` and `hardware` launch files, plus `autonomy.yaml` |

<details>
<summary>Topics, types and rates</summary>

| Publisher | Topic | Subscriber | Type | Rate | QoS |
|---|---|---|---|---|---|
| `gz_bridge` | `/camera/image_raw` | `lane_detector` | `Image` | 20 Hz | best effort |
| `gz_bridge` | `/imu/data` | `base_driver`, `behavior` | `Imu` | 100 Hz | best effort |
| `gz_bridge` | `/joint_states` | `base_driver`, `robot_state_publisher` | `JointState` | ≈1 kHz | best effort |
| `ultrasonic_sim` | `/ultrasonic/left`, `/right` | `obstacle_detector` | `Range` | 15 Hz each | best effort |
| `lane_detector` | `/lane/estimate` | `behavior` | `LaneEstimate` | 20 Hz | reliable |
| `obstacle_detector` | `/obstacle/evidence` | `behavior` | `ObstacleEvidence` | 20 Hz | reliable |
| `base_driver` | `/odom`, `/tf` | `behavior`, `lane_detector` | `Odometry`, TF | 50 Hz | reliable |
| `behavior` | `/cmd_vel` | `base_driver` | `Twist` | 50 Hz | reliable |
| `base_driver` | `/wheel_cmd/left`, `/right` | `gz_bridge` → wheel joints | `Float64` [rad/s] | 50 Hz | reliable |

</details>

---

## 📐 Equations used

**Differential drive**, with wheel speeds ω<sub>L</sub> and ω<sub>R</sub>, radius r and track b:

$$
v = \frac{r(\omega_R + \omega_L)}{2}, \qquad
\omega = \frac{r(\omega_R - \omega_L)}{b}, \qquad
\omega_{L,R} = \frac{v \mp \omega b/2}{r}
$$

**EKF prediction**, with m = ψ + Δψ/2:

$$
\mathbf{s}^- = \mathbf{s} + \begin{bmatrix}\Delta s\cos m\\ \Delta s\sin m\\ \Delta\psi\end{bmatrix},
\qquad
P^- = F P F^\top + G Q G^\top
$$

**EKF correction** (camera measures y and ψ, along-track gain forced to 0):

$$
K = P^- H^\top (H P^- H^\top + R)^{-1},
\qquad
P = (I - KH)P^-(I - KH)^\top + K R K^\top
$$

**Lane-change reference** over L = 1.1 m of travel, with s = (x − x₀)/L:

$$
y_\text{ref}(s) = y_0 + \Delta y\,(10s^3 - 15s^4 + 6s^5)
$$

**Lateral control (simulation — Modified Stanley):**

$$
\psi_\text{des} = \psi_\text{ref} - \arctan\frac{k_y\,e_y}{v + 0.2},
\qquad
\omega = k_h(\psi_\text{des} - \psi) + v\kappa
$$

**Lateral control (hardware — Adaptive-Lookahead Pure Pursuit + IMU gyro damping):**

$$
L_d = \operatorname{clamp}\!\left(L_{d,\min} + k_L v,\; L_{d,\min},\; L_{d,\max}\right),
\qquad
\kappa_\text{pp} = \frac{2\,y_\text{local}}{L_d^2},
\qquad
\omega = v\,\kappa_\text{pp} + k_{\dot\psi}\!\left(\omega - \dot\psi_\text{IMU}\right)
$$

---

## 🗂 Repository structure

<details>
<summary>Show the full tree</summary>

```
PathFollowing-AMR/
├── firmware/
│   ├── esp32_amr_microros/     # Primary ESP32 micro-ROS firmware (100 Hz PID, 5 Kalman filters, EMI-filtered HC-SR04)
│   └── esp32_amr_controller/   # Zero-library framed-serial ESP32 fallback firmware
├── scripts_pi/                 # Hardware launchers: run_microros_agent, run_task{1,2}, run_all, check_robot, start/stop
├── src/
│   ├── amr_description/        # URDF/xacro, CAD meshes, geometry_{cad,proxy,hardware}.yaml, display.launch.py
│   ├── amr_interfaces/         # LaneEstimate.msg, ObstacleEvidence.msg
│   ├── amr_autonomy/
│   │   ├── amr_autonomy/
│   │   │   ├── base_driver.py      # kinematics, odometry, gyro/encoder blend, output_enabled safety gate
│   │   │   ├── lane_detector.py    # simulation IPM lane detection
│   │   │   ├── obstacle_detector.py# two-sonar evidence + hardware cycle diagnostics
│   │   │   ├── behavior_node.py    # ROS wrapper, 50 Hz loop
│   │   │   ├── behavior_core.py    # EKF, state machine, Stanley & Pure Pursuit controllers (pure Python)
│   │   │   ├── kinematics.py
│   │   │   └── hardware/           # camera_node, lane_centering_node, lane_vision_core, 2-stage calibrators, esp32_bridge
│   │   └── test/                   # behaviour, estimation, kinematics, hardware vision & stack, no-truth tests
│   ├── amr_sim/                # world_gen, ultrasonic_sim, evaluator, bridge.yaml, tests
│   └── amr_bringup/            # sim, demo & hardware_{robot,camera,lane_centering,calibrate_*} launches, config/hardware/
├── evidence/
│   ├── verify_timing_fix/      # latest simulation runs: Task 1 ×3, Task 2 ×3, scenarios, load tests
│   ├── report_runs/            # 0.60 m and 0.40 m runs, rosbag CSVs, live graph captures
│   ├── estimation_fix/         # camera-bias fix, matched before/after, NEES metrics
│   ├── estimation/, runs/      # earlier development runs (history)
│   └── *.png                   # robot renders, top-down plots, camera overlays
├── media/                      # simulation & real-hardware task videos, camera recordings and GIF previews
├── docs/
│   ├── figures/                # figures used in this README
│   └── screenshots/            # stills from the task videos
├── tools/                      # CAD processing, batch evaluation and plotting scripts
├── HARDWARE_GUIDE.md           # Full Raspberry Pi + ESP32 hardware deployment & wiring guide
├── RUN_COMMANDS.md             # Copy-paste terminal commands for WSL2 laptop & Raspberry Pi
└── LICENSE
```

</details>

---

## ⚠️ Limitations

- **Tight physical clearance (40 cm lanes).** The physical robot is `35 cm` wide inside `40 cm` lanes (`~2.5 cm` total margin per side), requiring accurate camera extrinsics and conservative hardware speeds (`0.30 m/s`). In Gazebo, the CAD model is `0.400 m` wide, so scored simulation demos use **0.60 m lanes** as agreed with the course TA (in 0.40 m simulation lanes the same code completes the manoeuvre sequence without collision, with outer-tape body overlap; see [`evidence/report_runs/`](evidence/report_runs/)).
- **Floor glare & lighting sensitivity.** Glossy floors with strong overhead reflections brighten black electrical tape; moving to a very different lighting environment may require re-tuning `dark_threshold` / `local_contrast` in `camera_extrinsics.yaml` (Stage 2 calibrator).
- **Divider crossings.** In Task 2 the wheels must cross the centre tape during each lane change: 4 contacts per run, all during commanded changes.
- **Blocked target lane.** In 0.60 m simulation lanes the ±12° sonar cones cannot see a box in the adjacent lane before the lane change starts. The robot catches it during the change and stops safely.

---

## 👥 Team

| Member | Student code | Responsibilities |
|---|---|---|
| *Name* | *Code* | Robot modelling and simulation |
| *Name* | *Code* | ROS 2 software architecture |
| *Name* | *Code* | Perception and sensing |
| *Name* | *Code* | State estimation |
| *Name* | *Code* | Control system design |
| *Name* | *Code* | Testing and validation |

---

## 📜 License

MIT License, see [`LICENSE`](LICENSE).

## 🔗 References

- ROS 2 Jazzy: https://docs.ros.org/en/jazzy/
- Gazebo Harmonic: https://gazebosim.org/docs/harmonic/
- `ros_gz` bridge: https://github.com/gazebosim/ros_gz
- R. Siegwart, I. Nourbakhsh, D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, 2nd ed., MIT Press, 2011
- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005
