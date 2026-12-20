# PathFollowing-AMR

**Autonomous mobile robot: lane following and obstacle avoidance in ROS 2 · MCT443s Design of Autonomous Systems · Ain Shams University · Course project (simulation stage)**

A differential-drive robot, modelled from our SolidWorks CAD, that:

- follows a taped lane with a **camera**;
- detects boxes with **two ultrasonic sensors**;
- switches lanes to avoid them.

It is built on **ROS 2 Jazzy** and **Gazebo Harmonic**. Each lane change starts when the sensors detect an obstacle and ends after a set distance of travel; no step is timed. A road-frame **EKF** fuses the camera with gyro and encoder odometry, and the autonomy code never reads simulator ground truth.

| Task 1: lane following (camera search start) | Task 2: obstacle avoidance with lane switching |
|:---:|:---:|
| [![Task 1 preview](media/task1_preview.gif)](media/AMR-Task1.mp4) | [![Task 2 preview](media/task2_preview.gif)](media/AMR-Task2.mp4) |
| [▶ Full video (39 s)](media/AMR-Task1.mp4) | [▶ Full video (37 s)](media/AMR-Task2.mp4) |

> The previews are sped up about 2×. Each recording shows Gazebo (left), RViz with the lane debug image (right) and the live `/behavior/events` stream (terminal).

---

## Contents

1. [Results at a glance](#results-at-a-glance)
2. [Quick start](#quick-start)
3. [System architecture](#system-architecture)
4. [How it works](#how-it-works)
5. [Evidence and verification](#evidence-and-verification)
6. [Repository layout](#repository-layout)
7. [Limitations and honest notes](#limitations-and-honest-notes)
8. [Documentation](#documentation)
9. [Team](#team)

---

## Results at a glance

All runs use the team's CAD robot in simulation. Results come from the evaluator node, which scores the run against Gazebo ground truth. Configurations are never mixed in one row.

**Current code, 0.60 m demonstration lanes** (`evidence/verify_timing_fix/`, seeds 1–3):

| Scenario | Outcome | Key numbers |
|---|---|---|
| **Task 1**, visual-search start | **3/3 success, clean** | 22.98 s; lane-centre tracking RMS 0.81–0.98 mm; 0 tape contacts |
| **Task 2**, obstacles at 4 m (right) and 8 m (left) | **3/3 success, clean** | 24.66–24.70 s; lanes right → left → right; 0 collisions; 4 divider-tape crossings per run, all during commanded lane changes |
| Obstacle 1 moved 4 → 5.5 m | success | First lane change moves with it: robot nose at 2.77 m → 4.30 m |
| Obstacle 1 removed | success | No first lane change; finishes in the right lane |
| Left sonar fails at x = 2 m | `SAFE_STOP ultrasonic_stale_left` | Stops safely at nose 2.55 m |
| Target lane blocked (`left@3.6`) | `SAFE_STOP target_lane_blocked_during_change` | Stops before contact |

Moving the obstacle moves the lane change, and removing it removes the change. That shows the manoeuvre follows the sensors, not a schedule.

**State estimation (same code base, header-time aligned against ground truth):**

- lateral estimation RMSE ≈ **1.4 mm**;
- **100 %** of samples within the filter's own ±2σ;
- mean NEES 0.55–1.5.

**Automated tests:** `python3 -m pytest -q src` → **30 passed**.

<p align="center"><img src="docs/figures/fig_task2_topdown.png" width="850" alt="Task 2 paths"></p>
<p align="center"><em>Task 2 driven paths at true scale: 0.60 m demonstration lanes (top) and the original 0.40 m lanes (bottom), with footprints every 0.45 m.</em></p>

---

## Quick start

Tested on **Ubuntu 24.04 (WSL2) with ROS 2 Jazzy and Gazebo Harmonic**.

### 1. Install the dependencies

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
     ros-jazzy-rqt-graph ros-jazzy-rqt-image-view python3-opencv python3-pytest
```

### 2. Build and test

```bash
git clone https://github.com/MohamedElkhateb05/PathFollowing-AMR.git ~/AMR
cd ~/AMR
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
python3 -m pytest -q src        # expect: 30 passed
```

### 3. Run the demos

One command opens Gazebo, RViz, `rqt_graph` and the raw and processed camera views:

```bash
ros2 launch amr_bringup demo.launch.py task:=2                    # Task 2
ros2 launch amr_bringup demo.launch.py task:=1 vision_demo:=true  # Task 1, robot starts 90° off the lane
```

In a second terminal you can watch the decisions as they happen:

```bash
ros2 topic echo /behavior/events
```

### 4. Lower-level launch options

```bash
# Same runs without the extra viewers
ros2 launch amr_bringup sim.launch.py task:=2 lane_width:=0.60 gui:=true rviz:=true seed:=1

# Headless, scored run written to a fresh folder
mkdir -p ~/amr_runs && run=$(mktemp -d ~/amr_runs/run.XXXX) && \
ros2 launch amr_bringup sim.launch.py task:=2 lane_width:=0.60 seed:=1 evaluate:=true record_video:=true run_dir:="$run"

# Scenario tests
ros2 launch amr_bringup sim.launch.py task:=2 lane_width:=0.60 obstacle_1_x:=5.5 evaluate:=true run_dir:=...   # moved obstacle
ros2 launch amr_bringup sim.launch.py task:=2 lane_width:=0.60 obstacle_1_x:=none evaluate:=true run_dir:=...  # removed obstacle
ros2 launch amr_bringup sim.launch.py task:=2 lane_width:=0.60 fault_stale_channel:=left fault_stale_after_x:=2.0 evaluate:=true run_dir:=...  # sonar failure

# Model only (RViz, joint sliders)
ros2 launch amr_description display.launch.py variant:=cad
```

Useful launch arguments:

| Argument | Values |
|---|---|
| `task` | `1` or `2` |
| `lane_width` | default `0.40`, allowed 0.30–0.80 |
| `variant` | `cad` (our robot) or `proxy` (narrow stand-in) |
| `vision_demo` | `true` / `false` |
| Obstacles | `obstacle_1_x`, `obstacle_2_x`, `extra_obstacles:=left@3.6` |
| Faults | `fault_stale_channel`, `fault_stale_after_x` |
| Other | `seed`, `evaluate`, `record_video`, `run_dir`, `autonomy:=false` |

> **Tips.** Stop a run with **one** Ctrl-C. A short `RCLError` traceback at shutdown is a known, harmless rclpy message. If the Gazebo GUI is black under WSLg, run `export LIBGL_ALWAYS_SOFTWARE=1`. Do **not** run `tools/run_eval.sh` or `tools/check_interfaces.sh` during a live demo: they `pkill` every Gazebo process.

---

## System architecture

Five packages with strict boundaries:

| Package | Role |
|---|---|
| `amr_description` | URDF/xacro from the SolidWorks CAD, meshes, sensor poses (`geometry_cad.yaml`); the single source of geometry |
| `amr_interfaces` | Custom messages `LaneEstimate` and `ObstacleEvidence`, the contract between perception and behaviour |
| `amr_autonomy` | The four robot nodes: `lane_detector`, `obstacle_detector`, `behavior` and `base_driver`. The same code runs in simulation and on hardware, and it **never reads ground truth** (enforced by `test_no_ground_truth.py`) |
| `amr_sim` | World generator, `ultrasonic_sim` (sonar model), `evaluator` (scoring). The only code that reads simulator truth |
| `amr_bringup` | Launch files (`sim`, `demo`, `hardware`) and `autonomy.yaml` |

<p align="center"><img src="docs/figures/rqt_graph.png" width="900" alt="rqt_graph"></p>
<p align="center"><em>Live <code>rqt_graph</code> (Nodes/Topics, Task 2 running): 7 nodes and 27 topics (8 nodes with the evaluator).</em></p>

<p align="center"><img src="docs/figures/fig_arch_simple.png" width="850" alt="Data flow"></p>
<p align="center"><em>Simplified data flow. Ground truth (red) reaches the loop only through simulated sonar ranges.</em></p>

| Publisher | Topic | Subscriber | Type | Rate |
|---|---|---|---|---|
| `gz_bridge` | `/camera/image_raw`, `/camera/camera_info` | `lane_detector` | `Image`, `CameraInfo` | 20 Hz |
| `gz_bridge` | `/imu/data` | `base_driver`, `behavior` | `Imu` | 100 Hz |
| `gz_bridge` | `/joint_states` (wheel encoders) | `base_driver` | `JointState` | ≈1 kHz |
| `ultrasonic_sim` | `/ultrasonic/left`, `/ultrasonic/right` | `obstacle_detector` | `Range` | 15 Hz each |
| `lane_detector` | `/lane/estimate` | `behavior` | `LaneEstimate` | 20 Hz |
| `obstacle_detector` | `/obstacle/evidence` | `behavior` | `ObstacleEvidence` | 20 Hz |
| `behavior` | `/cmd_vel` | `base_driver` | `Twist` | 50 Hz |
| `base_driver` | `/odom`, `/tf` | `behavior`, `lane_detector` | `Odometry`, TF | 50 Hz |
| `base_driver` | `/wheel_cmd/left`, `/wheel_cmd/right` | `gz_bridge` → wheel joints | `Float64` [rad/s] | 50 Hz |

Sensor streams use best-effort sensor QoS. Decision topics (`/lane/estimate`, `/obstacle/evidence`, `/odom`, `/cmd_vel`) are reliable.

---

## How it works

### Robot model

- **Drive:** differential drive with two rear driven wheels and a front caster.
- **Wheels:** radius r = 0.0321 m, track b = 0.3538 m.
- **Mass properties:** 3.602 kg, with the full inertia tensor taken from the CAD.
- **Geometry split:** visuals are the CAD STL parts. Collision uses a simple box, cylinders and a sphere for stable contact.
- **Sensors:** camera at (0.266, −0.0075, 0.247) m; HC-SR04 pair at x = 0.273 m.

<p align="center">
  <img src="docs/figures/fig_robot_labelled.png" width="430" alt="Robot">
  <img src="docs/figures/fig_topview.png" width="430" alt="Top view">
</p>

### Kinematics and odometry (`base_driver`)

- **Forward kinematics:** v = r(ω<sub>R</sub> + ω<sub>L</sub>)/2 and ω = r(ω<sub>R</sub> − ω<sub>L</sub>)/b.
- **Inverse kinematics:** ω<sub>L,R</sub> = (v ∓ ωb/2)/r, with an acceleration limit that preserves curvature.
- **Heading:** a complementary filter, Δψ = 0.95 (g − bias) Δt + 0.05 Δψ<sub>enc</sub>.
  - It falls back to encoders alone if the gyro data are more than 0.2 s old.
  - The gyro bias is learned while the robot stands still.
- **Pose update:** midpoint integration.
- **Simulated noise:** each encoder increment × N(1, 0.02²); gyro σ = 0.002 rad/s with a 0.0005 rad/s bias.

### Camera lane detection (`lane_detector`)

The detector does not use a Hough transform. Its steps:

1. **Bird's-eye view (inverse perspective mapping).** The image is projected onto a 5 mm floor grid in metres, using the camera intrinsics K and the TF extrinsics.
2. **Dark threshold:** min(90, 0.55 × median brightness).
3. **Clean-up:** 2×2 morphological opening.
4. **Tape runs:** in each row band, keep dark runs whose width matches the tape.
5. **Fitting:** link the runs into lines and fit each line y = a + b·x by least squares.
6. **Output:** lateral offset e, heading ψ = −atan b, and a confidence of 1.0 (two boundaries) or 0.6 (one).

<p align="center"><img src="docs/figures/fig_perception_follow.png" width="850" alt="Lane detection steps"></p>

### Obstacle detection (`obstacle_detector`)

- **Hit:** each sonar needs **3 consecutive readings < 1.2 m**. **Release:** 3 readings above.
- **AHEAD:** both channels hit and |r<sub>L</sub> − r<sub>R</sub>| ≤ 0.15 m. Otherwise the evidence is LEFT_ONLY or RIGHT_ONLY, so an object in the adjacent lane does not trigger a lane change.

### State estimation: road-frame EKF (`behavior`)

- **State:** [x, y, ψ] in road coordinates.
- **Predict:** from the odometry increments, P⁻ = F P Fᵀ + G Q Gᵀ.
- **Update:** the camera measures y and ψ.
  - Measurement noise R = diag(0.008², 0.012²) / confidence².
  - Gate: 0.12 m. Minimum confidence: 0.5. Joseph-form covariance update.
- **Along-track position:** the x row of the gain is forced to 0, because parallel tape gives no along-track landmark.

<p align="center"><img src="docs/figures/fig_estimation_fresh.png" width="850" alt="EKF error"></p>
<p align="center"><em>Lateral estimation error against ground truth with the filter's ±2σ band. The band widens during lane changes while the camera sees only one boundary, then collapses when the target lane is acquired.</em></p>

### Control and behaviour

- **Lateral control (Stanley-like):** ψ<sub>des</sub> = ψ<sub>ref</sub> − atan(2e<sub>y</sub>/(v + 0.2)).
- **Yaw rate:** ω = 4(ψ<sub>des</sub> − ψ) + vκ, followed by yaw-rate damping.
- **Speed:** 0.45 m/s cruise and 0.40 m/s during a lane change, with a ramp plus a bounded integral term.
- **Lane change:** a quintic profile y = y₀ + Δ(10s³ − 15s⁴ + 6s⁵) over **1.1 m of travel**.

<p align="center"><img src="docs/figures/fig_state_machine.png" width="900" alt="State machine"></p>

**No timing in the manoeuvres:**

| Decision | What triggers it |
|---|---|
| Start | 10 consecutive camera fixes |
| Visual search gives up | After one measured turn (2π rad) |
| Lane change starts | A fresh sonar AHEAD detection |
| Lane change ends | 1.1 m of travel |
| Re-arm for the next obstacle | 0.25 m of travel and both sonars clear |
| Finish | 10 m of travel |

Time appears only in safety checks: sensor-freshness timeouts (0.25–0.5 s) that must persist for 3 control ticks, and a 30 s watchdog on the search.

<p align="center"><img src="docs/figures/fig_walkthrough_chain.png" width="760" alt="Echo to wheel"></p>
<p align="center"><em>One real lane change from echo to wheel (recorded rosbag): sonar ranges → AHEAD → <code>/cmd_vel</code> → wheel speeds.</em></p>

---

## Evidence and verification

| Folder | What it contains |
|---|---|
| `media/` | Full screen recordings of both tasks, plus the README previews |
| `evidence/verify_timing_fix/` | **Current code**: Task 1 ×3, Task 2 ×3, moved, removed, blocked, sonar failure and CPU-overload runs. `summary.txt` lists them; rerun with `run_all.sh` |
| `evidence/report_runs/` | Runs and live graph captures behind the report: 0.60 m and 0.40 m runs, CSVs extracted from a rosbag, node and topic captures |
| `evidence/estimation_fix/` | Matched before/after comparison of the camera-bias fix (seeds 0–2) and estimator metrics (NEES, 2σ coverage) |
| `evidence/estimation/`, `evidence/runs/` | Earlier development runs (0.40 m baseline, proxy robot, scenarios), kept for history |
| `docs/figures/` | All figures used in this README and the report |

Each scored run folder holds:

- `scene.json` and `world.sdf`: the generated world;
- `trace.csv`: the truth, odometry and estimate trace;
- `events.json`: the behaviour events;
- `result.json`: the evaluator's score;
- debug images, and in some runs `camera.mp4`.

Absolute local paths inside these JSON and log files were shortened to repo-relative paths when the repository was published.

---

## Repository layout

```text
.
├── src/
│   ├── amr_description/   URDF/xacro, CAD meshes, geometry_{cad,proxy}.yaml, display.launch.py
│   ├── amr_interfaces/    LaneEstimate.msg, ObstacleEvidence.msg
│   ├── amr_autonomy/      base_driver, lane_detector, obstacle_detector, behavior (+ behavior_core, kinematics), tests
│   ├── amr_sim/           world_gen, ultrasonic_sim, evaluator, bridge.yaml, tests
│   └── amr_bringup/       sim / demo / hardware launch files, autonomy.yaml
├── tools/                 CAD processing, batch evaluation and plotting scripts (not needed to run the robot)
├── evidence/              recorded runs and plots (see above)
├── media/                 task videos and previews
└── docs/
    ├── report/            technical report (PDF) and oral defense guide
    ├── figures/           figures
    ├── DISCUSSION.md      estimation and demo notes
    └── BASELINE_README.md the original detailed README from the first baseline
```

---

## Limitations and honest notes

- **Simulation only.** No hardware run is included. `hardware.launch.py` and `config/hardware.yaml` define the interface, but the sensor drivers are not part of this repository.
- **Lane width.** The tasks are demonstrated in **0.60 m lanes**, as agreed with the course TA.
  - Our CAD robot is **0.400 m wide**, wider than the brief's 0.30 m limit.
  - In the original 0.40 m lanes the code still completes the correct lane sequence with no collision. However, the body overlaps the outer tape: 15 mm in Task 1 and 65–100 mm in Task 2, so the evaluator marks those runs unsuccessful.
  - The narrow `variant:=proxy` passes cleanly at 0.40 m.
  - See `evidence/report_runs/t*_w40_s1`.
- **Divider crossings.** In Task 2 the wheels must cross the centre tape during each lane change. The evaluator logs these crossings separately from other tape contacts.
- **Blocked lane at 0.60 m.** A box already in the target lane is only seen once the lane change has begun, because the ±12° sonar cones cannot reach the adjacent lane within 1.2 m. The robot then stops safely (`target_lane_blocked_during_change`).
- **CPU load.** Heavy CPU overload degrades tracking (RMS 2–3 mm). Run demos on a quiet machine.
- **The PDF report** in `docs/report/` describes the build of 20 Dec 2026, before the final timing changes. Since then:
  - start-up uses 10 camera fixes instead of a 0.5 s dwell;
  - the search stops after one measured turn instead of 16 s;
  - the controller uses the measured timestep;
  - a stale-sensor stop must persist for 3 ticks;
  - the test count went from 26 to 30.

  This README describes the current code.

---

## Documentation

- 📄 [Technical report (PDF)](docs/report/MCT443s_AMR_Report.pdf): requirements, architecture, robot model, sensing, the EKF, perception, the state machine, the timing audit, results and reproducibility.
- 🎤 [Oral defense guide (PDF)](docs/report/Oral_Defense_Guide.pdf)
- [DISCUSSION.md](docs/DISCUSSION.md): estimation fixes and demo notes.
- [BASELINE_README.md](docs/BASELINE_README.md): detailed notes from the first baseline (sonar attribution bound, proxy robot, scenario tables).

---

## Team

Course project for **MCT443s Design of Autonomous Systems**, Ain Shams University.

| Member | Responsibility |
|---|---|
| *Name (ID)* | Robot modelling and simulation |
| *Name (ID)* | ROS 2 software architecture |
| *Name (ID)* | Perception and sensing |
| *Name (ID)* | State estimation |
| *Name (ID)* | Control system design |
| *Name (ID)* | Hardware integration |
| *Name (ID)* | Testing and validation |
| *Name (ID)* | Documentation and reporting |
