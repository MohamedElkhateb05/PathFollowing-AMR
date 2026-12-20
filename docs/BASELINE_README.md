See [the current demo and estimation guide](DISCUSSION.md) for the EKF, encoder noise, optional visual startup, wider course and new evidence. The original run tables and baseline estimator description below predate this update.

# MCT443s AMR: ROS 2 Jazzy + Gazebo Harmonic workspace

This workspace covers the simulation and ROS-interface part of the MCT443s project: camera lane following (Task 1) and ultrasonic-triggered lane switching (Task 2). The sensor set follows the brief §3.3 and the team constraint: one RGB camera, two ultrasonic channels, an IMU and wheel encoders, with **no LiDAR and no IR line sensors**.

> **Robot geometry: read this first.** The simulation uses **your SolidWorks robot** (`variant:=cad`, the default), with its original meshes and inertia in a corrected, wheel-aligned frame. It completes both tasks, but it is **0.400 m wide**. The brief allows at most 0.30 m (§3.1), and each lane is 0.40 m between tape centrelines, so the body always reaches the outer tape and lane changes leave only a few centimetres to the obstacles. A **width-compliant PROXY** (`variant:=proxy`, 0.226 m wide, same wheels, caster, mass and COM) is evaluated alongside to show what a ≤ 0.30 m robot scores with the same software. See [CAD audit](#cad-audit).

## Layout

```
src/amr_description  URDF/xacro (variant cad = team robot, default | proxy), CAD meshes + untouched original export (cad_original/), RViz config
src/amr_interfaces   LaneEstimate.msg, ObstacleEvidence.msg
src/amr_autonomy     on-robot nodes (identical in sim and on hardware): base_driver, lane_detector, obstacle_detector, behavior
src/amr_sim          simulation-only: world generator, ultrasonic cone model, evaluator, plots (the ONLY code that reads simulator truth)
src/amr_bringup      sim.launch.py, hardware.launch.py, autonomy.yaml, hardware.yaml
tools/               cad_audit.py, cad_frames.py, cad_split.py, run_eval.sh, evaluate_all.sh, summarize.py
evidence/            runs/<name>/{result.json,trace.csv,events.json,debug_*.png,launch.log}, plots, summary.md
```

## Setup and build (Ubuntu 24.04 / WSL2)

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-cv-bridge python3-opencv python3-matplotlib python3-yaml
```

```bash
cd ~/AMR && source /opt/ros/jazzy/setup.bash && rosdep install --from-paths src -y --ignore-src
```

```bash
cd ~/AMR && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
```

```bash
cd ~/AMR && colcon test && colcon test-result --verbose
```

## Run

Source the workspace in every terminal: `source /opt/ros/jazzy/setup.bash && source ~/AMR/install/setup.bash`.

Task 1 with Gazebo GUI and RViz:
```bash
ros2 launch amr_bringup sim.launch.py task:=1 gui:=true rviz:=true
```
Task 2 with Gazebo GUI and RViz:
```bash
ros2 launch amr_bringup sim.launch.py task:=2 gui:=true rviz:=true
```
Headless (server-only, EGL camera rendering on the GPU):
```bash
ros2 launch amr_bringup sim.launch.py task:=1
```
```bash
ros2 launch amr_bringup sim.launch.py task:=2
```
Live camera perception overlay (also shown in the RViz config):
```bash
ros2 run rqt_image_view rqt_image_view /lane/debug_image
```
View the original CAD model (no simulation):
```bash
ros2 launch amr_description display.launch.py variant:=cad
```
One evaluated run (truth-scored; writes `result.json` and exits):
```bash
~/AMR/tools/run_eval.sh ~/AMR/evidence/runs/my_run task:=2 seed:=4
```
Full repeatable evaluation (3 nominal runs per task, scenario checks, plots, `evidence/summary.md`; about 10 min):
```bash
~/AMR/tools/evaluate_all.sh
```
Scenario arguments: `variant:=proxy`, `obstacle_1_x:=5.5`, `obstacle_2_x:=none`, `extra_obstacles:=left@3.4`, `obstacle_size:=0.3,0.25,0.3`, `tape_width:=0.019`, `fault_stale_channel:=left fault_stale_after_x:=2.0`, `cruise_speed:=0.45`.

If the Gazebo GUI fails under WSLg, run headless and use RViz. You can also try `export LIBGL_ALWAYS_SOFTWARE=1` for the GUI only. Headless camera rendering uses `--headless-rendering`, which is EGL on the GPU.

## Architecture

```
 Gazebo Harmonic ──ros_gz_bridge──► /camera/image_raw, /camera/camera_info ─► lane_detector ─► /lane/estimate ─┐
   (world, physics)               ► /imu/data ───────────────────────────────┬──────────────────────────────────┤
                                  ► /joint_states (wheel encoders) ─► base_driver ─► /odom, TF odom→base_footprint ┤
                                  ► /clock                                    ▲                                  ▼
   wheel JointControllers ◄────── /wheel_cmd/{left,right} ◄── base_driver ◄─ /cmd_vel ◄──────────────────── behavior
 ultrasonic_sim (sim only) ─► /ultrasonic/left, /ultrasonic/right ─► obstacle_detector ─► /obstacle/evidence ──┘
 truth: /sim/ground_truth/odom ─► ultrasonic_sim, evaluator (never autonomy; enforced by test_no_ground_truth.py)
 behavior ─► /behavior/state, /behavior/events (JSON), /behavior/reference, /behavior/planned_path, /behavior/markers

 TF: odom ─(base_driver)─► base_footprint ─► base_link (axle midpoint, z = r) ─► {left,right}_wheel (joint_states),
     caster, camera_link ─► camera_optical_frame, imu_link, ultrasonic_{left,right}_link   [ + cad_chassis for variant cad ]
```
* **One drive and odometry authority.** `base_driver` turns `/cmd_vel` into wheel speeds and integrates `/joint_states` plus the IMU gyro into `/odom` and the only `odom` TF. Gazebo's motors are plain per-wheel velocity JointControllers. No Gazebo DiffDrive odometry or TF is used.
* **Clock and QoS.** All nodes use `use_sim_time`, with `/clock` from the bridge. Sensors are subscribed with `SensorDataQoS` (best effort), which is compatible with the bridge's reliable publishers.
* **Frames** follow REP-103/105: x forward, y left, z up.

### Model equations
Differential drive with wheel radius `r = 0.0321 m` and track `b` (0.200 m proxy, 0.3538 m CAD):
`v = r(ω_R+ω_L)/2`, `ω = r(ω_R−ω_L)/b`, and the inverse `ω_L,R = (v ∓ ωb/2)/r`. Wheel speeds are scaled together to `max_wheel_speed`, which preserves curvature, and acceleration-limited to 1.5 m/s².
Odometry uses midpoint integration: `x += Δs cos(ψ+Δψ/2)`, `y += Δs sin(ψ+Δψ/2)`. The heading increment is fused as `Δψ = 0.95·g_z·Δt + 0.05·Δψ_enc`, using the IMU gyro for heading stabilisation.

### Perception (lane_detector)
The detector maps the camera image onto a metric ground grid in `base_footprint` (IPM): 0.80–1.70 m ahead for your robot (0.30–1.20 m for the proxy), ±0.70 m wide, at 5 mm resolution. It uses the intrinsics in `camera_info` and the TF extrinsics. Dark pixels are found with `min(90, 0.55·median floor)`. Runs of tape width are taken per row band, linked into lines and fitted as `y = a + b·x`. The lane is bounded by the nearest line on each side; the pair is checked against the 0.40 m width.
Outputs:
* lateral offset `e = −a_c cos ψ` and heading error `ψ = −atan b`
* confidence: 1.0 with two consistent boundaries, 0.6 with one
* how many tape lines lie beyond each boundary, used to tell which lane the robot is in for Task 2

`/lane/debug_image` overlays the fitted lines and the lane centre, with an inset of the bird's-eye mask.

### Estimation, control, behaviour (behavior)
* **Road-frame estimate.** `(x, y, ψ)` is propagated from odometry increments and corrected by camera measurements. The camera offset is associated to the lane index that best matches the prediction, with a ±0.12 m gate, so the estimate stays continuous while crossing the divider. Progress, manoeuvre feedback and finish detection come from this odometric x.
* **Controller.** Stanley-style heading law with feed-forward:
  `ψ_des = ψ_ref − atan(k_y e_y/(v+v₀))`, `ω = k_h(ψ_des−ψ) + vκ_ref + k_r(ω−g_z)`, with `k_h = 4`, `k_y = 2` and `|ω| ≤ 2.5 rad/s`.
  The linearised lateral loop has `ω_n = 2.8 rad/s` and `ζ = 0.71`. Speed uses a rate-limited ramp with a small bounded PI on measured speed: 0.45 m/s cruise, 0.40 m/s while changing lanes.
* **Lane change.** A quintic `y_ref(x) = y₀ + Δ·(10s³−15s⁴+6s⁵)` over 1.1 m gives zero lateral velocity and acceleration at both ends. Its peak heading is 34°.
* **State machine.** `WAIT_READY → LANE_FOLLOW → LANE_CHANGE → LANE_ACQUIRE → LANE_FOLLOW … → FINISHING → FINISHED`. `SAFE_STOP:<reason>` is latched; possible reasons are `ultrasonic_stale_{left,right}`, `camera_stale`, `odometry_or_imu_stale`, `lane_lost`, `obstacle_too_close`, `uncertain_obstacle_close`, `target_lane_blocked`, `target_lane_blocked_during_change`, `lane_acquire_failed` and `obstacle_in_single_lane`.
* **Trigger rule.** A lane change starts only on a **fresh AHEAD** classification: both channels debounced (3 readings) within 1.2 m, with ranges within 0.15 m of each other. It must also have been **re-armed**, which requires both channels to read clear after the previous lane was acquired plus at least 0.25 m of travel. Finally, the obstacle memory must hold no target-lane object between the robot and the obstacle plus 0.6 m.
* **Obstacle memory.** Single-channel echoes that are clearly asymmetric (more than 0.30 m difference between channels) are stored as objects in the adjacent lane on that side. This is the "environment representation", shown as RViz markers.
* **What is never used for triggering:** obstacle coordinates, elapsed time, scripted paths and Gazebo truth.

### Ultrasonic model and attribution
Gazebo Harmonic has no sonar sensor, and LiDAR is excluded, so `amr_sim/ultrasonic_sim` approximates one for simulation only.
* **Beam.** Each channel casts a 15-ray fan over a 0.42 rad (24°) cone against the obstacle boxes in `scene.json`, using the robot's true pose.
* **Range limits.** 0.02–2.0 m.
* **Errors.** Noise σ = 5 mm + 1 % of range, 3 mm quantisation, 2 % dropouts. A dropout reports `+inf`, as REP-117 specifies for no echo.
* **Timing.** 15 Hz per channel on independent timers, with the right channel offset by half a period, like alternately triggered HC-SR04s.

On your robot the sensors sit exactly where the CAD has them (found by `tools/cad_split.py`):
* **Webcam:** lens 0.266 m ahead of the axle, y = −0.0075 m, 0.247 m above the ground, facing straight ahead (pitch 0, as in the CAD). Its lowest image row meets the floor about 0.77 m ahead of the axle, so lane lines are measured from 0.8 m out.
* **HC-SR04 ultrasonics:** x = 0.273 m, y = +0.051 / −0.061 m, 0.161 m above the ground, facing forward.

The proxy uses y = ±0.06 m at its nose. All values are parameters in `geometry_*.yaml` and the node parameters.

**Why AHEAD means "my lane".** An object in the adjacent lane has its inner edge at e = 0.40 − 0.15 = 0.25 m from the robot centre (0.30 m box). The far-side channel's cone can only reach it beyond
`d = (e + s − margin)/tan(α+ψ) = (0.25+0.06−0.02)/tan(12°+ψ)`. That is 1.36 m at ψ = 0 and 1.16 m at ψ = 2°.
The 1.2 m detect range plus the 0.15 m consistency check therefore attributes two-channel hits to the robot's own lane while heading error stays below about 2°. Measured heading error while lane following is well below that. Wider obstacles, a wider sensor spacing or larger heading errors shrink this margin, so **re-check it for the real mounts**.

**Switching distance and clearance.** The detection comes about 1.1 m before the obstacle face. The 1.1 m quintic completes the 0.40 m offset as the nose reaches the face. For the proxy the required offset is its half-width (0.113 m) plus half the obstacle (0.15 m), so 0.263 m, leaving 0.137 m of design clearance. For your CAD robot it is 0.200 + 0.15 = 0.35 m, leaving only 0.05 m. The evaluator measures the swept footprint (results below).

## Evaluation and results

`evaluator` (sim truth, scoring only) measures the following:
* **Finish time.** From the nose crossing x = 0 to the nose crossing x = 10 m.
* **Lane error** while in LANE_FOLLOW.
* **Wheel-tape contacts.** Each onset of a tyre contact patch overlapping a tape strip, split into outer edges and divider. Divider contacts are further split into during or outside a commanded lane change.
* **Full-footprint check** against the outer tape.
* **Collisions and clearance.** Footprint against obstacle boxes, and the minimum clearance.
* **Lane sequence** and **trigger positions**.

A run counts as a **success** when it finishes and stops, has no collision, keeps the footprint inside the outer tapes, and follows the expected lane sequence. A run is **clean** when it is a success with zero outer-tape wheel contacts, zero footprint contact with the outer tape, and no divider contact outside a commanded change.

### Measured results (`tools/evaluate_all.sh`, 2026-12-16)
Configuration: cruise 0.45 m/s, lane change 0.40 m/s over 1.1 m, detect range 1.2 m, 0.30 m cube obstacles, 19 mm tape, ultrasonic seeds 1–3. `*_cad_*` and all scenario runs use **your SolidWorks robot**. `*_proxy_*` runs use the 0.226 m proxy with identical software. Each run takes about 25 s of wall time.

| run | end | success | clean | finish [s] | lanes | lane err RMS/max [mm] | wheel-tape outer/divider(cmd) | footprint outer | collisions | min clearance [m] | lane-change triggers (truth nose x) | stop reason |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| task1_cad_1 | finished | False | False | 23.00 | single | 4.2/5.5 | 1/0(0) | 2 | 0 | - | - | - |
| task1_cad_2 | finished | False | False | 22.96 | single | 4.3/5.6 | 1/0(0) | 2 | 0 | - | - | - |
| task1_cad_3 | finished | False | False | 23.00 | single | 4.3/5.6 | 1/0(0) | 2 | 0 | - | - | - |
| task1_proxy_1 | finished | True | True | 22.34 | single | 4.1/4.2 | 0/0(0) | 0 | 0 | - | - | - |
| task1_proxy_2 | finished | True | True | 22.34 | single | 4.1/4.2 | 0/0(0) | 0 | 0 | - | - | - |
| task1_proxy_3 | finished | True | True | 22.34 | single | 4.1/4.2 | 0/0(0) | 0 | 0 | - | - | - |
| task2_blocked_target | safe_stop | False | False | - | right | 4.6/5.6 | 1/0(0) | 2 | 0 | 0.950, 4.950, 0.354 | - | target_lane_blocked |
| task2_cad_1 | finished | False | False | 24.10 | right>left>right | 4.7/7.1 | 2/3(2) | 4 | 0 | 0.036, 0.045 | 2.79, 6.83 | - |
| task2_cad_2 | finished | False | False | 24.08 | right>left>right | 4.6/8.4 | 2/3(2) | 4 | 0 | 0.035, 0.045 | 2.79, 6.79 | - |
| task2_cad_3 | finished | False | False | 24.08 | right>left>right | 5.2/12.6 | 2/3(2) | 5 | 0 | 0.027, 0.045 | 2.79, 6.79 | - |
| task2_fault_stale_left | safe_stop | False | False | - | right | 4.5/5.5 | 1/0(0) | 2 | 0 | 1.184, 5.184 | - | ultrasonic_stale_left |
| task2_obstacle1_moved_5.5 | finished | False | False | 24.12 | right>left>right | 5.1/12.0 | 3/3(2) | 5 | 0 | 0.028, 0.044 | 4.30, 6.79 | - |
| task2_obstacle1_removed | finished | False | False | 22.98 | right | 4.3/5.6 | 2/0(0) | 2 | 0 | 0.052 | - | - |
| task2_obstacle2_removed | finished | False | False | 23.56 | right>left | 5.0/12.6 | 1/2(1) | 4 | 0 | 0.025 | 2.81 | - |
| task2_proxy_1 | finished | True | True | 23.46 | right>left>right | 4.0/4.9 | 0/4(4) | 0 | 0 | 0.129, 0.137 | 2.77, 6.83 | - |
| task2_proxy_2 | finished | True | True | 23.46 | right>left>right | 4.0/5.0 | 0/4(4) | 0 | 0 | 0.129, 0.137 | 2.77, 6.74 | - |
| task2_proxy_3 | finished | True | True | 23.50 | right>left>right | 4.2/8.9 | 0/4(4) | 0 | 0 | 0.129, 0.137 | 2.75, 6.79 | - |

**Your CAD robot (default):**
* **Task 1:** finishes 3/3 in 22.96–23.00 s with 4.3 mm lane error. The 0.40 m body touches the outer tape in every run (max 1.6 cm into it): centred in a 0.40 m lane, it already reaches the tape centrelines.
* **Task 2:** finishes 3/3 in 24.08–24.10 s, right → left → right, with no collisions. Both switches are triggered by two-channel ultrasonic detections (nose x ≈ 2.79 m and 6.79–6.83 m). Clearance to the obstacles is only 2.7–3.6 cm (obstacle 1) and 4.5 cm (obstacle 2), and the front corners sweep up to 6.6 cm into the outer tape at the end of each lane change.
* **Net effect:** the software does both tasks, but the robot cannot score clean runs until it is ≤ 0.30 m wide (`topdown_cad.png`).

**Width-compliant proxy (same software):**
* Task 1: 3/3 clean, 22.34 s.
* Task 2: 3/3 clean, 23.46–23.50 s, 0.13 m obstacle clearance, no outer-tape contact (`topdown_proxy.png`).

**Common to both:**
* Odometric drift is about 3–4 cm laterally over 10 m.
* The 4 mm lane-error floor in these older runs was a camera bias. A 2×2 morphological opening shifted the mask by one 5 mm cell, and the simulated principal point was half a pixel off. Both are fixed; see DISCUSSION.md, "Camera bias fix".

### Acceptance checks
| Check | Result | Evidence |
|---|---|---|
| Build and unit tests (26 at the latest build) | PASS | `colcon test-result --verbose` |
| Spawn, live camera / IMU / encoders / both range topics / TF / `/clock` at nominal rates | PASS | `evidence/interface_check.txt` |
| Forward / turn / stop signs (odom vs truth) | PASS | `evidence/interface_check.txt` |
| Sim camera and ultrasonics at the CAD webcam / HC-SR04 poses; camera view clear of the chassis | PASS | `evidence/camera_overlay_task2_*.png` |
| Task 1 end-to-end ×3 with your robot: finish + stop | PASS | `runs/task1_cad_*` |
| Task 1 outer boundary with your robot | **FAIL (0.40 m width)** | `runs/task1_cad_*`, `topdown_cad.png` |
| Task 2 end-to-end ×3 with your robot: detection-triggered right → left → right, no collisions | PASS | `runs/task2_cad_*` |
| Task 2 outer boundary and clearance with your robot | **FAIL (0.40 m width)** | `runs/task2_cad_*`, `topdown_cad.png` |
| Same software on a ≤ 0.30 m robot (proxy): Task 1 and Task 2 clean ×3 | PASS | `runs/*_proxy_*`, `topdown_proxy.png` |
| Obstacle 1 moved to 5.5 m: first switch moves from 2.79 to 4.30 m | PASS | `runs/task2_obstacle1_moved_5.5`, `topdown_scenarios.png` |
| Obstacle 2 removed: second switch disappears | PASS | `runs/task2_obstacle2_removed` |
| Obstacle 1 removed: no switch at all | PASS | `runs/task2_obstacle1_removed` |
| Stale left ultrasonic → `SAFE_STOP:ultrasonic_stale_left`, 1.18 m before obstacle | PASS | `runs/task2_fault_stale_left` |
| Blocked target lane → `SAFE_STOP:target_lane_blocked`, 0.35 m clearance | PASS | `runs/task2_blocked_target` |
| Gazebo GUI + RViz: you confirmed the run works on your screen | PASS | |
| Hardware launch: output disabled by default, enabled by service | PASS | `hardware.launch.py` |
| Physical runs, MATLAB | NOT RUN (out of scope) | |

**Scoring ambiguity (please ask the TA).** In Task 2 the wheels must cross the centre divider tape at every lane change. These contacts are unavoidable, and they are logged separately as `divider (cmd)`. Whether they count as §7.2 "touched the tape" points is for the TA to decide. The outer tapes bind the full robot footprint.

## CAD audit
Produced by `tools/cad_audit.py` and `tools/cad_frames.py`. The original export is kept unchanged in `amr_description/cad_original/` (mesh SHA-256 hashes match the source).

| Item | Finding | Action |
|---|---|---|
| Units | STL coordinates in metres (wheel radius 0.0321, chassis extents 0.47 m in the CAD frame) | none |
| Frame | The CAD assembly frame is rotated −116° in yaw relative to the vehicle. The axle axis is oblique at (0.899, −0.438, 0.014) and tilted 0.8°. Joint origins sit at the shaft ends. | `base_link` is built from the wheel axis: y = axle, z = CAD up made perpendicular to the axle, x = forward toward the caster. The chassis mesh is attached unchanged through `cad_chassis`, using the fixed transform from `cad_frames.py`. |
| Wheel joints | The exported axes are identical for both wheels, so positive rotation drives forward on both (no sign flip). Joint centres are 0.372 m apart in 3D; the tyre centres are 0.354 m apart. | Wheel frames moved to the tyre centres with axis +y; the mesh is re-posed (visual only) |
| Width | **0.400 m** overall along the axle (chassis ±0.200, tyres to ±0.190). The brief allows ≤ 0.30 m, and the lane is 0.40 m. | **Not compliant.** The chassis must be narrowed by ≥ 0.10 m, or the track reduced to ≤ 0.25 m, then re-exported. |
| Supports | The CAD has two 14 mm caster balls at x = 0.174 m, y = ±0.077 m, 1.3 mm below the wheel plane, so the robot would rock. | Frictionless caster made coplanar with the wheels |
| Inertia | Chassis 3.60 kg with its COM 0.092 m ahead of the axle and 0.093 m above it; wheels 0.023 kg | Kept, with the wheel tensors rotated into the new frame |
| Collision | 112 k-triangle mesh | Box plus cylinder primitives |
| Colours | The export has one white chassis STL and an empty `textures/` folder | `tools/cad_split.py` splits chassis.STL into its 49 bodies and groups them without moving any coordinates (`meshes/parts/`). Colours: body black acrylic, webcam dark grey, HC-SR04 blue PCB with aluminium transducers, drivetrain steel, caster balls chrome, other parts dark plastic, tyres black rubber. Renders: `evidence/robot_front.png`, `evidence/robot_rear.png`. |
| Package | `design_simultion.SLDASM` is not a valid ROS 2 package name. It was built for catkin/Gazebo Classic (`gazebo_ros`, `tf`, `rostopic`). | Replaced by `amr_description` with xacro and gz-sim plugins |

The proxy reuses the CAD wheel radius, wheel width, wheel meshes, caster position, mass and COM. It narrows the track to 0.20 m and the body to 0.19 m. **No arbitrary scaling is applied.**

## Hardware handoff
* **Launch.**
  ```bash
  ros2 launch amr_bringup hardware.launch.py task:=2 camera:=v4l2
  ```
  Motor output starts **disabled**. Enable it with
  ```bash
  ros2 service call /base_driver/enable_output std_srvs/srv/SetBool "{data: true}"
  ```
  then start the run with
  ```bash
  ros2 service call /behavior/start std_srvs/srv/Trigger
  ```
* **Topic contract and calibration list.** See `src/amr_bringup/config/hardware.yaml`: camera, IMU, `/joint_states` encoders (rad, forward positive), two `sensor_msgs/Range` channels, and `/wheel_cmd/*` in rad/s for the motor-controller bridge (e.g. micro-ROS or a serial node).
* **Geometry to update once the robot is measured.** Create `geometry_<robot>.yaml` with the measured wheel radius, track, camera pose and pitch, and ultrasonic poses, then launch with `variant:=<robot>`.
* **Tuning order:**
  1. encoder signs and radius
  2. gyro bias
  3. camera `dark_threshold` under the room lighting
  4. `detect_range` from the attribution bound
  5. `k_h` / `k_y` at low speed, then raise `cruise_speed`
* **Hardware notes.** Real HC-SR04s have wider side lobes and can echo off the floor. Mount them at least 5 cm high and slightly tilted up. Check the false-hit rate with the robot stationary in an empty lane.

## Brief references used
§3.1 (≤ 0.30 m width, differential drive), §3.3 (camera, IMU, ultrasonic, encoders all used), §4.1 (Task 1: 10 m × 0.40 m), §4.2 (Task 2: obstacles at 4 m right / 8 m left, detection-triggered switching, camera-only lanes), §5.1–5.6 (model, sensor simulation, perception, localisation, control, ROS 2 nodes), §7.2 (tape-touch points), §7.3 (3 runs, best time), §8 (explain detection and avoidance).

## Known limitations
* **Rear blind zone.** Two forward-facing ultrasonics cannot see beside or behind the robot. Target-lane clearance relies on earlier single-channel echoes and on the in-manoeuvre block check (any echo within 0.45 m once heading exceeds 7°).
* **Sonar model.** The sonar model is geometric (boxes only, no specular or multipath effects).
* **Floor and lighting.** The floor and lighting are idealised; shadows are disabled.
* **MATLAB and physical runs** are out of scope.
