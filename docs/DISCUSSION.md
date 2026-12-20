# MCT443s | Simulation and oral defense

## Live demo

In each Ubuntu terminal run

```bash
cd ~/AMR
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

To rebuild, use a fresh terminal with only Jazzy sourced, run `colcon build` in ~/AMR, source install/setup.bash and run `python3 -m pytest -q src`.

Launch one scenario at a time. Close it with Ctrl+C before the next.

```bash
ros2 launch amr_bringup sim.launch.py task:=1 lane_width:=0.60 vision_demo:=true gui:=true rviz:=true seed:=1
ros2 launch amr_bringup sim.launch.py task:=2 lane_width:=0.60 gui:=true rviz:=true seed:=1
```

Omit vision_demo for a forward start. The default lane width remains 0.40 m. For a recorded headless repeat, use a fresh output directory each time.

```bash
run=$(mktemp -d ~/AMR/evidence/repeat.XXXXXX) && ros2 launch amr_bringup sim.launch.py task:=2 lane_width:=0.60 seed:=1 evaluate:=true record_video:=true run_dir:="$run"
```

For the other recorded run use task:=1 vision_demo:=true. The camera recorder requires evaluation. tools/estimation_demo.py regenerates the combined replay and plots from evidence/estimation/demo1 and demo2. The original evidence/summary.md describes earlier builds.

## What to show in other terminals

```bash
colcon list
ros2 node list
ros2 topic list -t
ros2 node info /behavior
ros2 run rqt_graph rqt_graph
ros2 run rqt_image_view rqt_image_view /lane/debug_image
ros2 topic echo /behavior/events
ros2 topic echo /behavior/estimate --once
ros2 topic echo /obstacle/evidence --once
ros2 param dump /obstacle_detector
ros2 run tf2_ros tf2_echo odom base_footprint
```

Use a separate terminal for each continuous viewer. Start viewers before a repeat if the run finishes quickly.

## Trace the data through the five packages

amr_description defines links and sensor geometry. amr_interfaces defines LaneEstimate and ObstacleEvidence. amr_sim owns world generation, synthetic sonar and scoring. amr_autonomy runs estimation and control. amr_bringup combines these through launch files and YAML.

```mermaid
flowchart LR
  G[Gazebo] --> B[gz_bridge]
  B -->|RGB and calibration| L[lane_detector]
  B -->|joint_states and IMU| D[base_driver]
  B -->|IMU| C[behavior]
  G -->|scene and truth| U[ultrasonic_sim]
  U -->|two Range topics| O[obstacle_detector]
  O -->|obstacle/evidence| C
  L -->|lane/estimate| C
  D -->|odom| C
  C -->|cmd_vel| D
  D -->|wheel_cmd| B
  B --> G
  B -->|joint_states| R[robot_state_publisher]
  G -->|truth| E[evaluator]
  C -->|events and estimate| E
```

## Explain one control cycle

1. Lecture 3 pp. 11-12 and Lecture 4 pp. 21-22. The two driven wheels roll without commanded lateral slip. With wheel radius r=0.0321 m and separation b=0.3538 m, ds=r(dR+dL)/2 and dtheta_enc=r(dR-dL)/b for wheel angle increments in radians. Equal wheel speeds drive straight. Opposite speeds turn about the axle. The inverse map sends (v +/- b omega/2)/r to the right and left wheels respectively.
2. Lecture 6 and Sensors Lab 3. The simulated camera and IMU have Gaussian noise. Each simulated wheel increment gets an independent multiplicative N(1,0.02^2) perturbation. Set encoder_sigma:=0.0 to disable that term. This models encoder error, while Gazebo handles vehicle dynamics. Sonar uses a finite cone, standard deviation 0.005 + 0.01 range in metres, quantization and 2% dropout. A shared seed argument controls encoder and sonar generators. Timing and Gazebo sensor noise can vary.
3. Lecture 7 p. 8, Lecture 8 and Localization Lab 2. The driver blends 95% bias-corrected gyro increment and 5% encoder heading when the gyro is fresh. It integrates odom from the initial pose. The behavior estimate uses road axes relative to the starting lane. In the sideways demo the odom and road headings differ by approximately 90 degrees. Gazebo world x initially equals -0.2909 m. Compare positions only after transforming frames.
4. Lecture 9 and Localization Lab 1. In behavior_core.py predict [x,y,psi] with increment [ds cos(m), ds sin(m), dyaw], m=psi+dyaw/2. Linearize with F=df/dstate and G=df/d[ds,dyaw]. F is identity except F13=-ds sin(m), F23=ds cos(m). G has columns [cos(m),sin(m),0] and [-ds sin(m)/2,ds cos(m)/2,1]. Pprior=F P F^T + G Q G^T. Initial P=diag(0.001,0.01,0.04). Q=diag(0.0004 abs(ds)+1e-8,0.002 abs(dyaw)+0.0005 abs(ds)+1e-7). These are provisional process variances per update.
5. The camera projects dark tape pixels onto the ground, fits boundary lines and estimates offset and heading. The first valid fix initializes y and psi. Subsequent measurements use the nearest consistent lane, confidence >=0.5 and a 0.12 m residual gate. H selects y and psi. R=diag(0.008^2,0.012^2)/confidence^2. K=Pprior H^T (H Pprior H^T+R)^-1 with the x row constrained to zero. Parallel lines lack a longitudinal landmark. Apply the wrapped innovation and Joseph covariance update. These are assumed noise scales, not values fitted to data. /behavior/estimate (JSON) carries the prior, the corrected pose, the covariance and `stamp`, the header time of the last odometry sample in the prediction. `camera_stamp` is the capture time of a fused frame. /behavior/road_pose publishes the same pose and covariance as a stamped PoseWithCovarianceStamped in the road frame. /odom carries the driver's separate fixed covariance.

   Camera bias fix. A static test placed the robot at known poses (tools/camera_calibration_check.py) and showed a constant +5.25 mm lateral and −0.125° heading error. There were two causes. First, the 2×2 morphological opening (`cv2.morphologyEx`) moved the mask by one 5 mm grid cell; `open2x2` in lane_detector.py now erodes and dilates with matching anchors. Second, Gazebo publishes cx = W/2 and cy = H/2, half a pixel away from the OpenCV pixel-centre convention used by the remap; the simulation launch now sets `principal_point_shift:=-0.5`, and hardware keeps 0. After the fix the static error is +0.15 mm and −0.006° (evidence/estimation_fix/calibration).
6. Stanley-style lateral feedback adjusts desired heading by -atan(k e_y/(v+softening)). Heading and gyro feedback plus curvature feedforward command yaw rate. Speed uses limited acceleration and integral correction. Two consistent sonar hits below 1.2 m, confirmed over three readings per channel and within 0.15 m of each other, indicate an obstacle ahead. Check remembered target-lane occupancy, then follow a quintic offset over 1.1 m. During a turn the camera may report NO LANE. Prediction carries the maneuver until camera reacquisition. Persistent sensor faults lead to a latched stop. A camera or odometry/IMU stale verdict must hold for 3 consecutive control ticks, so one late tick after an executor stall (rclpy serves timers before subscriptions) cannot stop the robot; the SAFE_STOP event reports each sensor's age. Two forward cones leave side and rear blind spots.
7. The search demo starts 90 degrees left and rotates clockwise with zero forward command. Five accepted two-boundary frames must satisfy width, heading and yaw-rate limits. Search aborts after one full measured turn (2π rad of odometry yaw); a 30 s watchdog remains only as a safety net. This is a controlled start, not a general solution to the 180-degree ambiguity of parallel lines.

## Evidence and limitations

The original dimensional specification is 0.40 m per lane and 0.30 m maximum robot width. The CAD body is 0.40 m wide. The wider course is an instructor-permitted demonstration according to the team. Its results cannot establish compliance with the original dimensions. A wheel touching tape, a body overlapping tape and a body leaving the road are different evaluator events.

| Run in evidence/estimation | Observation |
|---|---|
| search and avoid | 0.56 m lanes. Task 2 stayed on road with 9.3 mm body intrusion into tape |
| demo1 | 0.60 m. Search 3.78 s, timed drive 22.96 s, tracking RMS 3.39 mm |
| demo2 | 0.60 m. 24.70 s, tracking RMS 3.56 mm, clearance 0.2251 and 0.2360 m |
| straight | Forward start, 22.98 s |
| moved | First box moved from 4 to 5.5 m. First switch moved from 2.76 to 4.30 m |
| stale | Left sensor failure provoked a safe stop |

The runs above predate the camera bias fix and the timestamps. The matched comparison below uses the same seeds, lanes and code, apart from the two perception fixes. Truth is interpolated to each estimate's header time (`python3 tools/estimation_metrics.py evidence/estimation_fix/runs/fix_*`). NEES is averaged over (y, psi); a consistent filter gives 2.

| 0.60 m lanes, seeds 0-2 | Lateral estimation RMSE | Within 2 SD | Mean NEES | Lane tracking RMS | Finish time |
|---|---|---|---|---|---|
| Task 1, before fix | 3.97-4.05 mm | 12% | 8.6-8.7 | 3.17-3.29 mm | 22.96-23.00 s |
| Task 1, after fix | 1.62-1.76 mm | 100% | 1.4-1.5 | 1.16-1.36 mm | 22.98 s |
| Task 2, before fix | 4.12-4.83 mm | 32-33% | 6.7-6.9 | 3.43-3.76 mm | 24.62-24.70 s |
| Task 2, after fix | 1.32-1.50 mm | 100% | 0.55-0.60 | 1.11-1.21 mm | 24.64-24.66 s |

The original 0.40 m lanes still fail after the fix: in Task 2 the 0.40 m body enters the outer tape by 0.10 m and passes obstacle 1 with 3.7 cm clearance.

Tracking RMS uses ground-truth lateral displacement during LANE_FOLLOW only. It measures control performance, not estimator accuracy. filter.png compares lateral predictions and corrections with world truth shifted by starting lane center. In those historical runs samples paired the latest messages, so the estimate lagged truth by 40-60 ms and Task 2 errors looked about 50% larger. New runs log header stamps (truth_stamp, odom_stamp, est_stamp) and align by time. The ellipses show model uncertainty with expanded vertical scale. The video pairs ordered camera frames with telemetry approximately. This is simulation evidence. Physical calibration, hardware tests and an independent comparison against the earlier controller remain open.
