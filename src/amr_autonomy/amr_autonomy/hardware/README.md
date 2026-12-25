# Hardware Vision & Calibration (`amr_autonomy.hardware`)

Hardware camera driver, two-stage camera calibration, and dark-lane centering nodes inside the existing `amr_autonomy` package (with configs & launches in `amr_bringup`).

## Build & Test (from `PathFollowing-AMR/`)

```bash
cd /home/mohamed/autonomous_project_ws/PathFollowing-AMR
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
python3 -m pytest -q src
```

## Step-by-Step Workflow

### 1. Stage 1 — Lens Intrinsic Calibration (Checkerboard)

```bash
ros2 run amr_autonomy generate_checkerboard --cols 9 --rows 6
ros2 launch amr_bringup hardware_calibrate_intrinsics.launch.py device_index:=0 square_size_m:=0.025
```

- Press `SPACE` to capture (or `A` for auto-capture) until 15–20 diverse angles.
- Press `C` to compute and save `~/.ros/amr_hardware/camera_calibration.yaml`, `U` to preview undistorted view, `Q` to quit.

### 2. Stage 2 — Ground-Plane & Dark-Lane Calibration (40 cm Black Tape)

Place the robot centered and straight between the two black electrical-tape lanes, mark `cal_x_near` (0.35 m) and `cal_x_far` (0.95 m) ahead of the rear axle midpoint (`base_footprint`), and run:

```bash
ros2 launch amr_bringup hardware_calibrate_lanes.launch.py \
    device_index:=0 lane_width:=0.40 cal_x_near:=0.35 cal_x_far:=0.95
```

- Click the 4 tape corners in order (`Near-Left`, `Near-Right`, `Far-Right`, `Far-Left`; sub-pixel tape snap is ON by default).
- Tune the dark-tape trackbars until both black tapes are clean in Bird's-Eye View and `w ≈ 40.0 cm`.
- Press `S` to save `~/.ros/amr_hardware/camera_extrinsics.yaml` (and `geometry_camera_snippet.yaml`).

### 3. Live Dark-Lane Detection & Robot Centering

```bash
ros2 launch amr_bringup hardware_lane_centering.launch.py device_index:=0 show_gui:=true
```

Or test immediately without a webcam using synthetic mode:

```bash
ros2 launch amr_bringup hardware_lane_centering.launch.py \
    source_type:=synthetic synthetic_animate:=true show_gui:=true
```

### 4. Full Autonomy Stack on Real Hardware

```bash
ros2 launch amr_bringup hardware.launch.py task:=1 camera:=opencv
```

## Published Topics

- `/camera/image_raw`, `/camera/camera_info` (undistorted BGR + rectified pinhole `K`)
- `/lane/estimate` (`amr_interfaces/LaneEstimate` — directly feeds `behavior`)
- `/lane/centering_command` (`geometry_msgs/Vector3Stamped`: `y` = lateral move [m] `+left/-right`, `z` = yaw turn [rad] `+left/-right`, `x` = lookahead shift [m])
- `/lane/move_lateral_m`, `/lane/turn_yaw_rad`, `/lane/centering_status`
- `/lane/debug_image`, `/lane/bev_image`
